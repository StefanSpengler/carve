//! GLB (binary glTF 2.0) in and out.
//!
//! glTF is Y-up right-handed like the rest of carve, but faces +Z instead of -Z; see `TURN`.
//! Colors are sRGB in `Part` and linear in the file, as baseColorFactor. Roblox ignores that, so
//! `app::studio_script` sets the real color after import. Roblox does keep COLOR_0 and multiplies the
//! part's color by it, as glTF says, so that holds the baked shading.

use crate::mesh::{MATERIALS, Mesh, Part, Scene, V3};
use std::collections::HashMap;
use std::fmt::Write;

/// Half a turn around Y. glTF models face +Z, carve and Roblox face -Z, and the Roblox importer turns
/// every model to match. A turn is its own inverse, so reading and writing use the same one.
const TURN: Mat = [[-1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, -1.0, 0.0]];
fn turn(v: V3) -> V3 { [0.0 - v[0], v[1], 0.0 - v[2]] }

const DEFAULT_CREASE: f32 = 35.0;

fn to_linear(c: u8) -> f64 {
    let c = c as f64 / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

fn to_srgb(l: f64) -> u8 {
    let l = l.clamp(0.0, 1.0);
    let c = if l <= 0.0031308 { l * 12.92 } else { 1.055 * l.powf(1.0 / 2.4) - 0.055 };
    (c * 255.0).round() as u8
}

// ---------------------------------------------------------------- writer

/// Buffer data plus the JSON lists that describe it. A new vertex attribute is one more `add`.
#[derive(Default)]
struct Buf { bin: Vec<u8>, views: String, accs: String, n: usize }

const VERTEX: u32 = 34962;
const INDEX: u32 = 34963;

impl Buf {
    /// Append one tightly packed accessor in its own view; returns its index.
    fn add<const N: usize>(&mut self, items: impl Iterator<Item = [u8; N]>, count: usize,
                           target: u32, desc: &str) -> usize {
        let start = self.bin.len();
        for b in items { self.bin.extend_from_slice(&b); }
        let (len, i) = (self.bin.len() - start, self.n);
        self.bin.resize(self.bin.len().next_multiple_of(4), 0);
        let c = if i > 0 { "," } else { "" };
        let _ = write!(self.views, r#"{c}{{"buffer":0,"byteOffset":{start},"byteLength":{len},"target":{target}}}"#);
        let _ = write!(self.accs, r#"{c}{{"bufferView":{i},"count":{count},{desc}}}"#);
        self.n += 1;
        i
    }
}

fn vec3_bytes(v: &V3) -> [u8; 12] {
    let mut b = [0; 12];
    for k in 0..3 { b[k * 4..k * 4 + 4].copy_from_slice(&v[k].to_le_bytes()); }
    b
}

pub(crate) fn quote(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' | '\\' => { o.push('\\'); o.push(c) }
            c if c < ' ' => { let _ = write!(o, "\\u{:04x}", c as u32); }
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// Exactly unit length, whatever the triangle: slivers fall back to an f64 face normal, then to up.
fn unit(n: V3, [a, b, c]: [V3; 3]) -> V3 {
    let fix = |n: [f64; 3], min: f64| {
        let l = n.iter().map(|x| x * x).sum::<f64>().sqrt();
        (l > min && l.is_finite()).then(|| n.map(|x| (x / l) as f32 + 0.0))
    };
    let d = |p: V3, k: usize| p[k] as f64 - a[k] as f64;
    fix(n.map(f64::from), 0.5)
        .or_else(|| fix([0, 1, 2].map(|k| {
            let (i, j) = ((k + 1) % 3, (k + 2) % 3);
            d(b, i) * d(c, j) - d(b, j) * d(c, i)
        }), 0.0))
        .unwrap_or([0.0, 1.0, 0.0])
}

/// Points that the file can not tell apart become one, so the model is what its file will say: positions are stored
/// from the pivot, and a point near 0 loses digits there. Triangles that lose an edge go, with their shading.
pub fn merge(scene: &mut Scene, scale: f32) {
    for p in &mut scene.parts {
        let mut seen: HashMap<[u32; 3], u32> = HashMap::new();
        let to: Vec<u32> = p.mesh.pos.iter().enumerate().map(|(i, q)| {
            let read = |k: usize| {
                let o = (p.pivot[k] as f64 * scale as f64) as f32 as f64;
                (((q[k] as f64 * scale as f64 - o) as f32 as f64 + o) as f32 + 0.0).to_bits()
            };
            *seen.entry([read(0), read(1), read(2)]).or_insert(i as u32)
        }).collect();
        if seen.len() == to.len() { continue; }
        let tri: Vec<[u32; 3]> = p.mesh.tri.iter().map(|t| t.map(|i| to[i as usize])).collect();
        let keep: Vec<bool> = tri.iter().map(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();
        // Points that only share a place, without an edge between them, are left as they are.
        if keep.iter().all(|k| *k) { continue; }
        p.mesh.tri = tri;
        let mut k = keep.iter();
        p.mesh.tri.retain(|_| *k.next().unwrap());
        if !p.shade.is_empty() { let mut k = keep.iter(); p.shade.retain(|_| *k.next().unwrap()); }
    }
}

/// Render vertices: one per distinct (point, normal).
struct Split { pos: Vec<V3>, nrm: Vec<V3>, shade: Vec<f32>, idx: Vec<u32> }

/// Positions become `p * scale - origin`, computed in f64 and rounded once per source point, so all
/// splits of a point share the same bits and welding by exact position undoes the split.
///
/// Rounding never separates equal points. It can merge different ones, only when they are closer
/// together than f32 can express at that distance from the pivot (or at a tiny `scale`). Triangles
/// that lose an edge this way are dropped. That is an edge collapse: every remaining edge still has
/// its partner, so a closed mesh stays closed.
fn split(part: &Part, scale: f64, origin: V3) -> Split {
    let m = &part.mesh;
    let rel: Vec<V3> = m.pos.iter()
        .map(|p| [0, 1, 2].map(|k| (p[k] as f64 * scale - origin[k] as f64) as f32 + 0.0)).collect();
    let mut out = Split { pos: Vec::new(), nrm: Vec::new(), shade: Vec::new(), idx: Vec::with_capacity(m.tri.len() * 3) };
    // Splits of one source point form a linked list: head[point] -> next[split] -> ...
    const END: u32 = u32::MAX;
    let (mut head, mut next) = (vec![END; rel.len()], Vec::new());
    for (t, (vs, ns)) in m.tri.iter().zip(m.corner_normals(part.crease)).enumerate() {
        let [a, b, c] = vs.map(|v| rel[v as usize]);
        if a == b || b == c || a == c { continue; }
        for k in 0..3 {
            let (v, n) = (vs[k] as usize, unit(ns[k], m.corners(t)));
            let mut s = head[v];
            // Tolerance: coplanar triangles differ by rounding noise and must not split.
            while s != END && (0..3).any(|k| (out.nrm[s as usize][k] - n[k]).abs() > 1e-4) {
                s = next[s as usize];
            }
            if s == END {
                s = out.pos.len() as u32;
                out.pos.push(rel[v]);
                out.nrm.push(n);
                if let Some(s) = part.shade.get(t) { out.shade.push(s[k]); }
                next.push(head[v]);
                head[v] = s;
            }
            out.idx.push(s);
        }
    }
    out
}

/// Serialise to GLB; the same scene always gives the same bytes. `scale` multiplies all coordinates
/// (1.0 = one glTF unit per stud). Coordinates must be finite. A part without triangles becomes a
/// node without a mesh, because glTF has no empty meshes.
pub fn write(scene: &Scene, scale: f32) -> Vec<u8> {
    let s = scale as f64;
    let mut buf = Buf::default();
    let (mut nodes, mut meshes, mut mats) = (String::new(), String::new(), String::new());
    let mut n = 0; // meshes so far, and materials: always paired
    let origin = |p: &Part| p.pivot.map(|c| (c as f64 * s) as f32 + 0.0);
    let cut = crate::app::parallel(&scene.parts, |p| {
        let mut g = split(p, s, origin(p));
        for v in g.pos.iter_mut().chain(&mut g.nrm) { *v = turn(*v); }
        g
    });
    let names = crate::app::mesh_names(scene);
    for (i, (part, g)) in scene.parts.iter().zip(cut).enumerate() {
        let origin = origin(part);
        let [x, y, z] = turn(origin);
        let _ = write!(nodes, r#",{{"name":{},"translation":[{x},{y},{z}],"extras":{{"crease":{},"mat":"{}","stud":{},"alpha":{}}}"#,
                       quote(&part.name), part.crease, part.mat, part.stud, part.alpha);
        if !g.idx.is_empty() {
            let _ = write!(nodes, r#","mesh":{n}"#);
            let count = g.pos.len();
            let (lo, hi) = g.pos.iter().fold((g.pos[0], g.pos[0]), |(lo, hi), p| {
                ([0, 1, 2].map(|k| p[k].min(lo[k])), [0, 1, 2].map(|k| p[k].max(hi[k])))
            });
            // f64 prints the f32 value exactly, so min/max match in any reader.
            let ([a, b, c], [d, e, f]) = (lo.map(f64::from), hi.map(f64::from));
            let pos = buf.add(g.pos.iter().map(vec3_bytes), count, VERTEX, &format!(
                r#""componentType":5126,"type":"VEC3","min":[{a},{b},{c}],"max":[{d},{e},{f}]"#));
            let nrm = buf.add(g.nrm.iter().map(vec3_bytes), count, VERTEX, r#""componentType":5126,"type":"VEC3""#);
            let mut attr = format!(r#""POSITION":{pos},"NORMAL":{nrm}"#);
            if g.shade.len() == count {
                let col = buf.add(g.shade.iter().map(|s| { let v = (s * 255.0).round() as u8; [v, v, v, 255] }), count, VERTEX,
                    r#""componentType":5121,"normalized":true,"type":"VEC4""#);
                let _ = write!(attr, r#","COLOR_0":{col}"#);
            }
            // The largest value of an index type is reserved, hence `count` and not `count - 1`.
            let idx = if count <= u16::MAX as usize {
                buf.add(g.idx.iter().map(|&i| (i as u16).to_le_bytes()), g.idx.len(), INDEX,
                        r#""componentType":5123,"type":"SCALAR""#)
            } else {
                buf.add(g.idx.iter().map(|i| i.to_le_bytes()), g.idx.len(), INDEX,
                        r#""componentType":5125,"type":"SCALAR""#)
            };
            let c = if n > 0 { "," } else { "" };
            let _ = write!(meshes, r#"{c}{{"name":{},"primitives":[{{"attributes":{{{attr}}},"indices":{idx},"material":{n}}}]}}"#,
                           quote(&names.as_ref().map_or_else(|| format!("{}_mesh", part.name), |n| n[i].clone())));
            let [r, g, b] = part.color.map(|c| to_linear(c) as f32);
            let _ = write!(mats, r#"{c}{{"name":{},"pbrMetallicRoughness":{{"baseColorFactor":[{r},{g},{b},{}],"metallicFactor":0,"roughnessFactor":0.8}}{}}}"#,
                           quote(&part.name), part.alpha, if part.alpha < 1.0 { r#","alphaMode":"BLEND""# } else { "" });
            n += 1;
        }
        nodes.push('}');
    }

    let name = quote(&scene.name);
    let mut js = format!(r#"{{"asset":{{"version":"2.0","generator":"carve"}},"scene":0,"scenes":[{{"name":{name},"nodes":[0]}}],"nodes":[{{"name":{name}"#);
    // glTF forbids empty arrays.
    if !scene.parts.is_empty() {
        let kids: Vec<String> = (1..=scene.parts.len()).map(|i| i.to_string()).collect();
        let _ = write!(js, r#","children":[{}]"#, kids.join(","));
    }
    let _ = write!(js, "}}{nodes}]");
    if n > 0 {
        let _ = write!(js, r#","meshes":[{meshes}],"materials":[{mats}],"accessors":[{}],"bufferViews":[{}],"buffers":[{{"byteLength":{}}}]"#,
                       buf.accs, buf.views, buf.bin.len());
    }
    js.push('}');
    while js.len() % 4 != 0 { js.push(' '); }
    pack(js.as_bytes(), &buf.bin)
}

/// GLB container; both chunks must already be padded to 4 bytes.
fn pack(json: &[u8], bin: &[u8]) -> Vec<u8> {
    let total = 20 + json.len() + if bin.is_empty() { 0 } else { 8 + bin.len() };
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(b"glTF");
    for v in [2, total as u32, json.len() as u32] { out.extend_from_slice(&v.to_le_bytes()); }
    out.extend_from_slice(b"JSON");
    out.extend_from_slice(json);
    if !bin.is_empty() {
        out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
        out.extend_from_slice(b"BIN\0");
        out.extend_from_slice(bin);
    }
    out
}

// ---------------------------------------------------------------- JSON

pub(crate) enum J { Null, Bool(bool), Num(f64), Str(String), Arr(Vec<J>), Obj(Vec<(String, J)>) }

impl J {
    pub(crate) fn get(&self, key: &str) -> Option<&J> {
        match self { J::Obj(o) => o.iter().find(|(k, _)| k == key).map(|(_, v)| v), _ => None }
    }
    pub(crate) fn num(&self) -> Option<f64> { if let J::Num(n) = self { Some(*n) } else { None } }
    pub(crate) fn str(&self, key: &str) -> Option<&str> {
        if let Some(J::Str(s)) = self.get(key) { Some(s) } else { None }
    }
    /// Array under `key`; empty when absent.
    pub(crate) fn arr(&self, key: &str) -> Result<&[J], String> {
        match self.get(key) {
            None => Ok(&[]),
            Some(J::Arr(a)) => Ok(a),
            _ => Err(format!("\"{key}\" must be an array")),
        }
    }
    fn index(&self) -> Option<usize> {
        self.num().filter(|n| *n >= 0.0 && n.fract() == 0.0 && *n <= u32::MAX as f64).map(|n| n as usize)
    }
    fn uint(&self, key: &str) -> Result<Option<usize>, String> {
        self.get(key).map(|v| v.index().ok_or(format!("\"{key}\" must be a non-negative integer"))).transpose()
    }
    fn need(&self, key: &str) -> Result<usize, String> {
        self.uint(key)?.ok_or_else(|| format!("\"{key}\" is missing"))
    }
    /// Element of a top-level list.
    fn item(&self, list: &str, i: usize) -> Result<&J, String> {
        let a = self.arr(list)?;
        a.get(i).ok_or_else(|| format!("{list}[{i}] does not exist (there are {})", a.len()))
    }
    /// Exactly N numbers, as f32 values because that is the precision glTF works in.
    fn nums<const N: usize>(&self, key: &str) -> Result<Option<[f64; N]>, String> {
        let Some(v) = self.get(key) else { return Ok(None) };
        let bad = || format!("\"{key}\" must be {N} numbers");
        let J::Arr(a) = v else { return Err(bad()) };
        if a.len() != N { return Err(bad()); }
        let mut out = [0.0; N];
        for (o, x) in out.iter_mut().zip(a) { *o = x.num().ok_or_else(bad)? as f32 as f64; }
        Ok(Some(out))
    }
}

struct Parser<'a> { s: &'a str, i: usize }

impl Parser<'_> {
    fn err<T>(&self, m: &str) -> Result<T, String> { Err(format!("JSON: {m} at byte {}", self.i)) }
    fn peek(&self) -> u8 { self.s.as_bytes().get(self.i).copied().unwrap_or(0) }
    fn ws(&mut self) { while matches!(self.peek(), b' ' | b'\t' | b'\n' | b'\r') { self.i += 1; } }
    fn eat(&mut self, c: u8) -> bool {
        self.ws();
        let hit = self.peek() == c;
        self.i += hit as usize;
        hit
    }

    fn value(&mut self, depth: u32) -> Result<J, String> {
        if depth > 100 { return self.err("nested too deeply"); }
        self.ws();
        match self.peek() {
            b'{' => {
                self.i += 1;
                let mut o = Vec::new();
                if self.eat(b'}') { return Ok(J::Obj(o)); }
                loop {
                    self.ws();
                    let k = self.string()?;
                    if !self.eat(b':') { return self.err("expected ':'"); }
                    o.push((k, self.value(depth + 1)?));
                    if self.eat(b'}') { return Ok(J::Obj(o)); }
                    if !self.eat(b',') { return self.err("expected ',' or '}'"); }
                }
            }
            b'[' => {
                self.i += 1;
                let mut a = Vec::new();
                if self.eat(b']') { return Ok(J::Arr(a)); }
                loop {
                    a.push(self.value(depth + 1)?);
                    if self.eat(b']') { return Ok(J::Arr(a)); }
                    if !self.eat(b',') { return self.err("expected ',' or ']'"); }
                }
            }
            b'"' => self.string().map(J::Str),
            b'-' | b'0'..=b'9' => {
                let start = self.i;
                while matches!(self.peek(), b'0'..=b'9' | b'-' | b'+' | b'.' | b'e' | b'E') { self.i += 1; }
                match self.s[start..self.i].parse::<f64>() {
                    Ok(n) if n.is_finite() => Ok(J::Num(n)),
                    _ => self.err("bad number"),
                }
            }
            _ => {
                for (w, v) in [("true", J::Bool(true)), ("false", J::Bool(false)), ("null", J::Null)] {
                    if self.s.as_bytes()[self.i..].starts_with(w.as_bytes()) { self.i += w.len(); return Ok(v); }
                }
                self.err("expected a value")
            }
        }
    }

    fn hex4(&mut self) -> Result<u32, String> {
        match self.s.as_bytes().get(self.i..self.i + 4) {
            Some(h) if h.iter().all(u8::is_ascii_hexdigit) => {
                self.i += 4;
                Ok(h.iter().fold(0, |n, c| n * 16 + (*c as char).to_digit(16).unwrap_or(0)))
            }
            _ => self.err("bad \\u escape"),
        }
    }

    fn string(&mut self) -> Result<String, String> {
        if self.peek() != b'"' { return self.err("expected a string"); }
        self.i += 1;
        let mut out = String::new();
        loop {
            // Stops only on ASCII, so the slice is always on char boundaries.
            let start = self.i;
            while !matches!(self.peek(), b'"' | b'\\' | 0..=31) { self.i += 1; }
            out.push_str(&self.s[start..self.i]);
            match self.peek() {
                b'"' => { self.i += 1; return Ok(out); }
                b'\\' => {
                    self.i += 1;
                    let c = self.peek();
                    self.i += 1;
                    out.push(match c {
                        b'"' | b'\\' | b'/' => c as char,
                        b'b' => '\u{8}', b'f' => '\u{c}', b'n' => '\n', b'r' => '\r', b't' => '\t',
                        b'u' => {
                            let mut u = self.hex4()?;
                            if (0xd800..0xdc00).contains(&u) && self.s.as_bytes()[self.i..].starts_with(b"\\u") {
                                let back = self.i;
                                self.i += 2;
                                let lo = self.hex4()?;
                                if (0xdc00..0xe000).contains(&lo) {
                                    u = 0x10000 + ((u - 0xd800) << 10) + (lo - 0xdc00);
                                } else { self.i = back; }
                            }
                            char::from_u32(u).unwrap_or('\u{fffd}') // lone surrogate
                        }
                        _ => { self.i -= 1; return self.err("bad escape"); }
                    });
                }
                _ => return self.err("unterminated string or raw control character"),
            }
        }
    }
}

pub(crate) fn parse(s: &str) -> Result<J, String> {
    let mut p = Parser { s, i: 0 };
    let v = p.value(0)?;
    p.ws();
    if p.i < s.len() { return p.err("unexpected text after the document"); }
    Ok(v)
}

// ---------------------------------------------------------------- reader

/// Elements inside the binary chunk. `data` is bounds-checked for the count it was made with.
struct Raw<'a> { data: &'a [u8], stride: usize, ty: usize }

impl Raw<'_> {
    fn at(&self, i: usize, k: usize) -> f64 {
        let b = &self.data[i * self.stride + k * width(self.ty)..];
        match self.ty {
            5120 => b[0] as i8 as f64,
            5121 => b[0] as f64,
            5122 => i16::from_le_bytes([b[0], b[1]]) as f64,
            5123 => u16::from_le_bytes([b[0], b[1]]) as f64,
            5125 => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
            _ => f32::from_le_bytes([b[0], b[1], b[2], b[3]]) as f64,
        }
    }
}

/// Bytes per component; 0 = not a glTF component type.
fn width(ty: usize) -> usize {
    match ty { 5120 | 5121 => 1, 5122 | 5123 => 2, 5125 | 5126 => 4, _ => 0 }
}

/// Decoded lazily, so parts that share one big buffer cost only what they use.
struct Accessor<'a> {
    count: usize,
    ty: usize,
    comps: usize,
    normalized: bool,
    base: Option<Raw<'a>>,
    /// (count, sorted indices, values)
    sparse: Option<(usize, Raw<'a>, Raw<'a>)>,
}

impl Accessor<'_> {
    fn at(&self, i: usize, k: usize) -> f64 {
        let hit = self.sparse.as_ref().and_then(|(n, idx, val)| {
            let (mut lo, mut hi) = (0, *n);
            while lo < hi {
                let mid = (lo + hi) / 2;
                if (idx.at(mid, 0) as usize) < i { lo = mid + 1 } else { hi = mid }
            }
            (lo < *n && idx.at(lo, 0) as usize == i).then(|| val.at(lo, k))
        });
        let v = hit.or_else(|| self.base.as_ref().map(|b| b.at(i, k))).unwrap_or(0.0);
        if !self.normalized { return v; }
        match self.ty {
            5120 => (v / 127.0).max(-1.0),
            5121 => v / 255.0,
            5122 => (v / 32767.0).max(-1.0),
            5123 => v / 65535.0,
            _ => v,
        }
    }
}

struct Doc<'a> { js: J, bin: &'a [u8] }

impl<'a> Doc<'a> {
    /// `count` elements starting `offset` bytes into a buffer view.
    fn raw(&self, view: usize, offset: usize, count: usize, ty: usize, comps: usize) -> Result<Raw<'a>, String> {
        let v = self.js.item("bufferViews", view)?;
        let b = v.need("buffer")?;
        let buffer = self.js.item("buffers", b)?;
        if b != 0 || buffer.get("uri").is_some() {
            return Err(format!("buffer {b} is outside the GLB; export with embedded data"));
        }
        let size = width(ty) * comps;
        if size == 0 { return Err(format!("unknown componentType {ty}")); }
        let stride = v.uint("byteStride")?.unwrap_or(size);
        if stride < size { return Err(format!("bufferViews[{view}]: byteStride {stride} is smaller than an element")); }
        let (start, len) = (v.uint("byteOffset")?.unwrap_or(0), v.need("byteLength")?);
        let data = start.checked_add(len).and_then(|end| self.bin.get(start..end))
            .ok_or_else(|| format!("bufferViews[{view}] runs past the binary chunk ({} bytes)", self.bin.len()))?;
        let need = match count { 0 => Some(0), n => (n - 1).checked_mul(stride).and_then(|x| x.checked_add(size)) };
        let data = data.get(offset..).filter(|d| need.is_some_and(|n| n <= d.len()))
            .ok_or_else(|| format!("{count} elements do not fit in bufferViews[{view}] ({len} bytes)"))?;
        Ok(Raw { data, stride, ty })
    }

    fn accessor(&self, i: usize) -> Result<Accessor<'a>, String> {
        let a = self.js.item("accessors", i)?;
        self.accessor_inner(a).map_err(|e| format!("accessors[{i}]: {e}"))
    }

    fn accessor_inner(&self, a: &J) -> Result<Accessor<'a>, String> {
        let (count, ty) = (a.need("count")?, a.need("componentType")?);
        let comps = match a.str("type") {
            Some("SCALAR") => 1, Some("VEC2") => 2, Some("VEC3") => 3, Some("VEC4") => 4,
            t => return Err(format!("unsupported type {}", t.unwrap_or("(missing)"))),
        };
        let base = match a.uint("bufferView")? {
            Some(v) => Some(self.raw(v, a.uint("byteOffset")?.unwrap_or(0), count, ty, comps)?),
            None => None,
        };
        let sparse = a.get("sparse").map(|s| {
            let n = s.need("count")?;
            let (Some(i), Some(v)) = (s.get("indices"), s.get("values")) else {
                return Err("sparse needs indices and values".to_string());
            };
            let ity = i.need("componentType")?;
            if !matches!(ity, 5121 | 5123 | 5125) { return Err("sparse indices must be unsigned integers".into()); }
            let idx = self.raw(i.need("bufferView")?, i.uint("byteOffset")?.unwrap_or(0), n, ity, 1)?;
            let val = self.raw(v.need("bufferView")?, v.uint("byteOffset")?.unwrap_or(0), n, ty, comps)?;
            if (1..n).any(|k| idx.at(k - 1, 0) >= idx.at(k, 0)) || (n > 0 && idx.at(n - 1, 0) >= count as f64) {
                return Err("sparse indices must increase and stay below count".into());
            }
            Ok((n, idx, val))
        }).transpose()?;
        if base.is_none() && sparse.is_none() { return Err("has no data (compressed?)".into()); }
        Ok(Accessor { count, ty, comps, normalized: matches!(a.get("normalized"), Some(J::Bool(true))), base, sparse })
    }

    /// World-space welded triangles, sRGB color and carve's own shading; None when there is no surface.
    fn primitive(&self, p: &J, m: &Mat, budget: &mut usize) -> Result<Option<Surface>, String> {
        let mode = p.uint("mode")?.unwrap_or(4);
        if mode > 6 { return Err(format!("unknown mode {mode}")); }
        let attr = |k| p.get("attributes").map_or(Ok(None), |a| a.uint(k));
        let Some(pos) = attr("POSITION")?.filter(|_| mode >= 4) else { return Ok(None) }; // points, lines
        let pos = self.accessor(pos)?;
        if pos.comps != 3 { return Err("POSITION must be VEC3".into()); }
        let idx = p.uint("indices")?.map(|i| self.accessor(i)).transpose()?;
        if idx.as_ref().is_some_and(|i| i.comps != 1 || !matches!(i.ty, 5121 | 5123 | 5125)) {
            return Err("indices must be unsigned integer SCALARs".into());
        }
        let n = idx.as_ref().map_or(pos.count, |i| i.count);
        let tris = if mode == 4 { n / 3 } else { n.saturating_sub(2) };
        if tris == 0 { return Ok(None); }
        *budget = budget.checked_sub(tris).ok_or("too many triangles in total (limit 16 million)")?;

        let vertex = |i: usize| -> Result<usize, String> {
            let v = idx.as_ref().map_or(i, |x| x.at(i, 0) as usize);
            if v < pos.count { Ok(v) } else { Err(format!("index {v} is out of range ({} vertices)", pos.count)) }
        };
        let point = |i: usize| -> Result<V3, String> {
            let v = vertex(i)?;
            let w = apply(m, [0, 1, 2].map(|k| pos.at(v, k))).map(|c| c as f32 + 0.0);
            if w.iter().all(|c| c.is_finite()) { Ok(w) } else { Err(format!("vertex {v} is not finite")) }
        };
        let flip = det(m) < 0.0;
        // COLOR_0 is carve's shading in carve's files and just a color in all others.
        let own = self.js.get("asset").and_then(|a| a.str("generator")) == Some("carve");
        let col = attr("COLOR_0")?.map(|i| self.accessor(i)).transpose()?;
        if let Some(c) = &col {
            if c.comps < 3 { return Err("COLOR_0 must be VEC3 or VEC4".into()); }
            if c.count < pos.count { return Err("COLOR_0 has fewer entries than POSITION".into()); }
        }
        let col = col.map(|mut c| { c.normalized = true; c }); // integers mean nothing else here, and some exporters forget the flag
        let mut shade = vec![];
        let mut out = Mesh::default();
        for t in 0..tris {
            let mut c = match mode {
                4 => [t * 3, t * 3 + 1, t * 3 + 2],
                5 => [t, t + 1 + t % 2, t + 2 - t % 2],
                _ => [t + 1, t + 2, 0],
            };
            if flip { c.swap(1, 2); }
            let at = c;
            let [a, b, c] = [point(c[0])?, point(c[1])?, point(c[2])?];
            if a == b || b == c || a == c { continue; } // here and not in weld(), which would leave loose points
            let i = out.pos.len() as u32;
            out.pos.extend([a, b, c]);
            out.tri.push([i, i + 1, i + 2]);
            if let (true, Some(c)) = (own, &col) {
                let mut s = [1.0; 3];
                for (s, i) in s.iter_mut().zip(at) { *s = (c.at(vertex(i)?, 0) as f32).clamp(0.0, 1.0); }
                shade.push(s);
            }
        }
        if out.tri.is_empty() { return Ok(None); }

        let base = match p.uint("material")? {
            Some(i) => self.js.item("materials", i)?.get("pbrMetallicRoughness")
                .map_or(Ok(None), |x| x.nums::<4>("baseColorFactor"))?,
            None => None,
        }.unwrap_or([1.0; 4]);
        let mut rgb = [base[0], base[1], base[2]];
        if let (false, Some(col)) = (own, &col) {
            let v = vertex(0)?;
            for (k, c) in rgb.iter_mut().enumerate() { *c *= col.at(v, k); }
        }
        Ok(Some((out.weld(), rgb.map(to_srgb), shade)))
    }
}

type Surface = (Mesh, [u8; 3], Vec<[f32; 3]>);

/// Affine transform, three rows of four.
type Mat = [[f64; 4]; 3];

fn apply(m: &Mat, p: [f64; 3]) -> [f64; 3] { m.map(|r| r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + r[3]) }
fn compose(a: &Mat, b: &Mat) -> Mat {
    a.map(|r| std::array::from_fn(|c| (0..3).map(|k| r[k] * b[k][c]).sum::<f64>() + if c == 3 { r[3] } else { 0.0 }))
}
fn det(m: &Mat) -> f64 {
    let [a, b, c] = m;
    a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])
}

fn local(node: &J) -> Result<Mat, String> {
    if let Some(m) = node.nums::<16>("matrix")? {
        return Ok(std::array::from_fn(|r| std::array::from_fn(|c| m[c * 4 + r])));
    }
    let t = node.nums::<3>("translation")?.unwrap_or([0.0; 3]);
    let s = node.nums::<3>("scale")?.unwrap_or([1.0; 3]);
    let [x, y, z, w] = node.nums::<4>("rotation")?.unwrap_or([0.0, 0.0, 0.0, 1.0]);
    let len = x * x + y * y + z * z + w * w;
    let k = if len > 0.0 { 2.0 / len } else { 0.0 };
    let r = [[1.0 - k * (y * y + z * z), k * (x * y - z * w), k * (x * z + y * w)],
             [k * (x * y + z * w), 1.0 - k * (x * x + z * z), k * (y * z - x * w)],
             [k * (x * z - y * w), k * (y * z + x * w), 1.0 - k * (x * x + y * y)]];
    Ok(std::array::from_fn(|i| [r[i][0] * s[0], r[i][1] * s[1], r[i][2] * s[2], t[i]]))
}

/// (JSON chunk, binary chunk or empty)
fn chunks(bytes: &[u8]) -> Result<(&[u8], &[u8]), String> {
    let u32_at = |i: usize| bytes.get(i..i + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    if !bytes.starts_with(b"glTF") {
        return Err(if bytes.trim_ascii_start().starts_with(b"{") { "this is a text .gltf; export as binary .glb" }
                   else { "not a GLB file (no glTF header)" }.into());
    }
    let (Some(version), Some(total)) = (u32_at(4), u32_at(8)) else { return Err("GLB header is cut off".into()) };
    if version != 2 { return Err(format!("GLB version {version} is not supported, only 2")); }
    if total > bytes.len() { return Err(format!("GLB is cut off: header says {total} bytes, file has {}", bytes.len())); }
    let (mut json, mut bin, mut at) = (None, None, 12);
    while at + 8 <= total {
        let len = u32_at(at).unwrap_or(0);
        let body = (at + 8).checked_add(len).filter(|e| *e <= total).map(|e| &bytes[at + 8..e])
            .ok_or_else(|| format!("GLB chunk at byte {at} runs past the end of the file"))?;
        match &bytes[at + 4..at + 8] {
            b"JSON" if json.is_none() => json = Some(body),
            _ if json.is_none() => return Err("first GLB chunk is not JSON".into()),
            b"BIN\0" if bin.is_none() => bin = Some(body),
            _ => {} // unknown chunks must be ignored
        }
        at += 8 + len;
    }
    Ok((json.ok_or("GLB has no JSON chunk")?, bin.unwrap_or(&[])))
}

/// Read a GLB from any tool as world-space welded parts, one per node primitive.
///
/// The model is turned to face -Z. The transform is baked into the points; the pivot is the node's world position. Textures, skins,
/// morph targets and animation are ignored. Points, lines and empty nodes are skipped. Duplicate
/// names get `_2`, `_3`, ...
pub fn read(bytes: &[u8]) -> Result<Scene, String> {
    let (json, bin) = chunks(bytes)?;
    let text = std::str::from_utf8(json).map_err(|e| format!("JSON chunk is not UTF-8: {e}"))?;
    let doc = Doc { js: parse(text.trim_end_matches('\0'))?, bin };
    let js = &doc.js;
    for e in js.arr("extensionsRequired")? {
        let J::Str(e) = e else { return Err("\"extensionsRequired\" must hold strings".into()) };
        // These change only looks, or are covered by decoding every component type.
        if !["KHR_materials_", "KHR_texture_", "EXT_texture_", "KHR_lights_", "KHR_mesh_quantization"].iter().any(|p| e.starts_with(p)) {
            return Err(format!("needs unsupported extension {e}; export without it"));
        }
    }
    let nodes = js.arr("nodes")?;
    let list = |j: &J, key: &str| -> Result<Vec<usize>, String> {
        j.arr(key)?.iter().map(|v| v.index().ok_or(format!("\"{key}\" must hold node indices"))).collect()
    };

    let scene = match js.uint("scene")? {
        Some(i) => Some(js.item("scenes", i)?),
        None => js.arr("scenes")?.first(),
    };
    let roots = match scene {
        Some(s) => list(s, "nodes")?,
        None => {
            let mut child = vec![false; nodes.len()];
            for n in nodes {
                for c in list(n, "children")? { if let Some(x) = child.get_mut(c) { *x = true; } }
            }
            let r: Vec<usize> = (0..nodes.len()).filter(|i| !child[*i]).collect();
            if r.is_empty() && !nodes.is_empty() { return Err("the node hierarchy is a cycle".into()); }
            r
        }
    };
    let name = scene.and_then(|s| s.str("name"))
        .or_else(|| roots.first().and_then(|r| nodes.get(*r)).and_then(|n| n.str("name"))).unwrap_or("scene");
    let mut out = Scene { name: name.to_string(), parts: Vec::new() };

    let mut used: HashMap<String, u32> = HashMap::new();
    let mut seen = vec![false; nodes.len()];
    let mut budget = 1 << 24;
    let mut stack: Vec<(usize, Mat)> = roots.iter().rev().map(|r| (*r, TURN)).collect();
    while let Some((i, parent)) = stack.pop() {
        let node = js.item("nodes", i)?;
        if std::mem::replace(&mut seen[i], true) {
            return Err(format!("nodes[{i}] is reached twice: a cycle, or two parents"));
        }
        let at = |e: String| format!("nodes[{i}]: {e}");
        let world = compose(&parent, &local(node).map_err(at)?);
        stack.extend(list(node, "children").map_err(at)?.into_iter().rev().map(|c| (c, world)));
        let Some(mi) = node.uint("mesh").map_err(at)? else { continue };
        let mesh = js.item("meshes", mi).map_err(at)?;
        let pivot = world.map(|r| r[3] as f32 + 0.0);
        if pivot.iter().any(|c| !c.is_finite()) { return Err(at("position is not finite".into())); }
        let crease = node.get("extras").and_then(|e| e.get("crease")).and_then(J::num)
            .map_or(DEFAULT_CREASE, |c| c.clamp(0.0, 180.0) as f32);
        let stud = node.get("extras").and_then(|e| e.get("stud")?.num()).filter(|s| (0.01..=100.0).contains(s)).unwrap_or(1.0) as f32;
        let mat = node.get("extras").and_then(|e| e.str("mat"))
            .and_then(|m| MATERIALS.iter().find(|x| x.0 == m)).map_or("plastic", |m| m.0);
        let alpha = node.get("extras").and_then(|e| e.get("alpha")).and_then(J::num).map_or(1.0, |a| a.clamp(0.0, 1.0) as f32);
        let base = [node, mesh].iter().find_map(|j| j.str("name").filter(|n| !n.is_empty())).unwrap_or("part");
        for (pi, p) in mesh.arr("primitives").map_err(at)?.iter().enumerate() {
            let Some((mesh, color, shade)) = doc.primitive(p, &world, &mut budget)
                .map_err(|e| format!("nodes[{i}] \"{base}\", primitive {pi}: {e}"))? else { continue };
            let mut name = base.to_string();
            while used.contains_key(&name) {
                let n = used.entry(base.to_string()).or_insert(1);
                *n += 1;
                name = format!("{base}_{n}");
            }
            used.insert(name.clone(), 1);
            out.parts.push(Part { name, color, pivot, mesh, crease, mat, stud, alpha, shade });
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{dot, test_box};

    /// Closed surface of revolution around Y; rings are (radius, y) from bottom to top.
    fn lathe(rings: &[(f32, f32)], seg: u32, at: V3) -> Mesh {
        let mut m = Mesh::default();
        for (r, y) in rings {
            for s in 0..seg {
                let a = s as f32 / seg as f32 * std::f32::consts::TAU;
                m.pos.push([at[0] + r * a.cos(), at[1] + y, at[2] - r * a.sin()]);
            }
        }
        let top = (rings.len() as u32 - 1) * seg;
        for k in 0..rings.len() as u32 - 1 {
            for s in 0..seg {
                let (a, b) = (k * seg + s, k * seg + (s + 1) % seg);
                m.tri.extend([[a, b, a + seg], [b, b + seg, a + seg]]);
            }
        }
        for s in 1..seg - 1 { m.tri.extend([[0, s + 1, s], [top, top + s, top + s + 1]]); }
        m
    }
    fn ball(at: V3) -> Mesh {
        let r: Vec<_> = (0..=12).map(|i| {
            let a = (i as f32 / 12.0 * 0.98 + 0.01) * std::f32::consts::PI;
            (a.sin(), -a.cos())
        }).collect();
        lathe(&r, 24, at)
    }
    fn part(name: &str, color: [u8; 3], pivot: V3, mesh: Mesh, crease: f32) -> Part {
        Part { name: name.into(), color, pivot, mesh, crease, mat: "plastic", stud: 1.0, alpha: 1.0, shade: vec![] }
    }
    fn sample() -> Scene {
        Scene { name: "Lamp \"post\"\n".into(), parts: vec![
            part("Base", [200, 16, 3], [0.1, 0.0, 0.7], test_box([-1.3, 0.0, -0.7], [1.1, 0.33, 2.1]), 0.0),
            part("Pöle \\ 1", [1, 2, 255], [5.3, 1.1, -7.7], lathe(&[(0.5, 0.0), (0.4, 3.0)], 16, [5.3, 1.1, -7.7]), 35.0),
            part("Bulb", [255, 254, 77], [100.1, 50.3, -20.9], ball([100.1, 50.3, -20.9]), 180.0),
        ] }
    }
    fn soup(m: &Mesh) -> Vec<[V3; 3]> { (0..m.tri.len()).map(|t| m.corners(t)).collect() }
    fn closed(m: &Mesh) -> bool {
        let mut e: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &m.tri {
            for k in 0..3 { *e.entry((t[k], t[(k + 1) % 3])).or_default() += 1; }
        }
        !e.is_empty() && e.iter().all(|((a, b), n)| *n == 1 && e.get(&(*b, *a)) == Some(&1))
    }
    fn volume(m: &Mesh) -> f32 {
        soup(m).iter().map(|[a, b, c]| dot(*a, crate::mesh::cross(*b, *c))).sum::<f32>() / 6.0
    }
    fn glb(json: &str, bin: &[u8]) -> Vec<u8> {
        let (mut j, mut b) = (json.as_bytes().to_vec(), bin.to_vec());
        j.resize(j.len().next_multiple_of(4), b' ');
        b.resize(b.len().next_multiple_of(4), 0);
        pack(&j, &b)
    }
    fn floats(v: &[f32]) -> Vec<u8> { v.iter().flat_map(|f| f.to_le_bytes()).collect() }

    #[test]
    fn round_trip() {
        let a = sample();
        let bytes = write(&a, 1.0);
        assert_eq!(bytes, write(&a, 1.0));
        let b = read(&bytes).unwrap();
        assert_eq!(a.name, b.name);
        assert_eq!(a.parts.len(), b.parts.len());
        for (p, q) in a.parts.iter().zip(&b.parts) {
            assert_eq!((&p.name, p.color, p.pivot, p.crease), (&q.name, q.color, q.pivot, q.crease));
            assert_eq!(p.mesh.pos.len(), q.mesh.pos.len());
            assert_eq!(p.mesh.tri.len(), q.mesh.tri.len());
            assert!(closed(&p.mesh) && closed(&q.mesh), "{}", p.name);
            assert!(volume(&p.mesh) > 0.0);
            for (s, t) in soup(&p.mesh).iter().flatten().zip(soup(&q.mesh).iter().flatten()) {
                // One rounding at the pivot-relative magnitude.
                for k in 0..3 { assert!((s[k] - t[k]).abs() <= 1e-6, "{s:?} {t:?}"); }
            }
        }
    }

    #[test]
    fn scale() {
        let a = sample();
        let b = read(&write(&a, 0.28)).unwrap();
        for (p, q) in a.parts.iter().zip(&b.parts) {
            assert!(closed(&q.mesh));
            for (s, t) in soup(&p.mesh).iter().flatten().zip(soup(&q.mesh).iter().flatten()) {
                for k in 0..3 { assert!((s[k] * 0.28 - t[k]).abs() < 1e-5); }
            }
        }
    }

    #[test]
    fn empty() {
        let mut s = Scene { name: "none".into(), parts: vec![] };
        assert_eq!(read(&write(&s, 1.0)).unwrap(), s);
        s.parts.push(part("hollow", [1; 3], [0.0; 3], Mesh::default(), 0.0));
        let b = write(&s, 1.0);
        assert!(gltf::Gltf::from_slice(&b).is_ok());
        assert!(read(&b).unwrap().parts.is_empty());
    }

    #[test]
    fn colors_exact() {
        for c in 0..=255u8 {
            assert_eq!(to_srgb(to_linear(c) as f32 as f64), c);
        }
        for c in [0, 1, 2, 3, 9, 10, 11, 12, 128, 254, 255] {
            let s = Scene { name: "c".into(), parts: vec![part("a", [c, 255 - c, 7], [0.0; 3], test_box([0.0; 3], [1.0; 3]), 0.0)] };
            assert_eq!(read(&write(&s, 1.0)).unwrap().parts[0].color, [c, 255 - c, 7]);
        }
    }

    #[test]
    fn collapsing_points_stay_closed() {
        // Points 1e-9 apart near the origin cannot survive a pivot 100 away.
        let m = lathe(&[(1.0, 0.0), (1.0, 1e-9), (1.0, 1.0)], 8, [0.0; 3]);
        assert!(closed(&m));
        let s = Scene { name: "s".into(), parts: vec![part("a", [9; 3], [0.0, 100.0, 0.0], m.clone(), 35.0)] };
        let q = &read(&write(&s, 1.0)).unwrap().parts[0].mesh;
        assert_eq!(q.tri.len(), m.tri.len() - 16);
        assert!(closed(q));
    }

    #[test]
    fn agrees_with_gltf_crate() {
        let a = sample();
        let bytes = write(&a, 1.0);
        let g = gltf::Gltf::from_slice(&bytes).unwrap();
        let blob = g.blob.clone().unwrap();
        let root = g.default_scene().unwrap().nodes().next().unwrap();
        assert_eq!(root.children().count(), 3);
        for (n, p) in root.children().zip(&a.parts) {
            assert_eq!(n.name(), Some(&*p.name));
            assert!(n.mesh().unwrap().name().unwrap().starts_with(&format!("{}|", p.name)));
            assert_eq!(n.transform().decomposed(), (turn(p.pivot), [0.0, 0.0, 0.0, 1.0], [1.0; 3]));
            let prim = n.mesh().unwrap().primitives().next().unwrap();
            assert_eq!(prim.material().name(), Some(&*p.name));
            let base = prim.material().pbr_metallic_roughness().base_color_factor();
            for k in 0..3 { assert_eq!(to_srgb(base[k] as f64), p.color[k]); }
            let r = prim.reader(|_| Some(&blob));
            let pos: Vec<V3> = r.read_positions().unwrap().collect();
            let nrm: Vec<V3> = r.read_normals().unwrap().collect();
            let idx: Vec<u32> = r.read_indices().unwrap().into_u32().collect();
            assert_eq!((nrm.len(), idx.len()), (pos.len(), p.mesh.tri.len() * 3));
            assert!(nrm.iter().all(|n| (dot(*n, *n) - 1.0).abs() < 1e-5));
            let want = p.mesh.corner_normals(p.crease);
            for (i, v) in idx.iter().enumerate() {
                let (q, n) = (turn(p.mesh.corners(i / 3)[i % 3]), turn(want[i / 3][i % 3]));
                let pivot = turn(p.pivot);
                for k in 0..3 {
                    assert!((pos[*v as usize][k] + pivot[k] - q[k]).abs() < 1e-5);
                    assert!((nrm[*v as usize][k] - n[k]).abs() < 2e-4);
                }
            }
            let bb = prim.bounding_box();
            assert!(pos.iter().all(|p| (0..3).all(|k| bb.min[k] <= p[k] && p[k] <= bb.max[k])));
            // Splits: box 8*3, tube two hard rims, ball fully smooth.
            assert_eq!(pos.len(), match &*p.name { "Base" => 24, "Bulb" => p.mesh.pos.len(), _ => 64 });
        }
    }

    #[test]
    fn index_width() {
        for (seg, wide) in [(5461, false), (5462, true)] {
            let rings: Vec<_> = (0..12).map(|i| (1.0 + i as f32 * 0.1, i as f32)).collect();
            let m = lathe(&rings, seg, [0.0; 3]);
            let s = Scene { name: "s".into(), parts: vec![part("a", [9; 3], [0.0; 3], m.clone(), 180.0)] };
            let b = write(&s, 1.0);
            assert_eq!(String::from_utf8_lossy(&b).contains("5125"), wide, "{seg}");
            assert!(closed(&read(&b).unwrap().parts[0].mesh));
        }
    }

    #[test]
    fn degenerate_faces_get_unit_normals() {
        let m = Mesh { pos: vec![[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1e-15, 0.0, 0.0], [0.0, 1e-15, 0.0]],
                       tri: vec![[0, 1, 2], [0, 3, 4]] };
        for c in [0.0, 35.0] {
            let p = part("a", [0; 3], [0.0; 3], m.clone(), c);
            assert!(split(&p, 1.0, [0.0; 3]).nrm.iter().all(|n| (dot(*n, *n) - 1.0).abs() < 1e-5));
        }
    }

    /// Strided positions, u8 indices, sparse, strip and fan, instancing, matrix, mirrored scale.
    fn foreign() -> Vec<u8> {
        // View 0: four corners of a unit square in XY, stride 16. View 1: indices. View 2: sparse.
        let mut bin = floats(&[0., 0., 0., 9., 1., 0., 0., 9., 0., 1., 0., 9., 1., 1., 0., 9.]);
        bin.extend([0, 1, 2, 3, /* fan */ 0, 1, 3, 2]);
        bin.extend([3, 0, 0, 0]);
        bin.extend(floats(&[1.0, 1.0, 5.0]));
        bin.extend([255, 0, 0, 255].repeat(4));
        glb(r#"{"asset":{"version":"2.0"},"extensionsRequired":["KHR_materials_unlit"],
          "nodes":[
            {"name":"root","children":[1,2,3],"translation":[10,0,0]},
            {"name":"\u0041\ud83d\ude00\/","mesh":0,"scale":[-2,2,2]},
            {"name":"B","mesh":0,"matrix":[0,1,0,0, -1,0,0,0, 0,0,1,0, 1,2,3,1]},
            {"name":"B","mesh":1,"rotation":[0,0,0.70710678,0.70710678],"extras":{"crease":12.5,"x":[null,true,false]}}],
          "meshes":[
            {"primitives":[{"attributes":{"POSITION":0,"COLOR_0":4},"indices":1,"mode":5,"material":0}]},
            {"primitives":[{"attributes":{"POSITION":0},"indices":2,"mode":6},{"attributes":{"POSITION":3},"indices":1,"mode":5},{"attributes":{"POSITION":0},"mode":1}]}],
          "materials":[{"pbrMetallicRoughness":{"baseColorFactor":[1.0,1e0,0.5,1]}}],
          "accessors":[
            {"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},
            {"bufferView":1,"componentType":5121,"count":4,"type":"SCALAR"},
            {"bufferView":1,"byteOffset":4,"componentType":5121,"count":4,"type":"SCALAR"},
            {"bufferView":0,"componentType":5126,"count":4,"type":"VEC3","sparse":{"count":1,"indices":{"bufferView":2,"componentType":5121},"values":{"bufferView":2,"byteOffset":4}}},
            {"bufferView":3,"componentType":5121,"normalized":true,"count":4,"type":"VEC4"}],
          "bufferViews":[{"buffer":0,"byteLength":64,"byteStride":16},{"buffer":0,"byteOffset":64,"byteLength":8},{"buffer":0,"byteOffset":72,"byteLength":16},{"buffer":0,"byteOffset":88,"byteLength":16}],
          "buffers":[{"byteLength":104}]}"#, &bin)
    }

    #[test]
    fn foreign_files() {
        let s = read(&foreign()).unwrap();
        assert_eq!(s.name, "root");
        let names: Vec<_> = s.parts.iter().map(|p| &*p.name).collect();
        assert_eq!(names, ["A😀/", "B", "B_2", "B_3"]);
        // Every flat square faces +Z in the file, so -Z here, also the mirrored one.
        for p in &s.parts[..3] {
            assert_eq!((p.mesh.pos.len(), p.mesh.tri.len()), (4, 2));
            assert!((0..2).all(|t| p.mesh.face_normal(t)[2] < 0.0), "{}", p.name);
        }
        assert_eq!(s.parts[0].mesh.bounds(), ([-10.0, 0.0, 0.0], [-8.0, 2.0, 0.0]));
        assert_eq!(s.parts[1].mesh.bounds(), ([-11.0, 2.0, -3.0], [-10.0, 3.0, -3.0]));
        assert_eq!((s.parts[1].pivot, s.parts[0].color), ([-11.0, 2.0, -3.0], [255, 0, 0]));
        assert_eq!((s.parts[2].crease, s.parts[2].color, s.parts[0].crease), (12.5, [255; 3], 35.0));
        assert_eq!(s.parts[3].mesh.bounds().0[2], -5.0);
    }

    #[test]
    fn helpful_errors() {
        let e = |j: &str| read(&glb(j, &[0; 36])).unwrap_err();
        assert!(e(r#"{"scenes":[{"nodes":[0]}],"nodes":[{"children":[1]},{"children":[0]}]}"#).contains("cycle"));
        assert!(e(r#"{"nodes":[{"children":[1]},{"children":[0]}]}"#).contains("cycle"));
        assert!(e(r#"{"nodes":[{"children":[7]}]}"#).contains("nodes[7]"));
        assert!(e(r#"{"extensionsRequired":["KHR_draco_mesh_compression"]}"#).contains("draco"));
        assert!(e(&"[".repeat(100_000)).contains("deep"));
        assert!(e(r#"{"a":1e999}"#).contains("number"));
        for (acc, view, want) in [
            (r#""bufferView":0,"count":4"#, r#""buffer":0,"byteLength":36"#, "do not fit"),
            (r#""bufferView":0,"count":4294967295"#, r#""buffer":0,"byteLength":36"#, "do not fit"),
            (r#""bufferView":0,"count":3"#, r#""buffer":0,"byteLength":40"#, "runs past"),
            (r#""bufferView":0,"count":3"#, r#""buffer":0,"byteLength":36,"byteStride":4"#, "byteStride"),
            (r#""bufferView":0,"count":-3"#, r#""buffer":0,"byteLength":36"#, "count"),
            (r#""count":3"#, r#""buffer":0,"byteLength":36"#, "no data"),
        ] {
            let m = e(&format!(r#"{{"nodes":[{{"mesh":0}}],"meshes":[{{"primitives":[{{"attributes":{{"POSITION":0}}}}]}}],
                "accessors":[{{"componentType":5126,"type":"VEC3",{acc}}}],"bufferViews":[{{{view}}}],"buffers":[{{"byteLength":36}}]}}"#));
            assert!(m.contains(want), "{m}");
        }
        assert!(read(b"{}").unwrap_err().contains(".glb"));
    }

    #[test]
    fn garbage_never_panics() {
        let mut small = sample();
        small.parts.truncate(2);
        for good in [write(&small, 1.0), foreign()] {
            assert!(read(&good).is_ok());
            for n in 0..good.len() {
                assert!(read(&good[..n]).is_err());
                if n >= 12 {
                    // Same cut with a header that hides it, and once more with the chunk length fixed too.
                    let mut b = good[..n].to_vec();
                    b[8..12].copy_from_slice(&(n as u32).to_le_bytes());
                    let _ = read(&b);
                    if n >= 20 { b[12..16].copy_from_slice(&(n as u32 - 20).to_le_bytes()); let _ = read(&b); }
                }
            }
            let json_end = 20 + u32::from_le_bytes(good[12..16].try_into().unwrap()) as usize;
            let seeds: Vec<u64> = (1..=400).collect();
            crate::app::parallel(&seeds, |seed| {
            let mut rng = seed.wrapping_mul(0x9e3779b97f4a7c15);
            let mut next = move || { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; rng as usize };
            for round in 0..100 {
                let mut b = good.clone();
                for _ in 0..1 + next() % 3 {
                    match round % 3 {
                        0 => { let i = next() % b.len(); b[i] ^= 1 << (next() % 8); }
                        1 => { let i = next() % b.len(); b[i] = next() as u8; }
                        // Mutated digits keep the JSON valid and reach the deeper checks.
                        _ => {
                            let i = 20 + next() % (json_end - 20);
                            if b[i].is_ascii_digit() { b[i] = b'0' + (next() % 10) as u8; }
                        }
                    }
                }
                let _ = read(&b);
            }
            });
        }
    }
}

//! Contact-sheet preview: orthographic software rasteriser with labels made for a vision model.
//!
//! Screen basis is right = forward x up, so "front" (camera at -Z) has +X on the LEFT.
//! Depth is distance along `f`; smaller is nearer. The model is drawn at 2x and averaged down.
use crate::app::parallel;
use crate::mesh::{cross, dot, norm, sub, Scene, V3};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

// Inside this module, so that it can use the camera, the rasteriser and the rulers.
#[path = "compare.rs"]
pub mod compare;

pub struct ViewOpts {
    /// Any of: iso back front rear left right top bottom. One tile each.
    pub views: Vec<String>,
    /// Output size of one tile in pixels (square).
    pub tile: usize,
    /// Section cut: (axis 0..3, coordinate). Geometry with a larger coordinate is hidden.
    pub cut: Option<(usize, f32)>,
    /// Names of parts that each get a tile of their own after the views.
    pub close: Vec<String>,
    /// Add up to two close-ups of small detailed spots, if the model has any.
    pub auto: bool,
}

type Rgb = [u8; 3];

/// Name, camera forward, screen up hint.
const VIEWS: [(&str, V3, V3); 8] = [
    ("iso", [-1.0, -0.85, 1.25], [0.0, 1.0, 0.0]),
    ("back", [1.0, -0.85, -1.25], [0.0, 1.0, 0.0]),
    ("front", [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]),
    ("rear", [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
    ("left", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ("right", [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
    ("top", [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
    ("bottom", [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]),
];
const BG: Rgb = [243, 244, 246];
const GRID: Rgb = [214, 217, 222];
const INK: Rgb = [30, 32, 38];
const CUT: Rgb = [205, 60, 35];
const MAGENTA: Rgb = [255, 0, 255];
const AXIS: [Rgb; 3] = [[205, 40, 40], [25, 135, 45], [40, 85, 215]];
const XYZ: [&str; 3] = ["X", "Y", "Z"];

/// Contact sheet as PNG bytes. Err on an unknown view name or an empty scene.
pub fn render(scene: &Scene, opt: &ViewOpts) -> Result<Vec<u8>, String> {
    let (w, h, px) = sheet(scene, opt)?;
    Ok(png(w, h, &px))
}

fn sheet(scene: &Scene, opt: &ViewOpts) -> Result<(usize, usize, Vec<u8>), String> {
    let names = || VIEWS.map(|v| v.0).join(" ");
    if opt.views.is_empty() && opt.close.is_empty() { return Err(format!("no views given; valid: {}", names())); }
    let views = opt.views.iter().map(|n| VIEWS.iter().find(|v| v.0 == n)
        .ok_or_else(|| format!("unknown view '{n}'; valid: {}", names()))).collect::<Result<Vec<_>, _>>()?;
    let t = opt.tile;
    if !(64..=2048).contains(&t) { return Err(format!("tile size {t} out of range 64..2048")); }
    let model = Model::new(scene, opt.cut)?;

    let mut shots: Vec<Shot> = views.iter().map(|v| Shot { name: v.0, f: v.1, up: v.2, spot: None, frame: None, hidden: false }).collect();
    let spots = opt.close.iter().map(|n| {
        let i = scene.parts.iter().position(|p| p.name == *n).ok_or_else(|| format!("no part {n} to show close up"))?;
        Spot::new(&model, model.runs[i].clone().map(|t| t as u32).collect()).ok_or_else(|| format!("part {n} is empty"))
    }).collect::<Result<Vec<_>, _>>()?;
    shots.extend(looks(&model, &spots).into_iter().map(|l| l.shot));
    if opt.auto { shots.extend(details(scene, &model)); }

    // Square, except that 7 and 8 fit 4x2 with less left over.
    let n = shots.len();
    let cols = if n == 7 || n == 8 { 4 } else { (1..).find(|c| c * c >= n).unwrap() };
    let tiles = parallel(&shots, |v| Tile::new(&model, v, t));
    let (w, h, mut out) = paint(&tiles, cols, t);
    for (i, tile) in tiles.iter().enumerate() {
        tile.overlay(&mut Image { t: t as i32, at: i / cols * t * w + i % cols * t, w, px: &mut out }, "");
    }
    Ok((w, h, out))
}

/// The tiles side by side, still without words.
fn paint(tiles: &[Tile], cols: usize, t: usize) -> (usize, usize, Vec<u8>) {
    let (w, h) = (cols * t, tiles.len().div_ceil(cols) * t);
    let mut out = vec![255u8; w * h * 3];
    // Samples exist only for one thin strip per thread at a time; whole sheets of them would take 30 MB.
    let strips: Vec<_> = out.chunks_mut(w * t * 3).zip(tiles.chunks(cols))
        .flat_map(|(rows, tiles)| rows.chunks_mut(w * 3 * STRIP).enumerate().map(move |(i, px)| (i * STRIP, tiles, Mutex::new(px)))).collect();
    parallel(&strips, |(y, tiles, px)| {
        let px = &mut **px.lock().unwrap();
        for (i, tile) in tiles.iter().enumerate() { tile.strip(*y, px, i * t, w); }
    });
    drop(strips);
    (w, h, out)
}

/// Rows of pixels drawn at once.
const STRIP: usize = 8;

// ---------------------------------------------------------------- scene data

struct Tri { p: [V3; 3], n: [V3; 3], shade: [f32; 3], face: V3, part: u32 }

struct Model {
    names: Vec<String>,
    tris: Vec<Tri>,
    /// Triangles of each part.
    runs: Vec<std::ops::Range<usize>>,
    /// Linear part colours, lifted off black so shading stays visible.
    color: Vec<V3>,
    alpha: Vec<f32>,
    finish: Vec<Finish>,
    /// Centre of each studded part, relative to `mid`; the texture starts there.
    studs: Vec<Option<(V3, f32)>>,
    lo: V3,
    hi: V3,
    mid: V3,
    diag: f32,
    cut: Option<(usize, f32)>,
    srgb: Vec<u8>,
}

impl Model {
    fn new(scene: &Scene, cut: Option<(usize, f32)>) -> Result<Model, String> {
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        let mut tris = Vec::with_capacity(scene.parts.iter().map(|p| p.mesh.tri.len()).sum());
        let mut runs = vec![];
        for (i, part) in scene.parts.iter().enumerate() {
            let m = &part.mesh;
            runs.push(tris.len()..tris.len() + m.tri.len());
            if m.pos.iter().flatten().any(|c| !(c.abs() < 1e9)) {
                return Err(format!("part '{}' has non-finite or absurdly large coordinates", part.name));
            }
            if m.tri.iter().flatten().any(|&v| v as usize >= m.pos.len()) {
                return Err(format!("part '{}' has a triangle index out of range", part.name));
            }
            for (t, n) in m.corner_normals(part.crease).into_iter().enumerate() {
                let p = m.corners(t);
                for k in 0..3 { for c in p { lo[k] = lo[k].min(c[k]); hi[k] = hi[k].max(c[k]); } }
                tris.push(Tri { p, n, shade: part.shade.get(t).copied().unwrap_or([1.0; 3]), face: norm(m.face_normal(t)), part: i as u32 });
            }
        }
        if tris.is_empty() { return Err("empty scene: nothing to render".into()); }
        if let Some((a, v)) = cut {
            if a > 2 || !v.is_finite() { return Err("bad section cut".into()); }
            if v <= lo[a] {
                return Err(format!("cut {}={} hides everything; model spans {} to {}", XYZ[a], num(v), num(lo[a]), num(hi[a])));
            }
        }
        let lin = |c: u8| { let c = c as f32 / 255.0; if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) } };
        let d = sub(hi, lo);
        Ok(Model {
            names: scene.parts.iter().map(|p| p.name.clone()).collect(),
            tris, runs, lo, hi, cut, alpha: scene.parts.iter().map(|p| p.alpha).collect(),
            color: scene.parts.iter().map(|p| p.color.map(|c| 0.035 + 0.965 * lin(c))).collect(),
            mid: std::array::from_fn(|k| lo[k] + d[k] * 0.5),
            finish: scene.parts.iter().map(|p| match p.mat { "metal" => Finish::Metal, "glass" => Finish::Glass, "neon" => Finish::Neon, _ => Finish::Matte }).collect(),
            studs: scene.parts.iter().map(|p| (p.mat == "studs").then(|| {
                let b = p.mesh.bounds();
                (std::array::from_fn(|k| (b.0[k] + b.1[k]) * 0.5 - (lo[k] + d[k] * 0.5)), p.stud)
            })).collect(),
            diag: dot(d, d).sqrt().max(1e-6),
            srgb: (0..4096).map(|i| {
                let l = i as f32 / 4095.0;
                (255.0 * if l <= 0.0031308 { l * 12.92 } else { 1.055 * l.powf(1.0 / 2.4) - 0.055 } + 0.5) as u8
            }).collect(),
        })
    }

    /// Colour of a surface with normal `n`, looked at along `f`.
    fn shade(&self, part: u32, n: V3, baked: f32, f: V3) -> Rgb {
        // Each axis direction gets its own brightness, so touching box faces always differ.
        let s = (n[0] * n[0] * if n[0] > 0.0 { 0.42 } else { 0.34 }
            + n[1] * n[1] * if n[1] > 0.0 { 1.0 } else { 0.24 }
            + n[2] * n[2] * if n[2] < 0.0 { 0.68 } else { 0.58 }) * baked;
        let c = self.color[part as usize];
        let c = match self.finish[part as usize] {
            Finish::Matte => c.map(|c| c * s),
            // Shines by itself, whichever way it faces.
            Finish::Neon => { let k = c[0].max(c[1]).max(c[2]).sqrt(); c.map(|c| c / k * 0.9 + 0.1) }
            // Mostly the sky in the metal's own colour: blue on top turns gold to dark green.
            Finish::Metal => { let (sky, _) = sky(n, f); std::array::from_fn(|k| c[k] * s * 0.12 + (c[k] - 0.015) * sky[k] * baked) }
            Finish::Glass => {
                let (sky, rim) = sky(n, f);
                std::array::from_fn(|k| c[k] * s * 0.8 + sky[k] * (0.2 + 0.6 * rim) * baked)
            }
        };
        c.map(|c| self.srgb[((c * 4095.0) as usize).min(4095)])
    }
}

/// How a material takes light; everything not named here is matte.
#[derive(Clone, Copy)]
enum Finish { Matte, Metal, Glass, Neon }

/// What a mirror with normal `n` shows of Studio's default sky, and how grazing the look is, 0 to 1.
fn sky(n: V3, f: V3) -> (V3, f32) {
    let nf = dot(n, f);
    let r: V3 = std::array::from_fn(|k| f[k] - 2.0 * nf * n[k]);
    // A soft ground to horizon, then quickly to the deep blue overhead.
    let (h, up) = ((r[1] * 1.2 + 0.75).clamp(0.0, 1.0), r[1].clamp(0.0, 1.0).sqrt());
    let sun = dot(r, [-0.47, 0.74, -0.48]).max(0.0).powi(32) * 1.5;
    let c = std::array::from_fn(|k| {
        let (ground, horizon, top) = ([0.12, 0.15, 0.24][k], [0.52, 0.70, 0.78][k], [0.06, 0.22, 0.66][k]);
        ground + (horizon + (top - horizon) * up - ground) * h + sun
    });
    (c, (1.0 + nf.min(0.0)).powi(3))
}

// ---------------------------------------------------------------- rasteriser

/// Orthographic camera. Screen x = ox + (p-mid).r * s, y = oy - (p-mid).u * s.
struct Cam { r: V3, u: V3, f: V3, mid: V3, s: f32, ox: f32, oy: f32 }

impl Cam {
    fn new(f: V3, up: V3, mid: V3) -> Cam {
        let f = norm(f);
        let r = norm(cross(f, up));
        Cam { r, u: cross(r, f), f, mid, s: 1.0, ox: 0.0, oy: 0.0 }
    }
    fn project(&self, p: V3) -> V3 {
        let p = sub(p, self.mid);
        [self.ox + dot(p, self.r) * self.s, self.oy - dot(p, self.u) * self.s, dot(p, self.f)]
    }
    /// World coordinate `k`, relative to `mid`, of a screen point at depth z.
    fn world(&self, k: usize, x: f32, y: f32, z: f32) -> f32 {
        self.r[k] * (x - self.ox) / self.s + self.u[k] * (self.oy - y) / self.s + self.f[k] * z
    }
    /// Scale and centre triangles inside a pixel rectangle, treating them as at least `tiny` studs big.
    fn fit<'t>(&mut self, tris: impl Iterator<Item = &'t Tri>, tiny: f32, to: [f32; 4]) {
        (self.s, self.ox, self.oy) = (1.0, 0.0, 0.0);
        let (mut lo, mut hi) = ([f32::MAX; 2], [f32::MIN; 2]);
        for p in tris.flat_map(|t| t.p) {
            let q = self.project(p);
            for k in 0..2 { lo[k] = lo[k].min(q[k]); hi[k] = hi[k].max(q[k]); }
        }
        self.frame([lo, hi], tiny, to);
    }
    fn frame(&mut self, [lo, hi]: Box2, tiny: f32, [x0, y0, x1, y1]: [f32; 4]) {
        self.s = ((x1 - x0) / (hi[0] - lo[0]).max(tiny)).min((y1 - y0) / (hi[1] - lo[1]).max(tiny));
        self.ox = (x0 + x1 - (lo[0] + hi[0]) * self.s) * 0.5;
        self.oy = (y0 + y1 - (lo[1] + hi[1]) * self.s) * 0.5;
    }
}

// Buffer codes: triangle index, optionally flagged BACK; or CAP | part index for a cut surface.
const NONE: u32 = u32::MAX;
const BACK: u32 = 1 << 31;
const CAP: u32 = 1 << 30;

/// Rows `top..end` of a picture that is `h` high.
struct Buf { w: usize, h: usize, top: usize, z: Vec<f32>, code: Vec<u32> }

/// Every triangle on screen.
fn projected(m: &Model, cam: &Cam) -> Vec<[V3; 3]> { m.tris.iter().map(|t| t.p.map(|p| cam.project(p))).collect() }

fn raster(m: &Model, cam: &Cam, flat: &[[V3; 3]], w: usize, h: usize, top: usize, end: usize, glass: bool) -> Buf {
    let size = w * (end - top);
    let mut b = Buf { w, h, top, z: vec![f32::INFINITY; size], code: vec![NONE; size] };
    let eps = m.diag * 1e-5; // earlier parts win coplanar ties instead of z-fighting
    let cut = m.cut.map(|(a, v)| (a, v - cam.mid[a]));
    // Seen from the cut side, a ray that leaves a part more often than it enters started inside it.
    let caps = cut.filter(|&(a, _)| cam.f[a] < -1e-4);
    let mut wind = vec![0i8; if caps.is_some() { size } else { 0 }];
    for (part, own) in m.runs.iter().enumerate() {
        if (m.alpha[part] < 1.0) != glass { continue; }
        let part = part as u32;
        let mut area = [w, end, 0, top];
        for i in own.clone() {
            let q = flat[i];
            // 3 more than it covers, for the stamps below.
            if q.iter().all(|q| q[1] - 3.0 > end as f32) || q.iter().all(|q| q[1] + 3.0 < top as f32)
                || q.iter().all(|q| q[0] - 3.0 > w as f32) || q.iter().all(|q| q[0] + 3.0 < 0.0) { continue; }
            let t = &m.tris[i];
            let facing = dot(t.face, cam.f);
            let back = facing > 0.0;
            let code = i as u32 | if back { BACK } else { 0 };
            let (zlo, zhi) = (q[0][2].min(q[1][2]).min(q[2][2]), q[0][2].max(q[1][2]).max(q[2][2]));
            let hidden = |x: usize, y: usize, z: f32| cut.is_some_and(|(a, v)|
                cam.world(a, x as f32 + 0.5, y as f32 + 0.5, z) > if back { v - eps } else { v + eps });
            let mut put = |b: &mut Buf, x: usize, y: usize, z: f32| {
                if hidden(x, y, z) { return; }
                let k = (y - top) * w + x;
                if caps.is_some() { wind[k] = wind[k].wrapping_add(if back { 1 } else { -1 }); }
                let z = if back { z + 3.0 * eps } else { z };
                if z < b.z[k] - eps { b.z[k] = z; b.code[k] = code; }
            };
            // Exact fixed-point edges: shared edges never leave gaps or double hits.
            let v = q.map(|q| [(q[0] * 256.0).round() as i64 - 128, (q[1] * 256.0).round() as i64 - 128]);
            let det = (v[1][0] - v[0][0]) * (v[2][1] - v[0][1]) - (v[1][1] - v[0][1]) * (v[2][0] - v[0][0]);
            let (e1, e2) = (sub(q[1], q[0]), sub(q[2], q[0]));
            let area2 = e1[0] * e2[1] - e1[1] * e2[0];
            let (gx, gy) = if area2.abs() > 1e-9 {
                ((e1[2] * e2[1] - e2[2] * e1[1]) / area2, (e2[2] * e1[0] - e1[2] * e2[0]) / area2)
            } else { (0.0, 0.0) };
            if det != 0 {
                let ys = v.map(|v| v[1]);
                let y0 = ys.iter().min().unwrap().div_euclid(256).max(top as i64);
                let y1 = (ys.iter().max().unwrap().div_euclid(256) + 1).min(end as i64 - 1);
                for y in y0..=y1 {
                    let (mut x0, mut x1) = (0i64, w as i64 - 1);
                    for k in 0..3 {
                        let (p, n) = (v[k], v[(k + 1) % 3]);
                        let (mut dx, mut dy) = (n[0] - p[0], n[1] - p[1]);
                        if det < 0 { (dx, dy) = (-dx, -dy); }
                        // e(x) = c + a*x must be >= 0, or > 0 on the edges the neighbour owns.
                        let a = -dy * 256;
                        let c = dx * (y * 256 - p[1]) + dy * p[0] - !(dy < 0 || dy == 0 && dx > 0) as i64;
                        if a > 0 { x0 = x0.max(-c.div_euclid(a)); }
                        else if a < 0 { x1 = x1.min(c.div_euclid(-a)); }
                        else if c < 0 { x1 = -1; }
                    }
                    if x0 > x1 { continue; }
                    area = [area[0].min(x0 as usize), area[1].min(y as usize), area[2].max(x1 as usize + 1), area[3].max(y as usize + 1)];
                    let row = q[0][2] + (y as f32 + 0.5 - q[0][1]) * gy + (0.5 - q[0][0]) * gx;
                    for x in x0..=x1 { put(&mut b, x as usize, y as usize, (row + x as f32 * gx).clamp(zlo, zhi)); }
                }
            }
            // Wires and thin plates slip between samples: stamp whole pixels along the longest edge.
            let k = (0..3).max_by_key(|&k| (0..2).map(|a| (v[(k + 1) % 3][a] - v[k][a]).pow(2)).sum::<i64>()).unwrap();
            let (p, d) = (q[k], sub(q[(k + 1) % 3], q[k]));
            let len = d[0].abs().max(d[1].abs());
            if facing < -0.3 && len >= 2.0 && area2.abs() < 1.8 * len {
                for i in 0..=len as usize {
                    let f = i as f32 / len;
                    let (px, py, z) = (p[0] + d[0] * f, p[1] + d[1] * f, p[2] + d[2] * f);
                    if px < 0.0 || py < 0.0 { continue; }
                    let (px, py) = (px as usize & !1, py as usize & !1);
                    for (x, y) in [(px, py), (px + 1, py), (px, py + 1), (px + 1, py + 1)] {
                        if x >= w || y < top || y >= end || hidden(x, y, z) { continue; }
                        let k = (y - top) * w + x;
                        if z < b.z[k] - eps { (b.z[k], b.code[k]) = (z, code); }
                    }
                }
            }
        }
        if let Some((a, v)) = caps {
            for y in area[1]..area[3] { for x in area[0]..area[2] {
                let k = (y - top) * w + x;
                if wind[k] > 0 {
                    let z = (v - cam.world(a, x as f32 + 0.5, y as f32 + 0.5, 0.0)) / cam.f[a];
                    if z < b.z[k] - eps { b.z[k] = z; b.code[k] = CAP | part; }
                }
                wind[k] = 0;
            } }
        }
    }
    b
}

// ---------------------------------------------------------------- close-ups

/// One picture to take: a named view of everything, or a close-up of a spot.
#[derive(Clone)]
struct Shot { name: &'static str, f: V3, up: V3, spot: Option<Spot>, frame: Option<Box2>, hidden: bool }
/// Lowest and highest x and y, in studs from the model's middle, y down.
type Box2 = [[f32; 2]; 2];

/// Triangles of one part that a close-up is about.
#[derive(Clone)]
struct Spot { part: u32, tris: Vec<u32>, lo: V3, hi: V3 }

/// Side of the small pictures that close-ups are chosen by.
const LOOK: usize = 48;

impl Spot {
    fn new(m: &Model, tris: Vec<u32>) -> Option<Spot> {
        let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
        for p in tris.iter().flat_map(|&t| m.tris[t as usize].p) {
            for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); }
        }
        Some(Spot { part: m.tris[*tris.first()? as usize].part, tris, lo, hi })
    }
    fn mid(&self) -> V3 { std::array::from_fn(|k| (self.lo[k] + self.hi[k]) * 0.5) }
    fn diag(&self) -> f32 { let d = sub(self.hi, self.lo); dot(d, d).sqrt() }
    /// Leaves a margin for the neighbours, more of it around tiny things.
    fn fit(&self, m: &Model, cam: &mut Cam, t: f32) {
        cam.fit(self.tris.iter().map(|&i| &m.tris[i as usize]), m.diag * 0.1, [0.2 * t, 0.24 * t, 0.8 * t, 0.84 * t]);
    }
}

/// What a spot looks like from its best side.
struct Look {
    shot: Shot,
    /// How much of what faces the camera is not covered, about 0 to 1.
    seen: f32,
    /// Outlines in the picture, on the spot itself and elsewhere.
    lines: [usize; 2],
    /// Colours in the picture and how much of it each one takes.
    colors: Vec<(V3, f32)>,
}

/// Tries every side for each spot, preferring the one it is on.
fn looks(m: &Model, spots: &[Spot]) -> Vec<Look> {
    if spots.is_empty() { return vec![]; }
    let mut dirs = vec![];
    for (names, f) in [(["FRONT", "FRONT ABOVE", "FRONT BELOW"], [0.0, 0.0, 1.0]), (["REAR", "REAR ABOVE", "REAR BELOW"], [0.0, 0.0, -1.0]),
        (["LEFT", "LEFT ABOVE", "LEFT BELOW"], [1.0, 0.0, 0.0]), (["RIGHT", "RIGHT ABOVE", "RIGHT BELOW"], [-1.0, 0.0, 0.0f32])] {
        for (name, turn, pitch, weight) in [(0, -0.5, -0.5, 1.0), (0, 0.5, -0.5, 1.0), (1, 0.4, -1.5, 0.9), (2, 0.5, 0.6, 0.4)] {
            dirs.push((names[name], norm([f[0] + f[2] * turn, pitch, f[2] + f[0] * turn]), weight));
        }
    }
    let all = parallel(&dirs, |&(name, f, weight)| {
        let mut cam = Cam::new(f, [0.0, 1.0, 0.0], m.mid);
        let mut flat = projected(m, &cam);
        spots.iter().map(|s| {
            let old = (cam.s, cam.ox, cam.oy);
            s.fit(m, &mut cam, LOOK as f32);
            let k = cam.s / old.0;
            let (x, y) = (cam.ox - old.1 * k, cam.oy - old.2 * k);
            for q in flat.iter_mut().flatten() { (q[0], q[1]) = (q[0] * k + x, q[1] * k + y); }
            look(m, s, &cam, &flat, name, weight)
        }).collect::<Vec<_>>()
    });
    // The first of equals wins, whatever the last digits say.
    let mut all = all.into_iter();
    let first = all.next().unwrap();
    all.fold(first, |best, next| best.into_iter().zip(next).map(|(a, b)| if b.0 > a.0 * 1.001 { b } else { a }).collect()).into_iter().map(|l| l.1).collect()
}

/// A small picture of the spot, and how well it shows there.
fn look(m: &Model, s: &Spot, cam: &Cam, flat: &[[V3; 3]], name: &'static str, weight: f32) -> (f32, Look) {
    let solid = raster(m, cam, flat, LOOK, LOOK, 0, LOOK, false);
    let glass = m.alpha.iter().any(|a| *a < 1.0).then(|| raster(m, cam, flat, LOOK, LOOK, 0, LOOK, true));
    let mut own = vec![false; m.tris.len()];
    for &t in &s.tris { own[t as usize] = true; }
    let cap = |c: u32| c & BACK == 0 && c & CAP != 0;
    let tri = |c: u32| &m.tris[(c & !BACK) as usize];
    let mine = |c: u32| c != NONE && !cap(c) && own[(c & !BACK) as usize];
    let shown = (0..LOOK * LOOK).filter(|&i| mine(solid.code[i]) || glass.as_ref().is_some_and(|g| g.z[i] < solid.z[i] && mine(g.code[i]))).count() as f32;
    // What would show with nothing in the way, not counting how it covers itself.
    let whole: f32 = s.tris.iter().filter(|&&t| dot(m.tris[t as usize].face, cam.f) < 0.0).map(|&t| {
        let [a, b, c] = flat[t as usize];
        ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() * 0.5
    }).sum();
    let seen = shown / whole.max(1.0);
    // Where the spot sits in the prop, -1 to 1 along each axis.
    let mid = s.mid();
    let at: V3 = std::array::from_fn(|k| (mid[k] - m.mid[k]) / ((m.hi[k] - m.lo[k]) * 0.5).max(m.diag * 1e-3));
    let score = shown / (cam.s * cam.s) * weight * (1.0 - 0.35 * dot(at, cam.f)).max(0.1);

    let part = |c: u32| if c == NONE || cap(c) { c } else { tri(c).part };
    let edge = |a: u32, b: u32| a != b && (part(a) != part(b) || !cap(a) && dot(tri(a).face, tri(b).face) < 0.85);
    let mut lines = [0; 2];
    for (i, &a) in solid.code.iter().enumerate().filter(|(i, _)| i % LOOK < LOOK - 1 && i / LOOK < LOOK - 1) {
        for b in [solid.code[i + 1], solid.code[i + LOOK]] { if edge(a, b) { lines[!(mine(a) || mine(b)) as usize] += 1; } }
    }
    let mut colors: Vec<(V3, f32)> = vec![];
    let drawn = solid.code.iter().filter(|c| **c != NONE).count() as f32;
    for &c in solid.code.iter().filter(|c| **c != NONE) {
        let color = m.color[(part(c) & !CAP) as usize];
        match colors.iter_mut().find(|c| c.0 == color) { Some(c) => c.1 += 1.0 / drawn, None => colors.push((color, 1.0 / drawn)) }
    }
    let shot = Shot { name, f: cam.f, up: [0.0, 1.0, 0.0], spot: Some(s.clone()), frame: None, hidden: seen < 0.05 };
    (score, Look { shot, seen, lines, colors })
}

/// Pieces of every part, those of one part that nearly touch taken together.
fn pieces(scene: &Scene, m: &Model) -> Vec<Spot> {
    fn root(up: &mut [u32], mut i: u32) -> u32 {
        while up[i as usize] != i { up[i as usize] = up[up[i as usize] as usize]; i = up[i as usize]; }
        i
    }
    let (mut all, mut from) = (vec![], 0);
    for p in &scene.parts {
        let mut up: Vec<u32> = (0..p.mesh.pos.len() as u32).collect();
        for t in &p.mesh.tri { for k in 1..3 { let (a, b) = (root(&mut up, t[0]), root(&mut up, t[k])); up[a.max(b) as usize] = a.min(b); } }
        let mut slot = vec![usize::MAX; up.len()];
        let mut own: Vec<Vec<u32>> = vec![];
        for (i, t) in p.mesh.tri.iter().enumerate() {
            let r = root(&mut up, t[0]) as usize;
            if slot[r] == usize::MAX { slot[r] = own.len(); own.push(vec![]); }
            own[slot[r]].push((from + i) as u32);
        }
        from += p.mesh.tri.len();
        // Leaves and gravel are texture, not details.
        if own.len() > 200 { continue; }
        let mut done: Vec<Spot> = vec![];
        for mut s in own.into_iter().filter_map(|t| Spot::new(m, t)) {
            while let Some(i) = done.iter().position(|d| (0..3).all(|k| d.lo[k] - s.hi[k] < m.diag * 0.02 && s.lo[k] - d.hi[k] < m.diag * 0.02)) {
                let mut d = done.remove(i);
                d.tris.append(&mut s.tris);
                s = Spot::new(m, d.tris).unwrap();
            }
            done.push(s);
        }
        all.extend(done);
    }
    all
}

/// Up to two close-ups worth having without being asked: small spots with the most outlines in the frame.
fn details(scene: &Scene, m: &Model) -> Vec<Shot> {
    if scene.parts.len() < 4 { return vec![]; }
    let mut spots: Vec<Spot> = vec![];
    let mut all = pieces(scene, m);
    all.sort_by(|a, b| a.lo[2].total_cmp(&b.lo[2]));
    // One plain box has nothing to look at. Baked shading splits faces but adds no new planes.
    let plain = |s: &Spot| {
        let mut planes: Vec<[i32; 4]> = vec![];
        s.tris.iter().all(|&t| {
            let t = &m.tris[t as usize];
            let [x, y, z] = t.face.map(|c| (c * 20.0).round() as i32);
            let p = [x, y, z, (dot(t.face, sub(t.p[0], m.mid)) / m.diag * 500.0).round() as i32];
            if !planes.contains(&p) { planes.push(p); }
            planes.len() <= 6
        })
    };
    for s in all.into_iter().filter(|s| s.diag() < 0.32 * m.diag && !plain(s)) {
        // Of things that come in pairs or rows, the front one will do.
        let size = |s: &Spot| sub(s.hi, s.lo);
        let same = |o: &Spot| m.color[o.part as usize] == m.color[s.part as usize] && (0..3).all(|k| (size(o)[k] - size(&s)[k]).abs() < 0.01 * m.diag);
        if !spots.iter().any(same) { spots.push(s); }
    }
    // Enough for any prop with a few things to look at; a scene of hundreds must not take ages.
    spots.sort_by(|a, b| b.diag().total_cmp(&a.diag()));
    spots.truncate(24);
    // Its own outlines count most, and smaller things gain more from being shown large.
    let detail = |l: &Look| l.lines[0] as f32 + l.lines[1] as f32 / 4.0;
    let score = |l: &Look| detail(l) / (0.2 + l.shot.spot.as_ref().unwrap().diag() / m.diag);
    let found: Vec<Look> = looks(m, &spots).into_iter().filter(|l| l.seen > 0.3 && detail(l) > 150.0).collect();
    let best = |f: &dyn Fn(&Look) -> f32| found.iter().map(|l| (f(l), l)).filter(|l| l.0 > 0.0).reduce(|a, b| if b.0 > a.0 { b } else { a }).map(|l| l.1);
    let Some(first) = best(&score) else { return vec![] };
    // The second one should be somewhere else and not have the same colours.
    let mid = |l: &Look| l.shot.spot.as_ref().unwrap().mid();
    let second = best(&|l| {
        let d = sub(mid(l), mid(first));
        if dot(d, d).sqrt() < 0.1 * m.diag { return 0.0; }
        let alike: f32 = l.colors.iter().map(|c| first.colors.iter().find(|o| o.0 == c.0).map_or(0.0, |o| o.1.min(c.1))).sum();
        score(l) * (1.2 - alike)
    });
    [Some(first), second].into_iter().flatten().map(|l| l.shot.clone()).collect()
}

// ---------------------------------------------------------------- one tile

struct Tile<'a> { m: &'a Model, shot: Shot, axis_view: bool, t: usize, fs: i32, cam: Cam, cam2: Cam, flat: Vec<[V3; 3]>,
    ground: Option<Ground>, step: f32, every: i32, plot: [f32; 4], bad: AtomicUsize }

impl<'a> Tile<'a> {
fn new(m: &'a Model, view: &Shot, t: usize) -> Tile<'a> {
    let &Shot { f, up, .. } = view;
    let mut cam = Cam::new(f, up, m.mid);
    let tf = t as f32;
    let fs = ((tf / 300.0).round() as i32).max(1); // font scale
    let cw = 6.0 * fs as f32;
    let header = 20.0 * fs as f32;
    let whole = |cam: &mut Cam, to| match view.frame { Some(b) => cam.frame(b, m.diag * 1e-4, to), None => cam.fit(m.tris.iter(), m.diag * 1e-4, to) };
    let axis_view = f.iter().filter(|c| **c != 0.0).count() == 1;
    let (ax, ay) = (major(cam.r), major(cam.u));
    let (mut step, mut every, mut plot) = (1.0, 1, [0.0, header, tf, tf]);
    if axis_view {
        // The left margin depends on label width, which depends on the zoom: settle by repetition.
        let mut chars = 3.0f32;
        for _ in 0..3 {
            plot = [(chars + 0.8) * cw, header, tf - 0.02 * tf, tf - 11.0 * fs as f32];
            let pad = 0.035 * tf;
            whole(&mut cam, [plot[0] + pad, plot[1] + pad, plot[2] - pad, plot[3] - pad]);
            step = grid_step(cam.s, tf);
            let widest = [(ax, plot[0], plot[2]), (ay, plot[1], plot[3])].map(|(k, a, b)| [a, b].map(|e| {
                let near = m.mid[k] + cam.world(k, e, e, 0.0);
                num((near / step).round() * step).len()
            }).into_iter().max().unwrap() as f32);
            every = [1, 2, 5, 10, 20, 50].into_iter().find(|&e| e as f32 * step * cam.s >= (widest[0].max(2.0) + 1.2) * cw).unwrap_or(100);
            chars = widest[1].clamp(2.0, 10.0);
        }
    } else {
        let pad = 0.1 * tf;
        match &view.spot {
            Some(s) => s.fit(m, &mut cam, tf),
            None => whole(&mut cam, [pad, 0.14 * tf, tf - pad, tf - pad]),
        }
        step = grid_step(cam.s, tf);
    }
    let cam2 = Cam { s: cam.s * 2.0, ox: cam.ox * 2.0, oy: cam.oy * 2.0, ..cam };
    let ground = (!axis_view).then(|| Ground::new(m, &cam, step, tf));
    Tile { m, shot: view.clone(), axis_view, t, fs, flat: projected(m, &cam2), cam, cam2, ground, step, every, plot, bad: AtomicUsize::new(0) }
}

/// Draw a few pixel rows from `y` into `px`, whose rows are `w` wide, starting at column `x`.
fn strip(&self, y: usize, px: &mut [u8], x: usize, w: usize) {
    let (n, t2) = (px.len() / 3 / w, self.t * 2);
    // Outlines look two samples up and down.
    let draw = |glass| raster(self.m, &self.cam2, &self.flat, t2, t2, (y * 2).saturating_sub(2), ((y + n) * 2 + 2).min(t2), glass);
    let (buf, front) = (draw(false), self.m.alpha.iter().any(|a| *a < 1.0).then(|| draw(true)));
    let paint = |buf| Painter { m: self.m, flat: &self.flat, cam: &self.cam2, buf, ground: self.ground.as_ref(), step: self.step, plot: self.plot.map(|v| v * 2.0) };
    let (p, front) = (paint(&buf), front.as_ref().map(paint));
    for (i, row) in px.chunks_exact_mut(w * 3).enumerate() {
        self.bad.fetch_add(p.resolve(front.as_ref(), y + i, &mut row[x * 3..][..self.t * 3]), Ordering::Relaxed);
    }
}

/// Labels and rulers. `what` follows the name of the view.
fn overlay(&self, im: &mut Image, what: &str) {
    let Tile { m, shot, axis_view, t, fs, cam, step, every, plot, .. } = self;
    let (axis_view, t, fs, step, every, plot) = (*axis_view, *t, *fs, *step, *every, *plot);
    let (tf, cw, (ax, ay)) = (t as f32, 6.0 * fs as f32, (major(cam.r), major(cam.u)));
    let bad = self.bad.load(Ordering::Relaxed) > 2;

    // Header: what this is, then how big it is.
    let mut line = vec![(format!("{}{what}", shot.name.to_uppercase()), INK)];
    if let Some(s) = &shot.spot {
        let name: String = m.names[s.part as usize].chars().take(20).collect();
        line = vec![(name.to_uppercase(), AXIS[2]), (format!("FROM {}", shot.name), INK)];
        if shot.hidden { line.push(("HIDDEN".into(), CUT)); }
    }
    if let Some((a, v)) = m.cut { line.push((format!("CUT AWAY {}>{}", XYZ[a], num(v)), CUT)); }
    if bad { line.push(("BACKFACES!".into(), [200, 0, 200])); }
    // The axis cross stands at the end of the line.
    let room = shot.spot.is_none() || line.iter().map(|w| w.0.len() + 1).sum::<usize>() < 28;
    if !axis_view && room { line.push((format!("GRID {}", num(step)), [110, 114, 122])); }
    // A close-up fills its tile, so the words need a ground of their own.
    if shot.spot.is_some() { im.rect(1.0, 1.0, tf, 20.0 * fs as f32, BG); }
    im.line(2 * fs, 2 * fs, fs, &line);
    let size = shot.spot.as_ref().map_or(sub(m.hi, m.lo), |s| sub(s.hi, s.lo));
    let label = |k: usize| (format!("{} {}", XYZ[k], num(size[k])), AXIS[k]);
    if !axis_view {
        im.line(2 * fs, 11 * fs, fs, &[label(0), label(1), label(2), ("STUDS".into(), INK)]);
        let c = [0.92 * tf, 0.08 * tf];
        for k in 0..3 {
            let d = [cam.r[k] * tf * 0.045, -cam.u[k] * tf * 0.045];
            im.stroke(c, [c[0] + d[0], c[1] + d[1]], (tf / 256.0).max(1.0), AXIS[k]);
            im.text((c[0] + d[0] * 1.45 - cw * 0.4) as i32, (c[1] + d[1] * 1.45) as i32 - 3 * fs, fs, XYZ[k], AXIS[k]);
        }
        return;
    }
    im.line(2 * fs, 11 * fs, fs, &[("WIDE".into(), INK), label(ax), ("HIGH".into(), INK), label(ay), ("STUDS".into(), INK)]);
    let front = [("< FRONT", cam.r[2]), ("FRONT >", -cam.r[2]), ("FRONT DOWN", cam.u[2]), ("FRONT UP", -cam.u[2])]
        .into_iter().find(|d| d.1 > 0.5).map_or("", |d| d.0);
    if m.cut.is_none() && !bad { im.text(t as i32 - front.len() as i32 * 6 * fs - fs, 2 * fs, fs, front, AXIS[2]); }

    // Rulers in world coordinates; the thick bar is the model's extent.
    let [x0, y0, x1, y1] = plot;
    let s1 = fs as f32;
    for (k, horizontal) in [(ax, true), (ay, false)] {
        let at = |v: f32| if horizontal { cam.ox + (v - m.mid[k]) * cam.r[k] * cam.s } else { cam.oy - (v - m.mid[k]) * cam.u[k] * cam.s };
        let (lo, hi) = if horizontal { (x0, x1) } else { (y0, y1) };
        let mut bar = |a: f32, b: f32, w: f32, c| {
            let (a, b) = (a.min(b), a.max(b).max(a.min(b) + 1.0));
            if horizontal { im.rect(a, y1, b, y1 + w, c) } else { im.rect(x0 - w, a, x0, b, c) }
        };
        bar(lo, hi, 1.0, [130, 134, 142]);
        bar(at(m.lo[k]), at(m.hi[k]), (1.5 * s1).ceil(), AXIS[k]);
        let ends = [lo, hi].map(|e| m.mid[k] + cam.world(k, e, e, 0.0));
        let big = step * every as f32;
        let (a, b) = ((ends[0].min(ends[1]) / big).ceil() as i64, (ends[0].max(ends[1]) / big).floor() as i64);
        for i in a..=b {
            let (v, s) = (at(i as f32 * big), num(i as f32 * big));
            let len = (s.len() as f32 * 6.0 - 1.0) * s1;
            if horizontal {
                if v - len / 2.0 < x0 || v + len / 2.0 > tf { continue; }
                im.rect(v - 0.5, y1, v + 0.5, y1 + 2.0 * s1, INK);
                im.text((v - len / 2.0) as i32, y1 as i32 + 3 * fs, fs, &s, INK);
            } else {
                if v - 4.0 * s1 < y0 || v + 4.0 * s1 > y1 { continue; }
                im.rect(x0 - 2.0 * s1, v - 0.5, x0, v + 0.5, INK);
                im.text((x0 - 3.0 * s1 - len) as i32, v as i32 - 3 * fs, fs, &s, INK);
            }
        }
    }
    im.text(2 * fs, y1 as i32 + 3 * fs, fs, XYZ[ax], AXIS[ax]);
}
}

fn major(v: V3) -> usize { (0..3).max_by(|&a, &b| v[a].abs().total_cmp(&v[b].abs())).unwrap() }

/// One stud if that reads well at this zoom, otherwise a 1-2-5 step.
fn grid_step(px_per_stud: f32, tile: f32) -> f32 {
    let min = tile / 32.0 / px_per_stud;
    if (0.12..=1.0).contains(&min) { return 1.0; }
    let e = min.log10().floor() as i32;
    [1.0, 2.0, 5.0, 10.0, 20.0].into_iter()
        .map(|k| if e < 0 { k / 10f32.powi(-e) } else { k * 10f32.powi(e) }).find(|s| *s >= min).unwrap_or(min)
}

/// Short decimal: about four significant digits, no trailing zeros.
fn num(v: f32) -> String {
    let digits = if v == 0.0 { 0 } else { (3 - v.abs().log10().floor() as i32).clamp(0, 6) as usize };
    let s = format!("{v:.digits$}");
    let s = if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.') } else { &s };
    if s == "-0" { "0".into() } else { s.into() }
}

/// Floor under the iso views: grid, blurred contact shadow and the word FRONT (or REAR, from behind).
struct Ground { lo: [f32; 2], hi: [f32; 2], y: f32, cell: f32, shadow: Vec<f32>, res: f32, front: bool }
const SH: usize = 128;

impl Ground {
    fn new(m: &Model, cam: &Cam, step: f32, tile: f32) -> Ground {
        let cell = tile / 180.0 / cam.s;
        let pad = 12.0 * cell;
        // All relative to m.mid.
        let lo = [0, 2].map(|k| ((m.lo[k] - pad) / step).floor() * step - m.mid[k]);
        let hi = [0, 2].map(|k| ((m.hi[k] + pad) / step).ceil() * step - m.mid[k]);
        // Look up from below: depth is height over the floor.
        let s = (SH as f32 - 1.0) / (hi[0] - lo[0]).max(hi[1] - lo[1]);
        let up = Cam { r: [1.0, 0.0, 0.0], u: [0.0, 0.0, -1.0], f: [0.0, 1.0, 0.0], mid: m.mid, s, ox: -lo[0] * s, oy: -lo[1] * s };
        let y = m.lo[1] - m.mid[1];
        let mut shadow: Vec<f32> = raster(m, &up, &projected(m, &up), SH, SH, 0, SH, false).z.iter().map(|z| (-(z - y).max(0.0) / (0.07 * m.diag)).exp()).collect();
        for stride in [1, SH, 1, SH] {
            let src = shadow.clone();
            for i in 2 * SH..SH * SH - 2 * SH {
                shadow[i] = (src[i - 2 * stride] + src[i - stride] + src[i] + src[i + stride] + src[i + 2 * stride]) * 0.2;
            }
        }
        Ground { lo, hi, y, cell, shadow, res: s, front: cam.f[2] > 0.0 }
    }

    fn color(&self, m: &Model, x: f32, z: f32, step: f32, px: f32) -> Rgb {
        if x < self.lo[0] || x > self.hi[0] || z < self.lo[1] || z > self.hi[1] { return BG; }
        let (wx, wz) = (x + m.mid[0], z + m.mid[2]);
        let on = |v: f32| (v - (v / step).round() * step).abs() < 0.6 * px;
        let mut c = [229, 231, 235];
        if on(wx) || on(wz) { c = [200, 204, 211]; }
        if wz.abs() < 0.8 * px { c = [226, 150, 150]; }
        if wx.abs() < 0.8 * px { c = [150, 170, 228]; }
        // Text lies flat outside the footprint, so it can never cover the model.
        let (s, u, v) = if self.front { ("FRONT", -x, m.lo[2] - m.mid[2] - z) } else { ("REAR", x, z - (m.hi[2] - m.mid[2])) };
        let (u, v) = (u / self.cell + s.len() as f32 * 3.0, v / self.cell - 2.5);
        if u >= 0.0 && v >= 0.0 && s.as_bytes().get(u as usize / 6).is_some_and(|&g| glyph(g, u as usize % 6, v as usize)) { c = AXIS[2]; }
        let (gx, gz) = ((x - self.lo[0]) * self.res - 0.5, (z - self.lo[1]) * self.res - 0.5);
        let (ix, iz) = ((gx.max(0.0) as usize).min(SH - 2), (gz.max(0.0) as usize).min(SH - 2));
        let (fx, fz) = ((gx - ix as f32).clamp(0.0, 1.0), (gz - iz as f32).clamp(0.0, 1.0));
        let row = |z: usize| self.shadow[z * SH + ix] * (1.0 - fx) + self.shadow[z * SH + ix + 1] * fx;
        let a = row(iz) * (1.0 - fz) + row(iz + 1) * fz;
        c.map(|c| (c as f32 * (1.0 - 0.45 * a)) as u8)
    }
}

/// Turns the 2x sample buffer into pixels. `ground` is None in the axis views.
struct Painter<'a> { m: &'a Model, flat: &'a [[V3; 3]], cam: &'a Cam, buf: &'a Buf, ground: Option<&'a Ground>, step: f32, plot: [f32; 4] }

impl Painter<'_> {
    fn at(&self, x: usize, y: usize) -> usize { (y - self.buf.top) * self.buf.w + x }

    fn part(&self, c: u32) -> u32 { if c & BACK == 0 && c & CAP != 0 { c } else { self.m.tris[(c & !BACK) as usize].part } }

    fn normal(&self, code: u32, x: usize, y: usize) -> V3 {
        let t = &self.m.tris[code as usize];
        if t.n[0] == t.n[1] && t.n[1] == t.n[2] { return t.n[0]; }
        let w = self.weights(code, x, y);
        norm(std::array::from_fn(|k| (0..3).map(|i| t.n[i][k] * w[i]).sum()))
    }

    /// How much each corner of a triangle counts at a sample.
    fn weights(&self, code: u32, x: usize, y: usize) -> [f32; 3] {
        let [a, b, c] = self.flat[code as usize];
        let (px, py) = (x as f32 + 0.5 - a[0], y as f32 + 0.5 - a[1]);
        let (e, f) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
        let d = e[0] * f[1] - e[1] * f[0];
        if d.abs() < 1e-6 { return [1.0, 0.0, 0.0]; }
        let v = ((px * f[1] - py * f[0]) / d).clamp(0.0, 1.0);
        let w = ((e[0] * py - e[1] * px) / d).clamp(0.0, 1.0 - v);
        [1.0 - v - w, v, w]
    }

    fn fill(&self, code: u32, x: usize, y: usize) -> Rgb {
        if code & BACK != 0 { return MAGENTA; }
        if code & CAP != 0 {
            // Hatch direction alternates by part, as in an engineering section.
            let d = if code & 1 == 0 { x + y } else { x + self.buf.h - y };
            return if d / (self.buf.w / 256).max(1) % 6 < 2 { [168, 32, 16] } else { [255, 150, 120] };
        }
        let t = &self.m.tris[code as usize];
        let baked = if t.shade == [1.0; 3] { 1.0 } else { let w = self.weights(code, x, y); (0..3).map(|i| t.shade[i] * w[i]).sum() };
        self.m.shade(t.part, self.normal(code, x, y), baked * self.stud(t, x, y), self.cam.f)
    }

    /// Brightness of the stud texture as Roblox puts it on: square studs of the part's own size, from the part's centre.
    fn stud(&self, t: &Tri, x: usize, y: usize) -> f32 {
        let Some((c, w)) = self.m.studs[t.part as usize] else { return 1.0 };
        let a = major(t.face);
        let (sx, sy, z) = (x as f32 + 0.5, y as f32 + 0.5, self.buf.z[self.at(x, y)]);
        let off = |k: usize| ((self.cam.world(k, sx, sy, z) - c[k]) / w).rem_euclid(1.0) - 0.5;
        let (u, v) = (off(if a == 0 { 2 } else { 0 }), off(if a == 1 { 2 } else { 1 }));
        let d = u.abs().max(v.abs());
        if !(0.21..0.3).contains(&d) { 1.0 } else if v.abs() == d && v > 0.0 { 0.5 } else { 0.68 }
    }

    /// Judged by part colour, not shading, so one line never changes ink halfway.
    fn dark(&self, code: u32) -> bool {
        code & (BACK | CAP) == 0 && dot(self.m.color[self.part(code) as usize], [0.21, 0.72, 0.07]) < 0.085
    }

    /// Depth of `code`'s plane at an offset in samples from a sample at depth z.
    fn extend(&self, code: u32, z: f32, dx: f32, dy: f32) -> f32 {
        let n = self.m.tris[(code & !BACK) as usize].face;
        let nf = dot(n, self.cam.f);
        if nf.abs() < 1e-3 { return z; }
        z - (dot(n, self.cam.r) * dx - dot(n, self.cam.u) * dy) / (nf * self.cam.s)
    }

    /// 0 = no line, 1 = soft crease, 2 = part boundary or occluding edge. The line sits on the
    /// far side, so thin parts keep their colour.
    fn edge(&self, x: usize, y: usize, code: u32) -> (u8, u32) {
        let (w, h) = (self.buf.w as i32, self.buf.h as i32);
        let z = self.buf.z[self.at(x, y)];
        let mut best = (0, code);
        for (dx, dy) in [(1, 0), (0, 1), (-1, 0), (0, -1)] {
            let (nx, ny) = (x as i32 + dx, y as i32 + dy);
            if nx < 0 || ny < 0 || nx >= w || ny >= h { continue; }
            let k = self.at(nx as usize, ny as usize);
            let (c, qz) = (self.buf.code[k], self.buf.z[k]);
            if c == code || c == NONE { continue; }
            let near = qz < z || qz == z && dx + dy > 0;
            if self.part(c) != self.part(code) || (c ^ code) & BACK != 0 {
                if near { return (2, c); }
                continue;
            }
            let (ex, ey) = (dx as f32, dy as f32);
            let jump = (self.extend(code, z, ex, ey) - qz).abs().min((self.extend(c, qz, -ex, -ey) - z).abs());
            if jump * self.cam.s > 3.0 {
                if near { return (2, c); }
            } else if code & BACK == 0 && dx + dy > 0
                && dot(self.normal(code, x, y), self.normal(c, nx as usize, ny as usize)) < 0.9 { best = (1, c); }
        }
        best
    }

    fn empty(&self, x: usize, y: usize) -> Rgb {
        let (w, code) = (self.buf.w, &self.buf.code);
        // Two-sample silhouette on the background side.
        for d in 1..=2 {
            let i = self.at(x, y);
            if x >= d && code[i - d] != NONE || x + d < w && code[i + d] != NONE
                || y >= d && code[i - d * w] != NONE || y + d < self.buf.h && code[i + d * w] != NONE { return INK; }
        }
        let (sx, sy) = (x as f32 + 0.5, y as f32 + 0.5);
        if sx < self.plot[0] || sx > self.plot[2] || sy < self.plot[1] || sy > self.plot[3] { return BG; }
        let (m, cam) = (self.m, self.cam);
        if let Some(g) = self.ground {
            let z = (g.y - cam.world(1, sx, sy, 0.0)) / cam.f[1];
            return g.color(m, cam.world(0, sx, sy, z), cam.world(2, sx, sy, z), self.step, 2.0 / cam.s);
        }
        let mut c = BG;
        for k in [major(cam.r), major(cam.u)] {
            let v = m.mid[k] + cam.world(k, sx, sy, 0.0);
            let off = (v - (v / self.step).round() * self.step) * cam.s;
            if (-1.0..1.0).contains(&off) { c = if v.abs() * cam.s < 1.5 { [150, 155, 166] } else if c == BG { GRID } else { c }; }
        }
        c
    }

    /// Colour of a sample that hit something, with its outline.
    fn sample(&self, code: u32, x: usize, y: usize) -> Rgb {
        let c = self.fill(code, x, y);
        let (e, other) = self.edge(x, y, code);
        if e == 0 { return c; }
        // Ink vanishes between two dark faces, so rule those in light grey.
        let ink = if self.dark(code) && self.dark(other) { [160, 165, 175] } else { INK };
        if e == 2 { ink } else { std::array::from_fn(|k| ((c[k] as u32 * 3 + ink[k] as u32 * 5) / 8) as u8) }
    }

    /// Average 2x2 samples into one row of RGB. `front` holds the see-through parts.
    /// Returns how many pixels show only broken (back) faces; rounding along a thin edge can show single samples of one.
    fn resolve(&self, front: Option<&Painter>, row: usize, out: &mut [u8]) -> usize {
        const FRAME: Rgb = [150, 154, 162];
        let mut bad = 0;
        for (i, o) in out.chunks_exact_mut(3).enumerate() {
            if row == 0 || i == 0 { o.copy_from_slice(&FRAME); continue; }
            let (mut sum, mut behind) = ([2u32; 3], 0);
            for s in 0..4 {
                let (x, y) = (i * 2 + s % 2, row * 2 + s / 2);
                let k = self.at(x, y);
                let code = self.buf.code[k];
                let mut back = code != NONE && code & BACK != 0;
                let mut c = if code == NONE { self.empty(x, y) } else { self.sample(code, x, y) };
                if let Some(f) = front.filter(|f| f.buf.code[k] != NONE && f.buf.z[k] < self.buf.z[k]) {
                    let code = f.buf.code[k];
                    back |= code & BACK != 0;
                    let (g, a) = (f.sample(code, x, y), if code & CAP != 0 && code & BACK == 0 { 1.0 } else { self.m.alpha[f.part(code) as usize] });
                    c = std::array::from_fn(|k| (c[k] as f32 * (1.0 - a) + g[k] as f32 * a + 0.5) as u8);
                }
                for k in 0..3 { sum[k] += c[k] as u32; }
                behind += back as usize;
            }
            bad += (behind == 4) as usize;
            for k in 0..3 { o[k] = (sum[k] / 4) as u8; }
        }
        bad
    }
}

// ---------------------------------------------------------------- overlay drawing

/// One tile of the sheet: `at` is its first pixel, `w` the sheet's width.
struct Image<'a> { t: i32, at: usize, w: usize, px: &'a mut [u8] }

impl Image<'_> {
    fn rect(&mut self, x0: f32, y0: f32, x1: f32, y1: f32, c: Rgb) {
        let r = |v: f32| (v.round() as i32).clamp(0, self.t);
        for y in r(y0)..r(y1) { for x in r(x0)..r(x1) {
            let o = (self.at + y as usize * self.w + x as usize) * 3;
            self.px[o..o + 3].copy_from_slice(&c);
        } }
    }
    fn stroke(&mut self, a: [f32; 2], b: [f32; 2], w: f32, c: Rgb) {
        let n = (b[0] - a[0]).abs().max((b[1] - a[1]).abs()).ceil().max(1.0);
        for i in 0..=n as i32 {
            let f = i as f32 / n;
            let (x, y) = (a[0] + (b[0] - a[0]) * f - w / 2.0, a[1] + (b[1] - a[1]) * f - w / 2.0);
            self.rect(x, y, x + w, y + w, c);
        }
    }
    fn text(&mut self, x: i32, y: i32, s: i32, text: &str, c: Rgb) {
        for (i, g) in text.bytes().enumerate() {
            for (dx, dy) in (0..35).map(|k| (k % 5, k / 5)).filter(|&(dx, dy)| glyph(g, dx as usize, dy as usize)) {
                let (px, py) = ((x + (i as i32 * 6 + dx) * s) as f32, (y + dy * s) as f32);
                self.rect(px, py, px + s as f32, py + s as f32, c);
            }
        }
    }
    /// Coloured words on one line, shrunk if they would reach the axis gizmo.
    fn line(&mut self, mut x: i32, y: i32, mut s: i32, words: &[(String, Rgb)]) {
        let chars: i32 = words.iter().map(|w| w.0.len() as i32 + 1).sum();
        while s > 1 && x + chars * 6 * s > self.t * 7 / 8 { s -= 1; }
        for (w, c) in words {
            self.text(x, y, s, w, *c);
            x += (w.len() as i32 + 1) * 6 * s;
        }
    }
}

/// 5x7 font for '!' and '+'..'Z', one byte per column, low bit on top.
fn glyph(ch: u8, x: usize, y: usize) -> bool {
    const FONT: &[u8; 240] = b"\x08\x08\x3E\x08\x08\0\x50\x30\0\0\x08\x08\x08\x08\x08\0\x60\x60\0\0\x20\x10\x08\x04\x02\
\x3E\x41\x41\x41\x3E\0\x42\x7F\x40\0\x42\x61\x51\x49\x46\x21\x41\x45\x4B\x31\x18\x14\x12\x7F\x10\
\x27\x45\x45\x45\x39\x3C\x4A\x49\x49\x30\x01\x71\x09\x05\x03\x36\x49\x49\x49\x36\x06\x49\x49\x29\x1E\
\0\x36\x36\0\0\0\x56\x36\0\0\x08\x14\x22\x41\0\x14\x14\x14\x14\x14\0\x41\x22\x14\x08\x02\x01\x51\x09\x06\x3E\x41\x5D\x55\x1E\
\x7E\x11\x11\x11\x7E\x7F\x49\x49\x49\x36\x3E\x41\x41\x41\x22\x7F\x41\x41\x22\x1C\x7F\x49\x49\x49\x41\
\x7F\x09\x09\x09\x01\x3E\x41\x49\x49\x7A\x7F\x08\x08\x08\x7F\0\x41\x7F\x41\0\x20\x40\x41\x3F\x01\
\x7F\x08\x14\x22\x41\x7F\x40\x40\x40\x40\x7F\x02\x0C\x02\x7F\x7F\x04\x08\x10\x7F\x3E\x41\x41\x41\x3E\
\x7F\x09\x09\x09\x06\x3E\x41\x51\x21\x5E\x7F\x09\x19\x29\x46\x46\x49\x49\x49\x31\x01\x01\x7F\x01\x01\
\x3F\x40\x40\x40\x3F\x1F\x20\x40\x20\x1F\x3F\x40\x38\x40\x3F\x63\x14\x08\x14\x63\x07\x08\x70\x08\x07\x61\x51\x49\x45\x43";
    if x > 4 || y > 6 { return false; }
    let col = match ch { b'!' => if x == 2 { 0x5F } else { 0 }, b'+'..=b'Z' => FONT[(ch - b'+') as usize * 5 + x], _ => 0 };
    col >> y & 1 == 1
}

// ---------------------------------------------------------------- PNG

fn crc32(data: &[u8]) -> u32 {
    let table: [u32; 256] = std::array::from_fn(|i| (0..8).fold(i as u32, |c, _| if c & 1 == 1 { c >> 1 ^ 0xEDB8_8320 } else { c >> 1 }));
    !data.iter().fold(!0, |c, b| c >> 8 ^ table[(c as u8 ^ b) as usize])
}

fn png(w: usize, h: usize, rgb: &[u8]) -> Vec<u8> {
    use miniz_oxide::deflate::core::{compress_to_output, create_comp_flags_from_zip_params, CompressorOxide, TDEFLFlush, TDEFLStatus};
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut chunk = |kind: &[u8; 4], fill: &mut dyn FnMut(&mut Vec<u8>)| {
        let from = out.len();
        out.extend([0; 4]);
        out.extend_from_slice(kind);
        fill(&mut out);
        let len = (out.len() - from - 8) as u32;
        out[from..from + 4].copy_from_slice(&len.to_be_bytes());
        let crc = crc32(&out[from + 4..]);
        out.extend(crc.to_be_bytes());
    };
    chunk(b"IHDR", &mut |o| {
        for n in [w, h] { o.extend((n as u32).to_be_bytes()); }
        o.extend([8, 2, 0, 0, 0]);
    });
    chunk(b"IDAT", &mut |o| {
        let mut z = CompressorOxide::new(create_comp_flags_from_zip_params(1, 1, 0));
        let mut line = Vec::with_capacity(w * 3 + 1);
        for y in 0..h {
            let row = &rgb[y * w * 3..][..w * 3];
            line.clear();
            line.push(if y == 0 { 0 } else { 2 }); // "up": grids and flat faces turn into zeros
            if y == 0 { line.extend_from_slice(row); }
            else { line.extend(row.iter().zip(&rgb[(y - 1) * w * 3..]).map(|(a, b)| a.wrapping_sub(*b))); }
            let last = y + 1 == h;
            let (s, _) = compress_to_output(&mut z, &line, if last { TDEFLFlush::Finish } else { TDEFLFlush::None }, |b| { o.extend_from_slice(b); true });
            assert!(s == if last { TDEFLStatus::Done } else { TDEFLStatus::Okay });
        }
    });
    chunk(b"IEND", &mut |_| {});
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{test_box, Mesh, Part};

    fn part(color: Rgb, mesh: Mesh) -> Part { Part { name: "p".into(), color, pivot: [0.0; 3], mesh, crease: 35.0, mat: "plastic", stud: 1.0, alpha: 1.0, shade: vec![] } }
    fn scene(parts: Vec<Part>) -> Scene { Scene { name: "s".into(), parts } }
    fn cube(lo: V3, hi: V3, c: Rgb) -> Part { part(c, test_box(lo, hi)) }
    fn opts(v: &[&str]) -> ViewOpts { ViewOpts { views: v.iter().map(|s| s.to_string()).collect(), tile: 256, cut: None, close: vec![], auto: false } }
    /// Mean position and count of matching pixels, away from the header, rulers and floor text.
    fn find(s: &Scene, o: &ViewOpts, f: impl Fn(&[u8]) -> bool) -> (f32, f32, usize) {
        let (w, h, px) = sheet(s, o).unwrap();
        let (mut x, mut y, mut n) = (0.0, 0.0, 0);
        for (i, _) in px.chunks_exact(3).enumerate().filter(|(i, c)| i / w > 40 && i / w < h - 14 && f(c)) { x += (i % w) as f32; y += (i / w) as f32; n += 1; }
        (x / n as f32, y / n as f32, n)
    }
    // Pure hues only: the overlay colours have all channels above 20.
    fn red(c: &[u8]) -> bool { c[0] > 120 && c[1] == c[2] && c[1] < 60 && c[1] != 40 }
    fn blue(c: &[u8]) -> bool { c[2] > 120 && c[0] == c[1] && c[0] < 60 }
    fn is_cap(c: &[u8]) -> bool { c == [255, 150, 120] }
    fn is_magenta(c: &[u8]) -> bool { c == MAGENTA }

    #[test]
    fn views_are_not_mirrored() {
        let pair = |a: V3, b: V3| scene(vec![cube(a, a.map(|c| c + 1.0), [255, 0, 0]), cube(b, b.map(|c| c + 1.0), [0, 0, 255])]);
        let s = pair([2.0, 0.0, -0.5], [-3.0, 0.0, -0.5]); // red at +X
        for (view, red_left) in [("front", true), ("rear", false), ("top", true), ("bottom", true), ("iso", true), ("back", false)] {
            let (r, b) = (find(&s, &opts(&[view]), red), find(&s, &opts(&[view]), blue));
            assert!(r.2 > 50 && b.2 > 50, "{view} lost a box");
            assert_eq!(r.0 < b.0, red_left, "{view} is mirrored");
        }
        let s = pair([-0.5, 0.0, -3.0], [-0.5, 0.0, 2.0]); // red at the front (-Z)
        let pos = |v: &str| (find(&s, &opts(&[v]), red), find(&s, &opts(&[v]), blue));
        let (r, b) = pos("left"); assert!(r.0 < b.0);
        let (r, b) = pos("right"); assert!(r.0 > b.0);
        let (r, b) = pos("top"); assert!(r.1 > b.1);
        let (r, b) = pos("bottom"); assert!(r.1 < b.1);
        let (r, b) = pos("iso"); assert!(r.1 > b.1 && r.0 > b.0);
        let (r, b) = pos("front"); assert!(r.2 > 1000 && b.2 == 0, "front box must hide the rear one");
        let s = pair([0.0, 4.0, 0.0], [0.0; 3]); // red on top
        for v in ["front", "rear", "left", "right", "iso", "back"] {
            assert!(find(&s, &opts(&[v]), red).1 < find(&s, &opts(&[v]), blue).1, "{v} is upside down");
        }
    }

    #[test]
    fn section_cut_caps_solids_and_keeps_cavities_open() {
        let mut shell = test_box([-2.0; 3], [2.0; 3]);
        let inner = test_box([-1.0; 3], [1.0; 3]);
        shell.tri.extend(inner.tri.iter().map(|t| [t[0] + 8, t[2] + 8, t[1] + 8]));
        shell.pos.extend(inner.pos);
        let s = scene(vec![part([90, 140, 90], shell)]);
        let mut o = opts(&["top"]);
        assert_eq!(find(&s, &o, is_cap).2, 0);
        o.cut = Some((1, 0.0));
        let (x, y, ring) = find(&s, &o, is_cap);
        assert_eq!(find(&s, &o, is_magenta).2, 0);
        let (w, _, p) = sheet(&s, &o).unwrap();
        let mid = &p[(y as usize * w + x as usize) * 3..][..3];
        assert!(mid[1] > mid[0] && ring > 5000, "cavity should show its green floor: {mid:?} {ring}");
        o.cut = Some((1, -1.5));
        assert!(find(&s, &o, is_cap).2 > ring, "below the cavity it is solid");
        o.views = vec!["bottom".into()];
        assert_eq!(find(&s, &o, is_cap).2, 0, "nothing to cap from the kept side");
        o.cut = Some((1, -3.0));
        assert!(render(&s, &o).unwrap_err().contains("hides everything"));
    }

    #[test]
    fn cut_through_a_joint_shows_no_false_faces() {
        // The plane lies exactly on touching faces: the upper box goes, the lower keeps its own top.
        let s = scene(vec![cube([0.0; 3], [1.0; 3], [0, 0, 255]), cube([0.0, 1.0, 0.0], [1.0, 2.0, 1.0], [255, 0, 0])]);
        let o = ViewOpts { cut: Some((1, 1.0)), ..opts(&["top"]) };
        assert_eq!((find(&s, &o, is_cap).2, find(&s, &o, red).2), (0, 0));
        assert!(find(&s, &o, blue).2 > 1000);
    }

    #[test]
    fn open_mesh_shows_magenta() {
        let mut m = test_box([0.0; 3], [1.0; 3]);
        assert_eq!(find(&scene(vec![part([9, 9, 9], m.clone())]), &opts(&["iso", "back", "top"]), is_magenta).2, 0);
        m.tri.drain(6..8); // no lid
        assert!(find(&scene(vec![part([9, 9, 9], m.clone())]), &opts(&["top"]), is_magenta).2 > 1000);
        // And the tile says so.
        let said = |m| sheet(&scene(vec![part([9, 9, 9], m)]), &opts(&["top"])).unwrap().2.chunks_exact(3).any(|c| c == [200, 0, 200]);
        assert!(said(m) && !said(test_box([0.0; 3], [1.0; 3])));
    }

    #[test]
    fn box_faces_differ_for_any_color() {
        for c in [[0, 0, 0], [255, 255, 255], [255, 0, 0], [20, 20, 60]] {
            let m = Model::new(&scene(vec![cube([0.0; 3], [1.0; 3], c)]), None).unwrap();
            let l = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]].map(|n| *m.shade(0, n, 1.0, [0.0, 0.0, 1.0]).iter().max().unwrap() as i32);
            assert!(l[1] - l[2] >= 7 && l[2] - l[0] >= 7, "{c:?}: {l:?}");
        }
    }

    #[test]
    fn metal_reflects_the_sky_and_neon_glows() {
        let parts = ["plastic", "metal", "neon"].map(|mat| Part { mat, ..cube([0.0; 3], [1.0; 3], [212, 160, 40]) });
        let m = Model::new(&scene(parts.into()), None).unwrap();
        let sum = |c: Rgb| c.iter().map(|c| *c as i32).sum::<i32>();
        let yellow = |c: Rgb| c[0].min(c[1]) as i32 - c[2] as i32;
        for f in [VIEWS[0].1, VIEWS[6].1].map(norm) {
            let [plastic, metal, neon] = [0, 1, 2].map(|i| m.shade(i, [0.0, 1.0, 0.0], 1.0, f));
            assert!(yellow(metal) + 25 < yellow(plastic) && sum(metal) + 100 < sum(plastic), "{plastic:?} {metal:?}");
            assert!(sum(neon) > sum(plastic) + 30, "{plastic:?} {neon:?}");
        }
    }

    #[test]
    fn errors_are_useful() {
        let s = scene(vec![cube([0.0; 3], [1.0; 3], [9; 3])]);
        let e = render(&s, &opts(&["iso", "side"])).unwrap_err();
        assert!(e.contains("'side'") && VIEWS.iter().all(|v| e.contains(v.0)), "{e}");
        assert!(render(&s, &opts(&[])).is_err());
        assert!(render(&s, &ViewOpts { tile: 0, ..opts(&["iso"]) }).is_err());
        assert!(render(&scene(vec![]), &opts(&["iso"])).unwrap_err().contains("empty"));
        for bad in [f32::NAN, f32::INFINITY] {
            assert!(render(&scene(vec![cube([0.0; 3], [1.0, bad, 1.0], [9; 3])]), &opts(&["iso"])).unwrap_err().contains("non-finite"));
        }
    }

    #[test]
    fn extreme_sizes_stay_visible() {
        for size in [[0.05; 3], [2000.0; 3], [2000.0, 0.05, 0.05], [0.05, 2000.0, 0.05], [2000.0, 0.05, 2000.0], [0.05, 1.0, 0.0]] {
            for at in [0.0, 5000.0] {
                let s = scene(vec![cube([at; 3], size.map(|c| at + c), [255, 0, 0])]);
                for tile in [64, 256] {
                    for v in VIEWS { sheet(&s, &ViewOpts { tile, ..opts(&[v.0]) }).unwrap(); }
                }
                if at == 0.0 {
                    let n = find(&s, &opts(&["front"]), |c| c[0] > c[1].saturating_add(40) && c[1] == c[2]).2;
                    assert!(n > 100, "{size:?}: {n}");
                }
            }
        }
        assert_eq!([0.0, -0.0, 0.05, 1.25, 1999.95, -12.0, 100.0].map(num), ["0", "0", "0.05", "1.25", "2000", "-12", "100"]);
    }

    /// A box on a table with a small red knob on one side and a blue one inside.
    fn cabinet() -> Scene {
        let mut s = scene(vec![cube([-4.0, 0.0, -4.0], [4.0, 1.0, 4.0], [90; 3]), cube([-2.0, 1.0, -2.0], [2.0, 5.0, 2.0], [150; 3]),
            cube([-0.3, 2.0, 2.0], [0.3, 2.6, 2.3], [255, 0, 0]), cube([-0.3, 3.0, -0.3], [0.3, 3.6, 0.3], [0, 0, 255])]);
        for (p, n) in s.parts.iter_mut().zip(["Table", "Box", "Knob", "Core"]) { p.name = n.into(); }
        s
    }

    #[test]
    fn close_ups_frame_the_part_from_its_own_side() {
        let s = cabinet();
        let close = |n: &str| ViewOpts { views: vec![], close: vec![n.into()], ..opts(&[]) };
        let m = Model::new(&s, None).unwrap();
        let spot = |i: usize| Spot::new(&m, m.runs[i].clone().map(|t| t as u32).collect()).unwrap();
        let l = looks(&m, &[spot(2), spot(3)]);
        assert!(l[0].shot.name == "REAR" && !l[0].shot.hidden && l[1].shot.hidden, "{} {}", l[0].shot.name, l[1].seen);
        // Big and in the middle, with the box still around it.
        let (x, y, n) = find(&s, &close("Knob"), red);
        assert!((x - 128.0).abs() < 30.0 && (y - 138.0).abs() < 30.0 && (2000..30000).contains(&n), "{x} {y} {n}");
        assert!(find(&s, &opts(&["iso", "back"]), red).2 < 300);
        assert!(render(&s, &close("Nob")).unwrap_err().contains("no part Nob"));
    }

    #[test]
    fn automatic_close_ups_only_where_there_is_something_small() {
        let size = |s: &Scene, o: &ViewOpts| { let (w, h, _) = sheet(s, o).unwrap(); (w, h) };
        let mut o = opts(&["iso", "back", "front", "top"]);
        o.auto = true;
        assert_eq!(size(&cabinet(), &o), (512, 512), "plain boxes need none");
        // Two unlike panels full of buttons, on opposite sides.
        let mut s = cabinet();
        for (x, z, c) in [(-3.5, -4.2, [200, 180, 20]), (2.0, 4.0, [20, 180, 200])] {
            let mut m = Mesh::default();
            for i in 0..16 {
                let (px, py) = (x + (i % 4) as f32 * 0.35, (i / 4) as f32 * 0.25);
                let b = test_box([px, py, z], [px + 0.2, py + 0.15, z + 0.2]);
                m.tri.extend(b.tri.iter().map(|t| t.map(|v| v + i as u32 * 8)));
                m.pos.extend(b.pos);
            }
            s.parts.push(Part { name: "Buttons".into(), ..part(c, m) });
        }
        assert_eq!(size(&s, &o), (768, 512));
        let m = Model::new(&s, None).unwrap();
        let d = details(&s, &m);
        assert!(d.iter().any(|d| d.name.starts_with("FRONT")) && d.iter().any(|d| d.name.starts_with("REAR")));
        for _ in 0..3 { assert!(render(&s, &o).unwrap() == render(&s, &o).unwrap(), "must be deterministic"); }
        o.auto = false;
        assert_eq!(size(&s, &o), (512, 512));
        for (n, want) in [(5, (768, 512)), (6, (768, 512)), (7, (1024, 512)), (8, (1024, 512)), (10, (1024, 768))] {
            assert_eq!(size(&s, &opts(&vec!["top"; n])), want);
        }
    }

    #[test]
    fn png_decodes_independently() {
        let s = scene(vec![cube([0.0; 3], [1.0; 3], [200, 30, 30])]);
        let o = opts(&["iso", "front", "top"]);
        let (w, h, want) = sheet(&s, &o).unwrap();
        assert_eq!((w, h), (512, 512));
        let file = render(&s, &o).unwrap();
        assert_eq!(file, render(&s, &o).unwrap(), "must be deterministic");
        assert_eq!(&file[..8], b"\x89PNG\r\n\x1a\n");
        let be = |b: &[u8]| u32::from_be_bytes(b[..4].try_into().unwrap());
        // Bitwise CRC, sharing nothing with the writer.
        let crc = |d: &[u8]| { let mut c = !0u32; for b in d { for i in 0..8 { let x = (c ^ (*b as u32 >> i)) & 1; c = (c >> 1) ^ (x * 0xEDB88320); } } !c };
        let (mut at, mut kinds, mut idat) = (8, vec![], vec![]);
        while at < file.len() {
            let n = be(&file[at..]) as usize;
            let (kind, data) = (&file[at + 4..at + 8], &file[at + 8..at + 8 + n]);
            assert_eq!(crc(&file[at + 4..at + 8 + n]), be(&file[at + 8 + n..]));
            if kind == b"IHDR" { assert_eq!((be(data), be(&data[4..]), &data[8..]), (512, 512, &[8u8, 2, 0, 0, 0][..])); }
            if kind == b"IDAT" { idat.extend_from_slice(data); }
            kinds.push(kind.to_vec());
            at += 12 + n;
        }
        assert_eq!(kinds, [b"IHDR", b"IDAT", b"IEND"]);
        let raw = miniz_oxide::inflate::decompress_to_vec_zlib(&idat).unwrap();
        let mut got: Vec<u8> = vec![];
        for (y, row) in raw.chunks_exact(w * 3 + 1).enumerate() {
            for (x, v) in row[1..].iter().enumerate() {
                let up = if row[0] == 2 { got[(y - 1) * w * 3 + x] } else { 0 };
                got.push(v.wrapping_add(up));
            }
        }
        assert!(got == want);
    }
}

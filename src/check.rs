//! Decides whether a mesh may be exported, repairs it, and finds placement mistakes.
//! Rule above all others: never report OK on broken geometry.
use crate::mesh::{Mesh, Part};
use manifold_rust::linalg::Vec3;
use manifold_rust::manifold::Manifold;
use manifold_rust::types::{Error, MeshGL, WindingRule};
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

pub const MAX_TRIS: usize = 20_000;

#[derive(Clone, Debug, Default)]
pub struct Report {
    pub tris: usize,
    /// Every edge shared by exactly two triangles with opposite direction.
    pub closed: bool,
    /// Through-holes (sum of genus over shells). None when not closed.
    pub holes: Option<usize>,
    /// Separate outer solids, and enclosed internal voids.
    pub solids: usize,
    pub voids: usize,
    pub volume: f64,
    pub min: [f32; 3],
    pub max: [f32; 3],
    /// Thinnest sampled wall in studs.
    pub thinnest: f32,
    /// Blocks export. Each message says what is wrong, where, and what to do.
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
}

// ---------- small f64 vector kit ----------
pub(crate) type D = [f64; 3];
pub(crate) type Tri = [D; 3];
pub(crate) fn d(p: [f32; 3]) -> D { p.map(|c| c as f64) }
pub(crate) fn sub(a: D, b: D) -> D { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub(crate) fn add(a: D, b: D) -> D { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub(crate) fn mul(a: D, s: f64) -> D { [a[0] * s, a[1] * s, a[2] * s] }
pub(crate) fn dot(a: D, b: D) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: D, b: D) -> D {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub(crate) fn len(a: D) -> f64 { dot(a, a).sqrt() }
/// Unit vector; zero stays zero.
fn unit(a: D) -> D { let l = len(a); if l > 1e-300 { mul(a, 1.0 / l) } else { [0.0; 3] } }
fn mid(t: &Tri) -> D { mul(add(add(t[0], t[1]), t[2]), 1.0 / 3.0) }
pub(crate) fn edge(t: &Tri, k: usize) -> D { sub(t[(k + 1) % 3], t[k]) }
fn area(t: &Tri) -> f64 { len(cross(edge(t, 0), edge(t, 1))) * 0.5 }
pub(crate) fn longest(t: &Tri) -> f64 { (0..3).map(|k| len(edge(t, k))).fold(0.0, f64::max) }

fn num(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".into() } else { s.into() }
}
pub(crate) fn at(p: D) -> String { format!("({}, {}, {})", num(p[0]), num(p[1]), num(p[2])) }
pub(crate) fn commas(n: usize) -> String {
    let s = n.to_string();
    let mut o = String::new();
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i) % 3 == 0 { o.push(','); }
        o.push(c);
    }
    o
}
/// "1 open edge" / "3 open edges"
fn n_of(n: usize, one: &str, many: &str) -> String { format!("{} {}", commas(n), if n == 1 { one } else { many }) }

/// A count with one example location: messages are grouped, never repeated.
#[derive(Default)]
struct Tally { n: usize, at: D }
impl Tally {
    fn hit(&mut self, p: D) { if self.n == 0 { self.at = p; } self.n += 1; }
}

// ---------- geometry + bounding volume tree ----------
#[derive(Clone, Copy)]
pub(crate) struct Bx { pub(crate) lo: [f32; 3], pub(crate) hi: [f32; 3] }
impl Bx {
    pub(crate) const NONE: Bx = Bx { lo: [f32::INFINITY; 3], hi: [f32::NEG_INFINITY; 3] };
    pub(crate) fn join(self, o: Bx) -> Bx {
        Bx { lo: std::array::from_fn(|k| self.lo[k].min(o.lo[k])), hi: std::array::from_fn(|k| self.hi[k].max(o.hi[k])) }
    }
    fn grow(self, e: f32) -> Bx { Bx { lo: self.lo.map(|c| c - e), hi: self.hi.map(|c| c + e) } }
    fn meets(&self, o: &Bx) -> bool {
        (self.lo[0] <= o.hi[0]) & (o.lo[0] <= self.hi[0]) & (self.lo[1] <= o.hi[1])
            & (o.lo[1] <= self.hi[1]) & (self.lo[2] <= o.hi[2]) & (o.lo[2] <= self.hi[2])
    }
    pub(crate) fn gap2(&self, o: &Bx) -> f64 {
        (0..3).map(|k| (self.lo[k] as f64 - o.hi[k] as f64).max(o.lo[k] as f64 - self.hi[k] as f64).max(0.0).powi(2)).sum()
    }
}

/// Depth-first node; the left child is the next node, `skip` is the node after this subtree.
pub(crate) struct Node { pub(crate) bx: Bx, pub(crate) skip: u32, pub(crate) start: u32, pub(crate) end: u32, pub(crate) leaf: bool }

/// Triangles in f64 plus a tree over them.
pub(crate) struct Geo {
    pub(crate) tri: Vec<[u32; 3]>,
    pub(crate) t: Vec<Tri>,
    pub(crate) n: Vec<D>,
    pub(crate) order: Vec<u32>,
    /// Boxes in `order` order.
    pub(crate) bx: Vec<Bx>,
    pub(crate) nodes: Vec<Node>,
}

impl Geo {
    pub(crate) fn new(m: &Mesh) -> Geo { Geo::of(&m.pos, m.tri.clone()) }
    fn of(pos: &[[f32; 3]], tri: Vec<[u32; 3]>) -> Geo {
        let corners = |i: usize| tri[i].map(|v| pos[v as usize]);
        let t: Vec<Tri> = (0..tri.len()).map(|i| corners(i).map(d)).collect();
        let n = t.iter().map(|c| unit(cross(edge(c, 0), sub(c[2], c[0])))).collect();
        type Item = (Bx, [f32; 3], u32);
        let mut items: Vec<Item> = (0..tri.len()).map(|i| {
            let b = corners(i).iter().fold(Bx::NONE, |b, p| b.join(Bx { lo: *p, hi: *p }));
            (b, std::array::from_fn(|k| b.lo[k] * 0.5 + b.hi[k] * 0.5), i as u32)
        }).collect();
        let mut nodes = Vec::with_capacity(items.len() / 2 + 1);
        fn build(items: &mut [Item], base: u32, nodes: &mut Vec<Node>) -> Bx {
            let me = nodes.len();
            nodes.push(Node { bx: Bx::NONE, skip: 0, start: base, end: base + items.len() as u32, leaf: items.len() <= 4 });
            let bx = if items.len() <= 4 {
                items.iter().fold(Bx::NONE, |b, i| b.join(i.0))
            } else {
                let c = items.iter().fold(Bx::NONE, |b, i| b.join(Bx { lo: i.1, hi: i.1 }));
                let e: [f32; 3] = std::array::from_fn(|k| c.hi[k] - c.lo[k]);
                let ax = if e[0] >= e[1] && e[0] >= e[2] { 0 } else if e[1] >= e[2] { 1 } else { 2 };
                let h = items.len() / 2;
                items.select_nth_unstable_by(h, |a, b| a.1[ax].total_cmp(&b.1[ax]).then(a.2.cmp(&b.2)));
                let (l, r) = items.split_at_mut(h);
                let a = build(l, base, nodes);
                a.join(build(r, base + h as u32, nodes))
            };
            nodes[me].bx = bx;
            nodes[me].skip = nodes.len() as u32;
            bx
        }
        if !items.is_empty() { build(&mut items, 0, &mut nodes); }
        Geo { tri, t, n, nodes, order: items.iter().map(|i| i.2).collect(), bx: items.iter().map(|i| i.0).collect() }
    }

    pub(crate) fn bounds(&self) -> Bx { self.nodes.first().map_or(Bx::NONE, |n| n.bx) }

    /// Visit triangles whose box meets `q`, only at positions >= `from` in tree order.
    fn query(&self, q: &Bx, from: usize, mut f: impl FnMut(usize)) {
        let mut i = 0;
        while i < self.nodes.len() {
            let n = &self.nodes[i];
            if n.end as usize <= from || !n.bx.meets(q) { i = n.skip as usize; continue; }
            if n.leaf {
                for j in (n.start as usize).max(from)..n.end as usize {
                    if self.bx[j].meets(q) { f(self.order[j] as usize); }
                }
            }
            i += 1;
        }
    }

    /// Visit hits with 0 <= t <= limit as (triangle, t, smallest barycentric weight).
    /// The callback returns the new limit.
    pub(crate) fn ray(&self, o: D, dir: D, mut limit: f64, mut f: impl FnMut(usize, f64, f64) -> f64) {
        let inv = dir.map(|c| 1.0 / if c.abs() < 1e-30 { 1e-30 } else { c });
        let mut i = 0;
        while i < self.nodes.len() {
            let n = &self.nodes[i];
            let (mut a, mut b) = (0.0f64, limit);
            for k in 0..3 {
                let (x, y) = ((n.bx.lo[k] as f64 - o[k]) * inv[k], (n.bx.hi[k] as f64 - o[k]) * inv[k]);
                a = a.max(x.min(y));
                b = b.min(x.max(y));
            }
            if a > b + 1e-9 * (1.0 + b.abs()) { i = n.skip as usize; continue; }
            if n.leaf {
                for &j in &self.order[n.start as usize..n.end as usize] {
                    let c = &self.t[j as usize];
                    let (e1, e2, s) = (sub(c[1], c[0]), sub(c[2], c[0]), sub(o, c[0]));
                    let p = cross(dir, e2);
                    let det = dot(e1, p);
                    if det == 0.0 { continue; }
                    let q = cross(s, e1);
                    let (u, v, t) = (dot(s, p) / det, dot(dir, q) / det, dot(e2, q) / det);
                    let w = u.min(v).min(1.0 - u - v);
                    if w >= -1e-9 && t >= 0.0 && t <= limit { limit = f(j as usize, t, w); }
                }
            }
            i += 1;
        }
    }

    /// Surfaces crossed on the way from `o` to infinity, leaving on the side of `n`:
    /// (triangle, +1 leaving a solid / -1 entering). None when every try grazes an edge
    /// or starts within `eps` of another surface.
    fn shoot(&self, o: D, n: D, eps: f64, skip: impl Fn(usize) -> bool) -> Option<Vec<(usize, i32)>> {
        const DIRS: [D; 7] = [[0.5773, 0.6213, 0.5301], [-0.6917, 0.3127, 0.6509], [0.2231, -0.7411, 0.6331],
            [0.8713, 0.1931, -0.4511], [-0.1373, 0.9612, -0.2391], [0.3319, 0.1129, 0.9365], [-0.9117, -0.2713, -0.3083]];
        for dir in DIRS {
            let c = dot(dir, n);
            if c.abs() < 0.1 && n != [0.0; 3] { continue; }
            let dir = if c < 0.0 { mul(dir, -1.0) } else { dir };
            let (mut out, mut ok) = (vec![], true);
            // From a little behind, so a surface at `o` itself is never lost to rounding.
            self.ray(sub(o, mul(dir, eps)), dir, f64::MAX, |t, dist, w| {
                if !skip(t) {
                    if w < 1e-7 || dist < 2.0 * eps { ok = false; return -1.0; }
                    out.push((t, if dot(self.n[t], dir) > 0.0 { 1 } else { -1 }));
                }
                f64::MAX
            });
            if ok { return Some(out); }
        }
        None
    }
    /// How many solids surround `o`.
    pub(crate) fn winding(&self, o: D, n: D, eps: f64, skip: impl Fn(usize) -> bool) -> Option<i32> {
        Some(self.shoot(o, n, eps, skip)?.iter().map(|h| h.1).sum())
    }

    /// Smallest distance to `o` and the two nearest points, if below `best`. Stops early at `stop`.
    pub(crate) fn gap(&self, o: &Geo, best: f64, stop: f64) -> Option<(f64, D, D)> {
        fn go(a: &Geo, b: &Geo, i: usize, j: usize, best: &mut (f64, D, D), stop: f64) {
            let (x, y) = (&a.nodes[i], &b.nodes[j]);
            if best.0 <= stop || x.bx.gap2(&y.bx) >= best.0 { return; }
            if x.leaf && y.leaf {
                for p in x.start as usize..x.end as usize {
                    for q in y.start as usize..y.end as usize {
                        if a.bx[p].gap2(&b.bx[q]) < best.0 {
                            let r = tri_dist(&a.t[a.order[p] as usize], &b.t[b.order[q] as usize]);
                            if r.0 < best.0 { *best = r; }
                        }
                    }
                }
                return;
            }
            let split_a = !x.leaf && (y.leaf || x.end - x.start >= y.end - y.start);
            let kids = if split_a { [(i + 1, j), (a.nodes[i + 1].skip as usize, j)] } else { [(i, j + 1), (i, b.nodes[j + 1].skip as usize)] };
            let g = kids.map(|(p, q)| a.nodes[p].bx.gap2(&b.nodes[q].bx));
            for k in if g[0] <= g[1] { [0, 1] } else { [1, 0] } { go(a, b, kids[k].0, kids[k].1, best, stop); }
        }
        if self.nodes.is_empty() || o.nodes.is_empty() { return None; }
        let limit = best * best;
        let mut r = (limit, [0.0; 3], [0.0; 3]);
        go(self, o, 0, 0, &mut r, stop * stop);
        (r.0 < limit).then(|| (r.0.sqrt(), r.1, r.2))
    }
}

// ---------- triangle pair tests ----------
/// Signed separation along a unit axis: positive = apart, negative = depth of overlap.
fn apart(a: &Tri, b: &Tri, ax: D) -> f64 {
    let span = |t: &Tri| {
        let v = [dot(t[0], ax), dot(t[1], ax), dot(t[2], ax)];
        (v[0].min(v[1]).min(v[2]), v[0].max(v[1]).max(v[2]))
    };
    let (p, q) = (span(a), span(b));
    (q.0 - p.1).max(p.0 - q.1)
}
fn local(a: &Tri, b: &Tri) -> (Tri, Tri) { (a.map(|p| sub(p, a[0])), b.map(|p| sub(p, a[0]))) }

/// Largest separation over all axes; stops as soon as it exceeds `enough`.
/// Below zero it is how far one triangle must move to stop crossing the other.
fn separation(a: &Tri, b: &Tri, na: D, nb: D, enough: f64) -> f64 {
    let (a, b) = &local(a, b);
    let mut best = f64::NEG_INFINITY;
    let mut test = |ax: D, scale: f64| {
        let l = len(ax);
        if l > 1e-7 * scale && l > 0.0 { best = best.max(apart(a, b, mul(ax, 1.0 / l))); }
        best > enough
    };
    if test(na, 1.0) || test(nb, 1.0) { return best; }
    for i in 0..3 {
        for j in 0..3 {
            let (e, f) = (edge(a, i), edge(b, j));
            if test(cross(e, f), len(e) * len(f)) { return best; }
        }
    }
    for k in 0..3 {
        if test(cross(na, edge(a, k)), 0.0) || test(cross(nb, edge(b, k)), 0.0) { return best; }
    }
    best
}

/// Width of the overlap of two coplanar triangles (negative = apart).
fn flat_overlap(a: &Tri, b: &Tri, n: D) -> f64 {
    let (a, b) = &local(a, b);
    let mut w = f64::INFINITY;
    for t in [a, b] {
        for k in 0..3 {
            let ax = unit(cross(n, edge(t, k)));
            if ax != [0.0; 3] { w = w.min(-apart(a, b, ax)); }
        }
    }
    w
}

/// Overlap of two (nearly) coplanar triangles that both face along `n`: its area and middle.
fn flat_area(a: &Tri, b: &Tri, n: D) -> (f64, D) {
    let mut poly: Vec<D> = b.to_vec();
    for k in 0..3 {
        let inward = cross(n, edge(a, k));
        let side = |p: D| dot(sub(p, a[k]), inward);
        let mut out = Vec::with_capacity(poly.len() + 1);
        for i in 0..poly.len() {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            let (s, t) = (side(p), side(q));
            if s >= 0.0 { out.push(p); }
            if (s > 0.0 && t < 0.0) || (s < 0.0 && t > 0.0) { out.push(add(p, mul(sub(q, p), s / (s - t)))); }
        }
        poly = out;
        if poly.len() < 3 { return (0.0, a[0]); }
    }
    ((1..poly.len() - 1).map(|i| dot(cross(sub(poly[i], poly[0]), sub(poly[i + 1], poly[0])), n)).sum::<f64>().abs() * 0.5,
        mul(poly.iter().fold([0.0; 3], |s, p| add(s, *p)), 1.0 / poly.len() as f64))
}

/// Nearest point on a triangle (Ericson, Real-Time Collision Detection).
pub(crate) fn nearest(p: D, t: &Tri) -> D {
    let [a, b, c] = *t;
    let (ab, ac, ap) = (sub(b, a), sub(c, a), sub(p, a));
    let (d1, d2) = (dot(ab, ap), dot(ac, ap));
    if d1 <= 0.0 && d2 <= 0.0 { return a; }
    let bp = sub(p, b);
    let (d3, d4) = (dot(ab, bp), dot(ac, bp));
    if d3 >= 0.0 && d4 <= d3 { return b; }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 && d1 > d3 { return add(a, mul(ab, d1 / (d1 - d3))); }
    let cp = sub(p, c);
    let (d5, d6) = (dot(ab, cp), dot(ac, cp));
    if d6 >= 0.0 && d5 <= d6 { return c; }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 && d2 > d6 { return add(a, mul(ac, d2 / (d2 - d6))); }
    let va = d3 * d6 - d5 * d4;
    let (x, y) = (d4 - d3, d5 - d6);
    if va <= 0.0 && x >= 0.0 && y >= 0.0 && x + y > 0.0 { return add(b, mul(sub(c, b), x / (x + y))); }
    let s = va + vb + vc;
    if s <= 0.0 { return a; }
    add(a, add(mul(ab, vb / s), mul(ac, vc / s)))
}

fn seg_seg(p: D, d1: D, q: D, d2: D) -> (D, D) {
    let r = sub(p, q);
    let (a, e, f) = (dot(d1, d1), dot(d2, d2), dot(d2, r));
    if a == 0.0 || e == 0.0 { return (p, q); } // the corner tests cover it
    let (c, b) = (dot(d1, r), dot(d1, d2));
    let den = a * e - b * b;
    let mut s = if den > 1e-12 * a * e { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = (b * s + f) / e;
    if !(0.0..=1.0).contains(&t) {
        t = t.clamp(0.0, 1.0);
        s = ((b * t - c) / a).clamp(0.0, 1.0);
    }
    (add(p, mul(d1, s)), add(q, mul(d2, t)))
}

/// Squared distance between triangles and the nearest points.
fn tri_dist(a: &Tri, b: &Tri) -> (f64, D, D) {
    let mut best = (f64::INFINITY, a[0], b[0]);
    let mut take = |p: D, q: D| { let v = sub(p, q); let l = dot(v, v); if l < best.0 { best = (l, p, q); } };
    for k in 0..3 {
        take(a[k], nearest(a[k], b));
        take(nearest(b[k], a), b[k]);
        for j in 0..3 { let (p, q) = seg_seg(a[k], edge(a, k), b[j], edge(b, j)); take(p, q); }
    }
    if best.0 > 0.0 {
        let n = |t: &Tri| unit(cross(edge(t, 0), edge(t, 1)));
        if separation(a, b, n(a), n(b), 0.0) < 0.0 { best.0 = 0.0; best.2 = best.1; }
    }
    best
}

// ---------- topology ----------
const NONE: u32 = u32::MAX;

/// Groups of triangle sides lying on the same edge: calls f(lower vertex, higher vertex, sides).
/// A side is 3 * triangle + corner, and runs from that corner to the next.
fn each_edge(tri: &[[u32; 3]], nv: usize, mut f: impl FnMut(u32, u32, &[(u32, u32)])) {
    let ends = |h: usize| { let t = tri[h / 3]; (t[h % 3], t[(h + 1) % 3]) };
    let mut start = vec![0u32; nv + 1];
    for h in 0..tri.len() * 3 { let (a, b) = ends(h); start[a.min(b) as usize + 1] += 1; }
    for i in 1..=nv { start[i] += start[i - 1]; }
    let mut fill = start.clone();
    let mut side = vec![(0u32, 0u32); tri.len() * 3];
    for h in 0..tri.len() * 3 {
        let (a, b) = ends(h);
        let s = &mut fill[a.min(b) as usize];
        side[*s as usize] = (a.max(b), h as u32);
        *s += 1;
    }
    for v in 0..nv {
        let g = &mut side[start[v] as usize..start[v + 1] as usize];
        g.sort_unstable();
        for run in g.chunk_by(|x, y| x.0 == y.0) { f(v as u32, run[0].0, run); }
    }
}

struct Topo {
    /// Partner side across an edge with exactly two triangles, else NONE.
    twin: Vec<u32>,
    /// Connected shell of each triangle.
    shell: Vec<u32>,
    shells: usize,
    open: Tally,
    over: Tally,
    touch: Tally,
    wind: Tally,
}

fn topo(m: &Mesh) -> Topo {
    let mut o = Topo { twin: vec![NONE; m.tri.len() * 3], shell: vec![NONE; m.tri.len()], shells: 0,
        open: Tally::default(), over: Tally::default(), touch: Tally::default(), wind: Tally::default() };
    each_edge(&m.tri, m.pos.len(), |a, b, s| {
        let p = || mul(add(d(m.pos[a as usize]), d(m.pos[b as usize])), 0.5);
        let up = s.iter().filter(|(_, h)| m.tri[*h as usize / 3][*h as usize % 3] == a).count();
        match s.len() {
            1 => o.open.hit(p()),
            2 => {
                o.twin[s[0].1 as usize] = s[1].1;
                o.twin[s[1].1 as usize] = s[0].1;
                if up != 1 { o.wind.hit(p()); }
            }
            n if up * 2 == n => o.touch.hit(p()),
            _ => o.over.hit(p()),
        }
    });
    let mut stack = vec![];
    for t in 0..m.tri.len() {
        if o.shell[t] != NONE { continue; }
        o.shell[t] = o.shells as u32;
        stack.push(t);
        while let Some(t) = stack.pop() {
            for h in 3 * t..3 * t + 3 {
                let w = o.twin[h];
                if w != NONE && o.shell[w as usize / 3] == NONE {
                    o.shell[w as usize / 3] = o.shells as u32;
                    stack.push(w as usize / 3);
                }
            }
        }
        o.shells += 1;
    }
    o
}

struct Shell { vol: f64, big: usize, big_area: f64, bx: Bx, faces: i64, verts: i64 }

fn shells(m: &Mesh, g: &Geo, o: &Topo) -> Vec<Shell> {
    let b = g.bounds();
    let c: D = std::array::from_fn(|k| (b.lo[k] as f64 + b.hi[k] as f64) * 0.5);
    let mut s: Vec<Shell> = (0..o.shells).map(|_| Shell { vol: 0.0, big: 0, big_area: -1.0, bx: Bx::NONE, faces: 0, verts: 0 }).collect();
    for (t, tr) in g.t.iter().enumerate() {
        let s = &mut s[o.shell[t] as usize];
        s.vol += dot(sub(tr[0], c), cross(sub(tr[1], c), sub(tr[2], c))) / 6.0;
        let a = area(tr);
        if a > s.big_area { s.big_area = a; s.big = t; }
        for p in m.corners(t) { s.bx = s.bx.join(Bx { lo: p, hi: p }); }
        s.faces += 1;
    }
    s
}

/// How many solids surround shell `i`. The middle of its largest face can lie exactly on an edge of a
/// body that only touches it, where every ray grazes. Then all its other faces are asked instead, away
/// from any contact; None when they disagree or none can tell.
fn around(g: &Geo, o: &Topo, i: usize, big: usize, eps: f64) -> Option<i32> {
    let own = |t: usize| o.shell[t] as usize == i;
    let ask = |t: usize| g.winding(mid(&g.t[t]), g.n[t], 4.0 * eps, own);
    ask(big).or_else(|| {
        let mut all = (0..g.t.len()).filter(|t| own(*t) && 2.0 * area(&g.t[*t]) >= 50.0 * eps * longest(&g.t[*t])).filter_map(ask);
        let w = all.next()?;
        all.all(|x| x == w).then_some(w)
    })
}

/// One vertex per fan of triangles, so solids that merely share a point count it separately.
fn count_fans(o: &Topo, s: &mut [Shell]) {
    let mut seen = vec![false; o.twin.len()];
    for h0 in 0..seen.len() {
        if seen[h0] { continue; }
        s[o.shell[h0 / 3] as usize].verts += 1;
        let mut h = h0;
        while !seen[h] {
            seen[h] = true;
            h = o.twin[h / 3 * 3 + (h + 2) % 3] as usize; // side into this corner -> its partner leaves it
        }
    }
}

/// Coordinates closer than this are the same place once stored as f32.
fn tolerance(b: &Bx) -> f64 {
    (0..3).map(|k| b.lo[k].abs().max(b.hi[k].abs())).fold(0.0, f32::max) as f64 * 4e-7
}

/// Crossing surfaces, coincident opposite faces (zero thickness), and separate bodies that only touch.
fn crossings(g: &Geo, o: &Topo, sound: bool, eps: f64) -> (Tally, Tally, Tally) {
    let (mut cut, mut flat, mut kiss) = (Tally::default(), Tally::default(), Tally::default());
    let mut contact: Vec<u32> = vec![];
    for i in 0..g.order.len() {
        let a = g.order[i] as usize;
        g.query(&g.bx[i].grow(eps as f32), i + 1, |b| {
            let (ta, tb, na, nb) = (&g.t[a], &g.t[b], g.n[a], g.n[b]);
            let (ia, ib) = (g.tri[a], g.tri[b]);
            let shared = ia.iter().filter(|v| ib.contains(v)).count();
            if shared == 3 { if dot(na, nb) < 0.0 { flat.hit(mid(ta)); } return; }
            // Neighbours across an edge can only collide by folding flat onto each other.
            if shared == 2 && dot(na, nb) > -0.999 { return; }
            let here = || lap(ta, tb);
            // All of one triangle strictly on one side of the other's plane: no contact.
            let side = |t: &Tri, it: &[u32; 3], other: &[u32; 3], p: D, n: D| {
                let (mut lo, mut hi, mut far) = (f64::INFINITY, f64::NEG_INFINITY, 0.0f64);
                for k in 0..3 {
                    let v = dot(sub(t[k], p), n);
                    far = far.max(v.abs());
                    if shared == 0 || !other.contains(&it[k]) { lo = lo.min(v); hi = hi.max(v); }
                }
                (lo > eps || hi < -eps, far <= eps && n != [0.0; 3])
            };
            let (sb, fb) = side(tb, &ib, &ia, ta[0], na);
            if sb && shared < 2 { return; }
            let (sa, fa) = side(ta, &ia, &ib, tb[0], nb);
            if sa && shared < 2 { return; }
            if fa || fb {
                if flat_overlap(ta, tb, if fb { na } else { nb }) > 8.0 * eps {
                    if dot(na, nb) < 0.0 { flat.hit(here()) } else { cut.hit(here()) }
                }
                return;
            }
            if shared == 2 { return; }
            let s = separation(ta, tb, na, nb, if shared == 0 { eps } else { -eps });
            if s < -eps { cut.hit(here()); return; }
            // Touching without crossing. Surfaces can still pass through each other exactly
            // along existing edges, so remember these triangles for the inside/outside test.
            let near = |p: &D, t: &Tri| len(sub(*p, nearest(*p, t))) <= eps;
            let touch = if shared == 0 { s <= eps } else {
                (0..3).any(|k| (!ib.contains(&ia[k]) && near(&ta[k], tb)) || (!ia.contains(&ib[k]) && near(&tb[k], ta)))
            };
            if touch {
                if shared == 0 && o.shell[a] != o.shell[b] { kiss.hit(here()); }
                for t in [a, b] {
                    contact.push(t as u32);
                    contact.extend(o.twin[3 * t..3 * t + 3].iter().filter(|w| **w != NONE).map(|w| w / 3));
                }
            }
        });
    }
    if sound && cut.n + flat.n == 0 {
        contact.sort_unstable();
        contact.dedup();
        for t in contact.into_iter().map(|t| t as usize) {
            let c = &g.t[t];
            if 2.0 * area(c) < 50.0 * eps * longest(c) { continue; } // a needle has no reliable side
            if g.winding(mid(c), g.n[t], 4.0 * eps, |x| x == t).is_some_and(|w| w != 0) { cut.hit(mid(c)); }
        }
    }
    (cut, flat, kiss)
}

/// Middle of the overlap of two triangles' boxes.
fn lap(a: &Tri, b: &Tri) -> D {
    std::array::from_fn(|k| {
        let s = |t: &Tri| (t[0][k].min(t[1][k]).min(t[2][k]), t[0][k].max(t[1][k]).max(t[2][k]));
        let (x, y) = (s(a), s(b));
        (x.0.max(y.0) + x.1.min(y.1)) * 0.5
    })
}

/// Shortest inward ray from up to 256 spread-out triangles to a facing wall, with its location.
fn thinnest(g: &Geo, eps: f64) -> (f64, D) {
    let n = g.t.len();
    // Half evenly through space (tree order), half the largest faces: big thin plates have few triangles.
    let mut pick: Vec<usize> = if n <= 256 { (0..n).collect() } else { (0..128).map(|i| g.order[i * n / 128] as usize).collect() };
    if n > 256 {
        let mut big: Vec<(f64, usize)> = (0..n).map(|t| (area(&g.t[t]), t)).collect();
        big.select_nth_unstable_by(127, |a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        pick.extend(big[..128].iter().map(|b| b.1));
        pick.sort_unstable();
        pick.dedup();
    }
    let first = |o: D, dir: D, skip: usize| {
        let mut hit = None;
        g.ray(o, dir, f64::MAX, |t, dist, _| {
            if t != skip && dist > eps { hit = Some((dist, t)); }
            hit.map_or(f64::MAX, |h| h.0)
        });
        hit
    };
    let mut best = (f64::INFINITY, [0.0; 3]);
    for t in pick {
        let (o, nt) = (mid(&g.t[t]), g.n[t]);
        if area(&g.t[t]) < 1e-9 { continue; }
        let Some((w, h)) = first(o, mul(nt, -1.0), t) else { continue };
        let nh = g.n[h];
        let c = dot(nt, nh);
        // Faces that share a corner meet at a tip or an edge there; that is a point, not a wall.
        if w >= best.0 || c > -0.9 || g.tri[t].iter().any(|v| g.tri[h].contains(v)) { continue; }
        if c > -0.995 {
            // Converging faces: step to where they spread apart. A wall stays thin, a wedge opens up.
            let away = unit(sub(mul(nt, c), nh));
            let m = add(sub(o, mul(nt, w * 0.5)), mul(away, 0.1f64.max(2.0 * w)));
            if let (Some(a), Some(b)) = (first(m, nt, usize::MAX), first(m, mul(nt, -1.0), usize::MAX)) {
                if dot(g.n[a.1], nt) > 0.0 && a.0 + b.0 > 1.3 * w { continue; }
            }
        }
        best = (w, o);
    }
    best
}

pub fn check(m: &Mesh) -> Report {
    let mut r = Report { tris: m.tri.len(), ..Default::default() };
    if m.tri.is_empty() || m.pos.is_empty() {
        r.errors.push("empty mesh: no triangles; the shape or boolean that made it left nothing".into());
        return r;
    }
    let broken = |p: &[f32; 3]| !p.iter().all(|c| c.is_finite());
    let bad = m.pos.iter().filter(|p| broken(p)).count();
    if let Some(i) = m.pos.iter().position(broken) {
        r.errors.push(format!("{} with NaN or infinite coordinates, first is vertex {i} {:?}: check the numbers that made it", n_of(bad, "vertex", "vertices"), m.pos[i]));
    }
    let lost = |t: &&[u32; 3]| t.iter().any(|i| *i as usize >= m.pos.len());
    let missing = m.tri.iter().filter(lost).count();
    if let Some(t) = m.tri.iter().find(lost) {
        r.errors.push(format!("{} pointing at missing vertices, e.g. {t:?} with only {} vertices: rebuild the mesh", n_of(missing, "triangle", "triangles"), m.pos.len()));
    }
    if m.tri.len() > MAX_TRIS {
        r.errors.push(format!("{} triangles, Roblox takes {} per mesh: use fewer segments, or fix to reduce or split it", commas(m.tri.len()), commas(MAX_TRIS)));
    }
    if bad + missing > 0 { return r; }

    let w = m.weld();
    let collapsed = m.tri.len() - w.tri.len();
    if w.tri.is_empty() {
        r.errors.push("every triangle is collapsed to a line or point: nothing left to export".into());
        return r;
    }
    let g = Geo::new(&w);
    let bx = g.bounds();
    (r.min, r.max) = (bx.lo, bx.hi);
    let size: D = std::array::from_fn(|k| bx.hi[k] as f64 - bx.lo[k] as f64);
    let eps = tolerance(&bx);
    let o = topo(&w);
    r.closed = o.open.n + o.over.n + o.touch.n + o.wind.n == 0;

    if o.open.n > 0 {
        r.errors.push(format!("not watertight: {}, e.g. at {}: a face is missing there; run fix or rebuild that shape", n_of(o.open.n, "open edge", "open edges"), at(o.open.at)));
    }
    if o.touch.n > 0 {
        r.errors.push(format!("solids touch along {} without being joined, e.g. at {} (4 triangles meet on one edge): overlap them by 0.02 studs or move them apart", n_of(o.touch.n, "edge", "edges"), at(o.touch.at)));
    }
    if o.over.n > 0 {
        r.errors.push(format!("{} shared by more than 2 triangles, e.g. at {}: remove the extra faces or run fix", n_of(o.over.n, "edge", "edges"), at(o.over.at)));
    }
    if o.wind.n > 0 {
        r.errors.push(format!("inconsistent winding across {}, e.g. at {}: some triangles face the wrong way; run fix", n_of(o.wind.n, "edge", "edges"), at(o.wind.at)));
    }
    if !r.closed {
        let mut keys: Vec<([u32; 3], usize)> = w.tri.iter().enumerate().map(|(i, t)| { let mut k = *t; k.sort_unstable(); (k, i) }).collect();
        keys.sort_unstable();
        let mut dup = Tally::default();
        for p in keys.windows(2) { if p[0].0 == p[1].0 { dup.hit(mid(&g.t[p[1].1])); } }
        if dup.n > 0 { r.errors.push(format!("{}, e.g. at {}: remove the copies or run fix", n_of(dup.n, "duplicate triangle", "duplicate triangles"), at(dup.at))); }
    }

    let (cut, flat, kiss) = crossings(&g, &o, r.closed, eps);
    let mut sh = shells(&w, &g, &o);
    r.volume = sh.iter().map(|s| s.vol).sum();
    let skin: f64 = g.t.iter().map(area).sum();
    let bulk: f64 = sh.iter().map(|s| s.vol.abs()).sum();
    let flattened = r.closed && 2.0 * bulk < 1e-4 * skin;
    if flat.n > 0 || flattened {
        let (what, p) = if flat.n > 0 { (format!("{} of coincident faces looking opposite ways", n_of(flat.n, "pair", "pairs")), flat.at) }
            else { ("the whole body is flat".into(), mid(&g.t[0])) };
        r.errors.push(format!("zero thickness: {what}, e.g. at {}: give it real thickness (0.05 studs or more), or union bodies that only touch face to face", at(p)));
    }
    if cut.n > 0 {
        r.errors.push(format!("surface passes through itself in {}, e.g. at {}: union the overlapping shapes, or run fix", n_of(cut.n, "place", "places"), at(cut.at)));
    }
    if let Some((p, times)) = stray(&w) {
        r.errors.push(format!("vertex at {} is {times:.0}x farther out than the whole rest of the mesh is wide: it looks displaced; move it back or rebuild", at(p)));
    }

    // What each shell is: a solid (nothing around it) or a void (inside exactly one solid).
    let (mut inverted, mut buried, mut crumbs, mut unsure, mut void) = (Tally::default(), Tally::default(), Tally::default(), Tally::default(), Tally::default());
    for (i, s) in sh.iter().enumerate() {
        let p = mid(&g.t[s.big]);
        let out = if sh.len() == 1 || !r.closed { Some(0) } else { around(&g, &o, i, s.big, eps) };
        if s.vol < 0.0 && out == Some(1) { void.hit(p); continue; }
        r.solids += 1;
        match out {
            None => unsure.hit(p),
            Some(_) if s.vol < 0.0 => if r.closed { inverted.hit(p) },
            Some(0) => {}
            Some(_) => buried.hit(p),
        }
        let far = len(std::array::from_fn(|k| s.bx.hi[k] as f64 - s.bx.lo[k] as f64));
        if r.closed && sh.len() > 1 && (s.vol.abs() < 1e-5 * bulk || far < 0.05) { crumbs.hit(p); }
    }
    r.voids = void.n;
    if inverted.n > 0 {
        r.errors.push(format!("inside-out: {} negative volume (total {}), e.g. at {}: flip the triangles or run fix",
            if inverted.n == 1 { "1 body has".into() } else { format!("{} bodies have", inverted.n) }, num(r.volume), at(inverted.at)));
    } else if r.closed && r.volume <= 0.0 && !flattened {
        r.errors.push("no real volume (zero or negative): rebuild the shape".into());
    }
    if buried.n > 0 && cut.n == 0 {
        r.errors.push(format!("{} inside another solid of the same mesh, e.g. at {}: union them (or subtract, if it should be hollow)", n_of(buried.n, "solid lies", "solids lie"), at(buried.at)));
    }
    if unsure.n > 0 && cut.n + flat.n == 0 {
        r.errors.push(format!("cannot tell inside from outside for {}, e.g. at {}: rebuild with a union", n_of(unsure.n, "body", "bodies"), at(unsure.at)));
    }
    if r.closed {
        count_fans(&o, &mut sh);
        // V - E + F = 2 - 2 * genus, and a closed shell has E = 1.5 F.
        r.holes = Some(sh.iter().map(|s| ((2 - (s.verts - s.faces / 2)) / 2).max(0) as usize).sum());
    }

    let (wall, wall_at) = thinnest(&g, eps);
    r.thinnest = size.iter().fold(wall, |a, b| a.min(*b)) as f32;
    let warn = &mut r.warnings;
    if wall < 0.05 - 5e-4 {
        warn.push(format!("thinnest wall is {} studs, at {}: it may vanish or flicker; make it 0.05 or more", if wall < 0.001 { format!("{wall:.6}") } else { num(wall) }, at(wall_at)));
    }
    let mut sliver = Tally::default();
    for t in &g.t { if 2.0 * area(t) < 1e-4 * longest(t) { sliver.hit(mid(t)); } }
    if sliver.n + collapsed > 0 {
        let place = if sliver.n > 0 { format!(", e.g. at {}", at(sliver.at)) } else { String::new() };
        warn.push(format!("{} (under 0.0001 studs wide){place}: harmless unless shading looks wrong there", n_of(sliver.n + collapsed, "sliver triangle", "sliver triangles")));
    }
    if void.n > 0 {
        warn.push(format!("{} nobody can see, e.g. at {}: fill it to save triangles, or cut an opening", n_of(void.n, "sealed internal void", "sealed internal voids"), at(void.at)));
    }
    if kiss.n > 0 && r.closed && cut.n == 0 {
        warn.push(format!("separate bodies touch along a line or point without being joined, e.g. at {}: overlap them by 0.02 studs so they fuse", at(kiss.at)));
    }
    if crumbs.n > 0 {
        warn.push(format!("{} left over, e.g. at {}: probably boolean debris; make the cutter overlap further", n_of(crumbs.n, "tiny loose crumb", "tiny loose crumbs"), at(crumbs.at)));
    }
    for k in 0..3 {
        let ax = ["X", "Y", "Z"][k];
        if size[k] > 2048.0 { warn.push(format!("{} studs along {ax}: Roblox parts stop at 2048; scale down or split", num(size[k]))); }
        // f32 rounding must not turn exactly 0.05 into a warning.
        if size[k] < 0.05 - 1e-6 - eps { warn.push(format!("only {:.4} studs along {ax}: Roblox parts start at 0.05; check the units", size[k])); }
    }
    r
}

/// A single vertex far outside everything else (a pointed cone, whose rest is flat, is fine).
fn stray(m: &Mesh) -> Option<(D, f64)> {
    let mut used = vec![false; m.pos.len()];
    for i in m.tri.iter().flatten() { used[*i as usize] = true; }
    let pts: Vec<D> = m.pos.iter().zip(&used).filter(|p| *p.1).map(|p| d(*p.0)).collect();
    if pts.len() < 5 { return None; }
    let c = mul(pts.iter().fold([0.0; 3], |a, p| add(a, *p)), 1.0 / pts.len() as f64);
    let away = |i: usize| { let v = sub(pts[i], c); dot(v, v) };
    let far = (0..pts.len()).max_by(|a, b| away(*a).total_cmp(&away(*b)))?;
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for (i, p) in pts.iter().enumerate() {
        if i != far { for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); } }
    }
    let (size, p) = (sub(hi, lo), pts[far]);
    let wide = len(size);
    let gap = len(std::array::from_fn(|k| (lo[k] - p[k]).max(p[k] - hi[k]).max(0.0)));
    (gap > 20.0 * wide && size.iter().all(|s| *s > 1e-3 * wide)).then_some((p, gap / wide))
}

// ---------- repair ----------
fn to_manifold(m: &Mesh, robust: bool) -> Manifold {
    let gl = MeshGL {
        num_prop: 3,
        vert_properties: m.pos.iter().flatten().copied().collect(),
        tri_verts: m.tri.iter().flatten().copied().collect(),
        ..Default::default()
    };
    if robust { Manifold::from_mesh_gl_robust(&gl) } else { Manifold::from_mesh_gl(&gl) }
}
fn to_mesh(m: &Manifold) -> Mesh {
    let gl = m.get_mesh_gl(0);
    let pos = gl.vert_properties.chunks_exact(gl.num_prop.max(3) as usize).map(|p| [p[0], p[1], p[2]]).collect();
    let w = Mesh { pos, tri: gl.tri_verts.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect() }.weld();
    compact(drop_copies(&w).0)
}
/// Forget vertices no triangle uses.
fn compact(m: Mesh) -> Mesh {
    let mut map = vec![NONE; m.pos.len()];
    let mut pos = vec![];
    let tri = m.tri.iter().map(|t| t.map(|i| {
        if map[i as usize] == NONE { map[i as usize] = pos.len() as u32; pos.push(m.pos[i as usize]); }
        map[i as usize]
    })).collect();
    Mesh { pos, tri }
}

/// Keep one of identical triangles, and neither of a pair facing opposite ways (a flat flap).
fn drop_copies(m: &Mesh) -> (Mesh, usize) {
    let mut keys: Vec<([u32; 3], usize, i32)> = m.tri.iter().enumerate().map(|(i, t)| {
        let k = (0..3).min_by_key(|k| t[*k]).unwrap();
        let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
        ([a, b.min(c), b.max(c)], i, if b < c { 1 } else { -1 })
    }).collect();
    keys.sort_unstable();
    let mut keep = vec![true; m.tri.len()];
    for g in keys.chunk_by(|a, b| a.0 == b.0).filter(|g| g.len() > 1) {
        let sum: i32 = g.iter().map(|k| k.2).sum();
        for k in g { keep[k.1] = false; }
        if let Some(k) = g.iter().find(|k| k.2 * sum > 0) { keep[k.1] = true; }
    }
    let tri: Vec<_> = m.tri.iter().zip(&keep).filter(|t| *t.1).map(|t| *t.0).collect();
    let n = m.tri.len() - tri.len();
    (Mesh { pos: m.pos.clone(), tri }, n)
}

/// Make neighbours agree on winding, flipping the minority. Returns how many flipped.
fn agree(m: &mut Mesh) -> Result<usize, String> {
    let mut next = vec![[(NONE, false); 3]; m.tri.len()];
    each_edge(&m.tri, m.pos.len(), |a, _, s| if let [x, y] = s {
        let up = |h: u32| m.tri[h as usize / 3][h as usize % 3] == a;
        let same = up(x.1) == up(y.1);
        next[x.1 as usize / 3][x.1 as usize % 3] = (y.1 / 3, same);
        next[y.1 as usize / 3][y.1 as usize % 3] = (x.1 / 3, same);
    });
    let mut flip: Vec<Option<bool>> = vec![None; m.tri.len()];
    let mut total = 0;
    for t0 in 0..m.tri.len() {
        if flip[t0].is_some() { continue; }
        flip[t0] = Some(false);
        let (mut group, mut i) = (vec![t0], 0);
        while i < group.len() {
            let t = group[i];
            i += 1;
            for (n, same) in next[t].into_iter().filter(|n| n.0 != NONE) {
                let want = flip[t].unwrap() ^ same;
                match flip[n as usize] {
                    None => { flip[n as usize] = Some(want); group.push(n as usize); }
                    Some(f) if f != want => return Err(format!("surface is one-sided (like a Moebius strip) near {}: it has no inside, rebuild it", at(mid(&m.corners(t).map(d))))),
                    _ => {}
                }
            }
        }
        let n = group.iter().filter(|t| flip[**t] == Some(true)).count();
        let minority = n * 2 <= group.len();
        for t in &group { if flip[*t] == Some(minority) { m.tri[*t].swap(1, 2); } }
        total += if minority { n } else { group.len() - n };
    }
    Ok(total)
}

/// Cap flat boundary loops. Err when an opening is not clearly a flat hole.
fn cap(m: &mut Mesh) -> Result<Vec<String>, String> {
    let mut next: BTreeMap<u32, u32> = BTreeMap::new();
    let mut tangled = None;
    each_edge(&m.tri, m.pos.len(), |_, _, s| if let [(_, h)] = s {
        let (t, k) = (m.tri[*h as usize / 3], *h as usize % 3);
        // The cap runs against the existing side.
        if next.insert(t[(k + 1) % 3], t[k]).is_some() { tangled = Some(t[(k + 1) % 3]); }
    });
    if let Some(v) = tangled { return Err(format!("openings meet at {}: cannot tell what is missing, rebuild that shape", at(d(m.pos[v as usize])))); }
    let (lo, hi) = m.bounds();
    let whole = len(sub(d(hi), d(lo)));
    let mut done = vec![];
    while let Some((&v0, _)) = next.iter().next() {
        let mut lp = vec![v0];
        let mut v = v0;
        loop {
            let Some(n) = next.remove(&v) else { return Err(format!("ragged opening at {}: rebuild that shape", at(d(m.pos[v as usize])))) };
            if n == v0 { break; }
            lp.push(n);
            v = n;
        }
        let p: Vec<D> = lp.iter().map(|i| d(m.pos[*i as usize])).collect();
        let c = mul(p.iter().fold([0.0; 3], |a, q| add(a, *q)), 1.0 / p.len() as f64);
        let n = unit((0..p.len()).fold([0.0; 3], |s, i| add(s, cross(sub(p[i], c), sub(p[(i + 1) % p.len()], c)))));
        let wide = 2.0 * p.iter().map(|q| len(sub(*q, c))).fold(0.0, f64::max);
        let bump = p.iter().map(|q| dot(sub(*q, c), n).abs()).fold(0.0, f64::max);
        let what = format!("opening with {} edges, {} studs wide, at {}", p.len(), num(wide), at(c));
        if p.len() == 3 { m.tri.push([lp[0], lp[1], lp[2]]); done.push(format!("capped flat {what}")); continue; }
        if bump > 1e-3 * wide { return Err(format!("{what} is not flat (off by {}): guessing its surface is unsound, rebuild that shape", num(bump))); }
        if wide > 0.5 * whole { return Err(format!("{what} is a whole open side, not a small hole: close the shape yourself")); }
        // Ear clipping: always take the roundest valid ear.
        let mut idx: Vec<usize> = (0..p.len()).collect();
        while idx.len() > 2 {
            let k = idx.len();
            let ear = (0..k).filter_map(|i| {
                let t = [p[idx[(i + k - 1) % k]], p[idx[i]], p[idx[(i + 1) % k]]];
                let (a, l) = (dot(cross(edge(&t, 0), edge(&t, 1)), n), longest(&t));
                let clear = (0..k).filter(|j| *j != i && *j != (i + 1) % k && *j != (i + k - 1) % k)
                    .all(|j| (0..3).any(|e| dot(cross(edge(&t, e), sub(p[idx[j]], t[e])), n) < 0.0));
                (a > 1e-9 * l * l && clear).then_some((a / (l * l), i))
            }).max_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)));
            let Some((_, i)) = ear else { return Err(format!("{what} crosses itself: rebuild that shape")) };
            m.tri.push([(i + k - 1) % k, i, (i + 1) % k].map(|j| lp[idx[j]]));
            idx.remove(i);
        }
        done.push(format!("capped flat {what}"));
    }
    Ok(done)
}

/// Point every shell the right way: outer shells outward, voids inward.
fn outward(m: &mut Mesh) -> usize {
    let g = Geo::new(m);
    let o = topo(m);
    let s = shells(m, &g, &o);
    // A shell directly inside another is a void when their windings differ, whichever way both face.
    let up: Vec<Option<usize>> = s.iter().enumerate().map(|(i, a)| {
        if s.len() == 1 { return None; }
        let hits = g.shoot(mid(&g.t[a.big]), g.n[a.big], 0.0, |t| o.shell[t] as usize == i)?;
        let mut sum = BTreeMap::new();
        for (t, w) in hits { *sum.entry(o.shell[t] as usize).or_insert(0) += w; }
        sum.into_iter().filter(|e| e.1 != 0).map(|e| e.0).min_by(|x, y| s[*x].vol.abs().total_cmp(&s[*y].vol.abs()))
    }).collect();
    let flip: Vec<bool> = (0..s.len()).map(|i| {
        let (mut want, mut j) = (1.0, i); // +1 solid, -1 void
        for _ in 0..s.len() {
            let Some(p) = up[j] else { break };
            if s[p].vol * s[j].vol < 0.0 { want = -want; }
            j = p;
        }
        s[i].vol * want < 0.0
    }).collect();
    for (t, tr) in m.tri.iter_mut().enumerate() { if flip[o.shell[t] as usize] { tr.swap(1, 2); } }
    flip.iter().filter(|f| **f).count()
}

struct Fit { mesh: Mesh, dev: f64, drift: f64 }

/// Being over the limit is no obstacle while still reducing or splitting.
fn only_big(r: &Report) -> bool { r.errors.len() == (r.tris > MAX_TRIS) as usize }

/// None when the simplified `mesh` is not a faithful, clean copy of `from`.
fn faithful(mesh: Mesh, from: &Mesh, was: &Report, diag: f64, slack: f64) -> Option<Fit> {
    let r = check(&mesh);
    let drift = r.volume / was.volume - 1.0;
    if !only_big(&r) || (r.holes, r.solids, r.voids) != (was.holes, was.solids, was.voids) || drift.abs() > 0.02 * slack { return None; }
    let g = Geo::new(&mesh);
    let mut dev = 0.0f64;
    for p in &from.pos {
        // Nearest surface: grow a search box until the hit is certain.
        let q = d(*p);
        let mut reach = (dev * 1.01).max(diag * 1e-5);
        dev = dev.max(loop {
            let mut best = f64::INFINITY;
            g.query(&Bx { lo: *p, hi: *p }.grow(reach as f32), 0, |t| best = best.min(len(sub(q, nearest(q, &g.t[t])))));
            if best <= reach { break best; }
            if reach > 0.02 * slack * diag { return None; }
            reach *= 3.0;
        });
        if dev > 0.015 * slack * diag { return None; }
    }
    Some(Fit { mesh, dev, drift })
}

/// The gentlest faithful simplification under `max`, or the one with the lowest count that stays faithful.
/// `slack` widens the allowed deviation; an explicit budget is consent to a coarser shape.
fn reduce(m: &Mesh, was: &Report, max: usize, slack: f64) -> Result<Fit, Option<Fit>> {
    let src = to_manifold(m, false);
    if src.status() != Error::NoError || src.is_empty() { return Err(None); }
    let (lo, hi) = m.bounds();
    let diag = len(sub(d(hi), d(lo)));
    // Tolerance as a fraction of the diagonal, bisected on a log scale after trying both ends.
    let (mut a, mut b) = (1e-6f64.ln(), (0.015 * slack).ln());
    let (mut fit, mut best, mut least): (Option<Fit>, Option<Fit>, usize) = (None, None, m.tri.len());
    for step in 0..12 {
        let x = match step { 0 => a, 1 => b, _ => (a + b) * 0.5 };
        let mesh = to_mesh(&src.simplify(x.exp() * diag));
        let few = mesh.tri.len();
        // Neither fits nor improves on the best count so far: no need to look closer.
        let good = if few > max && few >= least { None } else { faithful(mesh, m, was, diag, slack) };
        let sound = good.is_some();
        if few <= max && sound {
            fit = good;
            if step == 0 { break; }
            b = x;
        } else if few <= max || (!sound && few < least) {
            b = x; // too coarse to be faithful
        } else if step == 1 {
            if sound { best = good; }
            break; // even the coarsest allowed does not fit
        } else {
            a = x;
            if sound && few < least { (least, best) = (few, good); }
        }
        if step > 0 && b - a < 0.05 { break; }
    }
    fit.ok_or(best)
}

/// Cut into closed pieces of at most `max` triangles.
fn split(m: &Mesh, max: usize, depth: usize, out: &mut Vec<Mesh>) -> Result<(), String> {
    if m.tri.len() <= max { out.push(m.clone()); return Ok(()); }
    if depth == 0 { return Err("splitting does not get the pieces under the limit: lower the segment counts".into()); }
    let src = to_manifold(m, false);
    if src.status() != Error::NoError { return Err(format!("cannot split: {:?}", src.status())); }
    let (lo, hi) = m.bounds();
    let k = (0..3).max_by(|a, b| (hi[*a] - lo[*a]).total_cmp(&(hi[*b] - lo[*b])).then(b.cmp(a))).unwrap();
    let n: D = std::array::from_fn(|j| (j == k) as u8 as f64);
    // The exact middle often runs along existing edges; nudge when that spoils a piece.
    for f in [0.5, 0.487, 0.516, 0.461, 0.543, 0.42, 0.58] {
        let (a, b) = src.split_by_plane(Vec3::new(n[0], n[1], n[2]), lo[k] as f64 + f * (hi[k] as f64 - lo[k] as f64));
        let (a, b) = (to_mesh(&a), to_mesh(&b));
        let (ra, rb) = (check(&a), check(&b));
        if only_big(&ra) && only_big(&rb) && ((ra.volume + rb.volume) / src.volume() - 1.0).abs() < 1e-3 {
            split(&b, max, depth - 1, out)?;
            return split(&a, max, depth - 1, out);
        }
    }
    Err(format!("no clean cut found across {} near {}: lower the segment counts", ["X", "Y", "Z"][k], num((lo[k] + hi[k]) as f64 * 0.5)))
}

/// Repair + fit to `max_tris`. Returns resulting meshes (more than one only when split)
/// and a line per action taken. Err when no sound fix exists.
pub fn fix(m: &Mesh, max_tris: usize) -> Result<(Vec<Mesh>, Vec<String>), String> { fix_left(m, max_tris).map(|r| (r.0, r.1)) }

/// A line of that log, saying which part it is about.
pub fn about(name: &str, d: &str) -> String {
    let (kind, d) = d.split_at(if d.starts_with("warn ") { 5 } else { 0 });
    format!("{kind}{name}: {d}")
}

/// How far a budget may bend a shape, as a multiple of what is done unasked.
pub const CONSENT: f64 = 4.0;

/// The same, and how much of `CONSENT` is left for a budget of the whole model.
pub fn fix_left(m: &Mesh, max_tris: usize) -> Result<(Vec<Mesh>, Vec<String>, f32), String> {
    let max = max_tris.min(MAX_TRIS);
    let mut r = check(m);
    if r.errors.is_empty() && m.tri.len() <= max { return Ok((vec![m.clone()], vec![], CONSENT as f32)); }
    if m.tri.is_empty() || m.pos.iter().flatten().any(|c| !c.is_finite()) || m.tri.iter().flatten().any(|i| *i as usize >= m.pos.len()) {
        return Err(r.errors.join("; "));
    }
    let mut log = vec![];
    let mut w = compact(m.weld());
    if w.tri.len() < m.tri.len() { log.push(format!("dropped {}", n_of(m.tri.len() - w.tri.len(), "collapsed triangle", "collapsed triangles"))); }
    if !only_big(&r) {
        let (x, n) = drop_copies(&w);
        w = compact(x);
        if n > 0 { log.push(format!("dropped {}", n_of(n, "duplicate triangle", "duplicate triangles"))); }
        if w.tri.is_empty() { return Err("the mesh has no thickness at all: nothing solid to keep, give it depth".into()); }
        let n = agree(&mut w)?;
        if n > 0 { log.push(format!("flipped {} to match their neighbours", n_of(n, "triangle", "triangles"))); }
        log.extend(cap(&mut w)?);
        let n = outward(&mut w);
        if n > 0 { log.push(format!("turned {} right side out", n_of(n, "inside-out body", "inside-out bodies"))); }
        r = check(&w);
        if !only_big(&r) {
            let why = r.errors.join("; ");
            let src = to_manifold(&w, true);
            if src.status() != Error::NoError { return Err(format!("no sound repair: {why}")); }
            let x = to_mesh(&src.rebuild_solid(WindingRule::Positive));
            let q = check(&x);
            if !only_big(&q) { return Err(format!("no sound repair: {why}")); }
            // A union only ever removes doubled volume. Growth or a big loss means a guess.
            if !(0.5..1.02).contains(&(q.volume / r.volume)) { return Err(format!("no sound repair (rebuilding changes the volume {} -> {}): {why}", num(r.volume), num(q.volume))); }
            let same = w.tri.len().abs_diff(x.tri.len()) * 20 < w.tri.len() && (q.volume / r.volume - 1.0).abs() < 0.005;
            if same { log.push(format!("dropped surface hidden inside: {} -> {} triangles", commas(w.tri.len()), commas(x.tri.len()))); }
            else { log.push(format!("rebuilt self-crossing surface: {} -> {} triangles, volume {} -> {}, bodies {} -> {}",
                commas(w.tri.len()), commas(x.tri.len()), num(r.volume), num(q.volume), r.solids, q.solids)); }
            (w, r) = (x, q);
        }
    }
    let (mut out, mut left) = (vec![], CONSENT);
    if w.tri.len() <= max { out.push(w); } else {
        let (lo, hi) = w.bounds();
        let diag = len(sub(d(hi), d(lo)));
        let mut spent = |f: &Fit| left -= (f.dev / (0.015 * diag)).max(f.drift.abs() / 0.02);
        match reduce(&w, &r, max, if max < MAX_TRIS { CONSENT } else { 1.0 }) {
            Ok(f) => {
                spent(&f);
                log.push(format!("reduced {} -> {} triangles, max deviation {} studs, volume {:+.2}%", commas(w.tri.len()), commas(f.mesh.tri.len()),
                    if f.dev < 0.001 { format!("{:.6}", f.dev) } else { num(f.dev) }, f.drift * 100.0));
                out.push(f.mesh);
            }
            Err(f) if max < MAX_TRIS => {
                let least = f.as_ref().map_or(w.tri.len(), |f| f.mesh.tri.len());
                if least > MAX_TRIS { return Err(format!("cannot get {} triangles under the {} that Roblox allows: lowest sound count is {}. Use fewer segments, or drop tris= to have it split", commas(w.tri.len()), commas(MAX_TRIS), commas(least))); }
                log.push(format!("warn tris={max} not reached: {} is the lowest count that keeps the shape ({} before); for less use fewer segments", commas(least), commas(w.tri.len())));
                if let Some(f) = &f { spent(f); }
                out.push(f.map_or(w, |f| f.mesh));
            }
            Err(f) => {
                let least = f.map_or(w.tri.len(), |f| f.mesh.tri.len());
                split(&w, max, 12, &mut out)?;
                log.push(format!("split {} triangles into {} closed pieces ({}): reducing stops being faithful at {}", commas(w.tri.len()), out.len(),
                    out.iter().map(|m| commas(m.tri.len())).collect::<Vec<_>>().join(" + "), commas(least)));
            }
        }
    }
    for m in &out {
        let r = check(m);
        if !r.errors.is_empty() { return Err(format!("repair left errors: {}", r.errors.join("; "))); }
    }
    Ok((out, log, left as f32))
}

/// Ever coarser copies of one part that all stay faithful, each with its step; a step is the same tolerance in every part.
type Ladder = std::sync::Arc<Vec<(i32, Mesh)>>;
/// `cap`: the farthest any point may move, in studs.
fn ladder(ms: &[Mesh], left: f64, cap: f64) -> Ladder {
    static KNOWN: std::sync::Mutex<Vec<(u128, Ladder)>> = std::sync::Mutex::new(vec![]);
    let mut h = crate::cache::Hash::new();
    for m in ms { h.bytes(&crate::cache::of_mesh(m).to_le_bytes()); }
    h.u(left.to_bits());
    h.u(cap.to_bits());
    let key = h.done();
    if let Some(l) = KNOWN.lock().unwrap().iter().find(|l| l.0 == key) { return l.1.clone(); }
    // Pieces of a split part go back together, or their seams would open.
    let m = if let [m] = ms { m.clone() } else { to_mesh(&ms.iter().map(|m| to_manifold(m, false)).reduce(|a, b| a.boolean(&b, manifold_rust::types::OpType::Add)).unwrap()) };
    let r = check(&m);
    let mut out: Vec<(i32, Mesh)> = vec![];
    if only_big(&r) {
        // Every body on its own, as a small one gives out long before a big one.
        let o = topo(&m);
        let mut bodies: Vec<Mesh> = vec![Mesh { pos: m.pos.clone(), tri: vec![] }; if r.voids == 0 { o.shells } else { 1 }];
        for (t, i) in m.tri.iter().zip(&o.shell) { bodies[if r.voids == 0 { *i as usize } else { 0 }].tri.push(*t); }
        let bodies: Vec<Mesh> = bodies.into_iter().map(compact).collect();
        let steps: Vec<_> = bodies.iter().map(|m| coarser(m, left, cap)).collect();
        for k in 0..=steps.iter().flatten().map(|s| s.0).max().unwrap_or(-1) {
            if !steps.iter().flatten().any(|s| s.0 == k) { continue; }
            let x = join(bodies.iter().zip(&steps).map(|(b, s)| s.iter().rev().find(|s| s.0 <= k).map_or(b, |s| &s.1)));
            let q = check(&x);
            let warned = |r: &Report| r.warnings.iter().filter(|w| !w.contains("sliver")).count();
            if q.errors.is_empty() && warned(&q) <= warned(&r) && (q.holes, q.solids, q.voids) == (r.holes, r.solids, r.voids) { out.push((k, x)); }
        }
    }
    let l = Ladder::new(out);
    KNOWN.lock().unwrap().push((key, l.clone()));
    l
}
pub fn join<'a>(ms: impl IntoIterator<Item = &'a Mesh>) -> Mesh {
    ms.into_iter().fold(Mesh::default(), |mut x, m| {
        let n = x.pos.len() as u32;
        x.pos.extend(&m.pos);
        x.tri.extend(m.tri.iter().map(|t| t.map(|i| i + n)));
        x
    })
}
fn coarser(m: &Mesh, left: f64, cap: f64) -> Vec<(i32, Mesh)> {
    let (r, src, (lo, hi)) = (check(m), to_manifold(m, false), m.bounds());
    let diag = len(sub(d(hi), d(lo)));
    let max = (0.015 * left * diag).min(cap);
    let (mut out, mut last, mut bad) = (vec![], m.tri.len(), 0);
    if src.status() != Error::NoError || !only_big(&r) { return out; }
    let (mut k, mut t) = (-1, 5e-4 / 1.4);
    loop {
        (k, t) = (k + 1, t * 1.4);
        if t > max || bad > 1 { break; }
        let x = to_mesh(&src.simplify(t));
        if x.tri.len() >= last { continue; }
        match faithful(x, m, &r, diag, left).filter(|f| f.dev <= max) { Some(f) => { last = f.mesh.tri.len(); out.push((k, f.mesh)); } None => bad += 1 }
    }
    out
}

/// Share of the size of the whole model that simplifying may move a point: less than shows in a picture of it.
const UNSEEN: f64 = 0.0025;

/// Simplify parts until all together have at most `budget` triangles, or as few as stays faithful: everywhere by the same
/// tolerance, so the parts with triangles to spare give the most. None = that part stays as it is, as all in `keep` do.
pub fn thin(parts: &[(&[Mesh], f32)], keep: &[bool], budget: usize) -> Vec<Option<Mesh>> {
    let b = parts.iter().flat_map(|p| p.0).map(|m| m.bounds()).fold(Bx::NONE, |b, (lo, hi)| b.join(Bx { lo, hi }));
    let cap = UNSEEN * len(sub(d(b.hi), d(b.lo)));
    let all = crate::app::parallel(&(0..parts.len()).collect::<Vec<_>>(), |i| if keep[*i] { Ladder::default() } else { ladder(parts[*i].0, parts[*i].1 as f64, cap) });
    let bare: Vec<usize> = parts.iter().map(|p| p.0.iter().map(|m| m.tri.len()).sum()).collect();
    let rung = |i: usize, step: i32| all[i].iter().rev().find(|r| r.0 <= step);
    let count = |i: usize, step: i32| rung(i, step).map_or(bare[i], |r| r.1.tri.len());
    let total = |step: i32| (0..parts.len()).map(|i| count(i, step)).sum::<usize>();
    let top = all.iter().flat_map(|l| l.iter()).map(|r| r.0).max().unwrap_or(-1);
    let mut step = -1;
    while step < top && total(step) > budget { step += 1; }
    // What is left of the budget spares parts the last step, as many as possible.
    let mut room = budget.saturating_sub(total(step));
    let mut at = vec![step; parts.len()];
    let more = |i: usize| count(i, step - 1) - count(i, step);
    while let Some(i) = (0..parts.len()).filter(|i| at[*i] == step && more(*i) <= room).min_by_key(|i| more(*i)) { room -= more(i); at[i] -= 1; }
    (0..parts.len()).map(|i| rung(i, at[i]).map(|r| r.1.clone())).collect()
}

/// Second chances for a solid that failed its check, none of them big enough to see: needles and sheets go, and bodies
/// that only touch along an edge get a thin bar through it, which makes them one. None when it still fails.
pub fn mend(s: &Manifold, max_tris: usize) -> Option<(Vec<Mesh>, Vec<String>, f32)> {
    use crate::shapes::{bounds, to_mesh};
    let (lo, hi) = bounds(s);
    let long = (hi.x - lo.x).max(hi.y - lo.y).max(hi.z - lo.z);
    let steps = [1e-5, 1e-4, 1e-3].map(|t| (long * t).min(1e-3));
    let sound = |s: &Manifold| {
        let vol = s.volume();
        steps.iter().find_map(|t| {
            let m = to_mesh(&s.simplify(*t));
            let r = check(&m);
            (only_big(&r) && (r.volume / vol - 1.0).abs() < 0.005).then(|| fix_left(&m, max_tris).ok()).flatten()
        })
    };
    if let Some(r) = sound(s) { return Some(r); }
    let m = to_mesh(&s.simplify(steps[0]));
    let mut edges = vec![];
    each_edge(&m.tri, m.pos.len(), |a, b, s| {
        let up = s.iter().filter(|(_, h)| m.tri[*h as usize / 3][*h as usize % 3] == a).count();
        if s.len() > 2 && up * 2 == s.len() { edges.push((d(m.pos[a as usize]), d(m.pos[b as usize]))); }
    });
    if edges.is_empty() || edges.len() > 400 { return None; }
    // As thin as a wall may be.
    let r = (long * 0.05).min(0.037);
    let mut all = s.clone();
    for (a, b) in &edges {
        let e = unit(sub(*b, *a));
        let x = unit(cross(e, if e[1].abs() < 0.9 { [0.0, 1.0, 0.0] } else { [0.0, 0.0, 1.0] }));
        let y = cross(e, x);
        // Turned a little, so that its faces do not lie in those it joins.
        let pos: Vec<Vec3> = [(a, -0.002), (b, 0.002)].iter().flat_map(|(p, out)| (0..4).map(move |i| {
            let t = 0.37 + i as f64 * std::f64::consts::FRAC_PI_2;
            let q = add(add(**p, mul(e, *out)), add(mul(x, r * t.cos()), mul(y, r * t.sin())));
            Vec3::new(q[0], q[1], q[2])
        })).collect();
        all = all.union(&Manifold::hull(&pos));
    }
    let (out, mut log, left) = sound(&all)?;
    log.push(format!("bodies touched along {} only, e.g. at {}; joined them with a bar {} wide", n_of(edges.len(), "edge", "edges"), at(mul(add(edges[0].0, edges[0].1), 0.5)), num(r * std::f64::consts::SQRT_2)));
    Some((out, log, left))
}

// ---------- relations between parts ----------
/// Parts closer than this count as touching.
pub(crate) const TOUCH: f64 = 0.01;

/// Warnings about how parts relate: floating parts, z-fighting faces, fully hidden parts.
pub fn relations(parts: &[Part]) -> Vec<String> { relations_with(parts, None) }

mod advice;
pub use advice::Script;
/// The same for parts built from a script: names its lines and a change that was seen to help.
pub fn relations_with(parts: &[Part], script: Option<Script>) -> Vec<String> {
    let faults = related(parts, true, &Seen::default()).0;
    match script {
        Some(s) if faults.iter().any(|f| !matches!(f.kind, Kind::Other)) => advice::explain(parts, &faults, s),
        _ => faults.iter().map(|f| f.text("", "", None)).collect(),
    }
}

/// Names of parts that `now` would be warned about and `was` not.
pub fn upset(was: &[Part], now: &[Part], seen: &Seen) -> String {
    let key = |f: &Fault| (std::mem::discriminant(&f.kind), f.a.clone(), f.b.clone());
    let old = related(was, true, seen).0;
    related(now, true, seen).0.iter().filter(|f| !old.iter().any(|o| key(o) == key(f) && o.n >= f.n)).fold(String::new(), |s, f| s + &f.a + " " + &f.b + " ")
}

/// What was already worked out about parts and pairs of them. Trying changes looks at almost the same scene hundreds of
/// times; only what is new gets a closer look. It never changes an answer, only how soon it comes.
#[derive(Default)]
pub struct Seen(std::sync::Mutex<(HashMap<u128, Known>, usize)>);
#[derive(Clone)]
enum Known { Geo(Arc<Geo>), Volume(f64), Pair(Arc<Said>),
    /// No piece of this part floats; the key has everything that decides it.
    Quiet }
/// What a pair of parts gives: warnings, ways to mend them, and whether they hold together.
type Said = (Vec<Fault>, Vec<Mend>, bool);
impl Seen {
    /// `kind` keeps the different things known about one part apart.
    fn key(kind: u64, of: &[u128]) -> u128 {
        let mut h = crate::cache::Hash::new();
        h.u(kind);
        for k in of { h.u(*k as u64); h.u((k >> 64) as u64); }
        h.done()
    }
    fn part(p: &Part) -> u128 { Seen::key((p.alpha < 1.0) as u64, &[crate::cache::of(p.name.as_bytes()), crate::cache::of_mesh(&p.mesh)]) }
    /// What is known under each of `keys`; `make` works out the missing ones, on all cores.
    fn all(&self, keys: &[u128], make: &(dyn Fn(usize) -> Known + Sync)) -> Vec<Known> {
        let mut got: Vec<Option<Known>> = { let k = self.0.lock().unwrap(); keys.iter().map(|x| k.0.get(x).cloned()).collect() };
        let new: Vec<usize> = (0..keys.len()).filter(|i| got[*i].is_none()).collect();
        let made = crate::app::parallel(&new, |i| make(*i));
        let mut k = self.0.lock().unwrap();
        for (i, v) in new.into_iter().zip(made) {
            // Some 150 bytes per triangle: start over before it gets out of hand.
            if let Known::Geo(g) = &v { k.1 += g.tri.len(); if k.1 > 600_000 { k.0.retain(|_, v| !matches!(v, Known::Geo(_))); k.1 = 0; } }
            k.0.insert(keys[i], v.clone());
            got[i] = Some(v);
        }
        got.into_iter().flatten().collect()
    }
    fn volume(&self, p: &Part) -> f64 {
        match self.all(&[Seen::key(2, &[Seen::part(p)])], &|_| Known::Volume(check(&p.mesh).volume))[..] { [Known::Volume(v)] => v, _ => unreachable!() }
    }
}

/// One thing wrong between parts, with what is needed to trace it to the script.
#[derive(Clone)]
struct Fault { kind: Kind, a: String, b: String, what: String,
    /// Planes that flicker, or pieces that float; fewer is better.
    n: usize }
#[derive(Clone)]
enum Kind {
    Other,
    /// Shared planes, largest first: normal and points on both parts.
    Flicker(Vec<(D, Vec<D>)>),
    /// Parts that hang together, and the way to the nearest other part, and to one that stands.
    Float(Vec<String>, D, D),
    /// The way to the nearest support, and spots on the surface of the first piece.
    Piece(D, Vec<(D, D)>),
}
impl Fault {
    /// `la`, `lb`: where the script made it, like " (line 4)".
    fn text(&self, la: &str, lb: &str, todo: Option<&str>) -> String {
        let Fault { a, b, what, .. } = self;
        let or = |s: String| todo.map_or(s, String::from);
        match &self.kind {
            Kind::Other => what.clone(),
            Kind::Flicker(_) => format!("{a}{la} and {b}{lb} will flicker (z-fighting): {what}; {}", or("offset one by 0.02 studs".into())),
            Kind::Float(_, mv, _) => format!("{a}{la}{what}; {}", or(format!("move it by {} to touch", at(*mv)))),
            Kind::Piece(mv, _) => format!("{a}{la}: {what}; {}", or(format!("move it by {} to touch", at(*mv)))),
        }
    }
}

/// What `settle` can do about a warning.
#[derive(Clone)]
enum Mend { Move(Vec<String>, D), Grow(String, String, f32) }

/// Close hairline gaps between parts and part faces that share a plane. Keeps a step only when it leaves fewer warnings.
/// `lines`: where the script starts each part. Also gives the parts that grew, as they were drawn.
pub fn settle(parts: &mut Vec<Part>, lines: &[(&str, String)], seen: &Seen) -> (Vec<String>, Vec<(usize, Mesh)>) {
    let mut did = vec![];
    let mut drawn: Vec<(usize, Mesh)> = vec![];
    let named = |n: &str| lines.iter().find(|l| l.0 == n).map_or(n.to_string(), |l| format!("{n} ({})", l.1));
    let (mut warn, mut todo) = related(parts, false, seen);
    let mut tries = 0;
    'again: while tries < 24 {
        for m in &todo {
            let mut next = parts.clone();
            let what;
            let mut was = drawn.clone();
            tries += 1;
            match m {
                Mend::Move(names, d) => {
                    let len = dot(*d, *d).sqrt();
                    if len > 0.1 { continue; }
                    let d = d.map(|c| (c * (1.0 + 0.004 / len)) as f32);
                    for p in next.iter_mut().filter(|p| names.contains(&p.name)) {
                        for q in p.mesh.pos.iter_mut().chain([&mut p.pivot]) { for k in 0..3 { q[k] += d[k]; } }
                    }
                    for q in was.iter_mut().filter(|w| names.contains(&parts[w.0].name)).flat_map(|w| &mut w.1.pos) { for k in 0..3 { q[k] += d[k]; } }
                    what = format!("moved {} by {} to touch", names.iter().map(|n| named(n)).collect::<Vec<_>>().join(", "), at(d.map(|c| c as f64)));
                }
                Mend::Grow(a, b, by) => {
                    let vol = |n: &str| seen.volume(parts.iter().find(|p| p.name == n).unwrap());
                    let n = if (vol(a) < vol(b)) == (*by > 0.0) { a } else { b };
                    let by = by.abs();
                    let i = next.iter().position(|p| p.name == *n).unwrap();
                    let p = &mut next[i];
                    if !was.iter().any(|w| w.0 == i) { was.push((i, p.mesh.clone())); }
                    let (lo, hi) = p.mesh.bounds();
                    for q in p.mesh.pos.iter_mut() { for k in 0..3 {
                        let half = (hi[k] - lo[k]) / 2.0;
                        q[k] += by * (q[k] - (lo[k] + hi[k]) / 2.0) / half;
                    } }
                    what = format!("grew {} by {by} studs each way so it does not flicker with {}", named(n), if n == a { b } else { a });
                }
            }
            let (w, t) = related(&next, false, seen);
            let flick = |w: &[Fault]| w.iter().map(|w| w.n).sum::<usize>();
            if flick(&w) < flick(&warn) { did.push(what); *parts = next; drawn = was; (warn, todo) = (w, t); continue 'again; }
        }
        break;
    }
    (did, drawn)
}

/// `loose`: also look for pieces of a part that hang in the air.
fn related(parts: &[Part], loose: bool, seen: &Seen) -> (Vec<Fault>, Vec<Mend>) {
    let mut out = vec![];
    let other = |a: &str, b: &str, what: String| Fault { kind: Kind::Other, a: a.into(), b: b.into(), what, n: 1 };
    let mut mend = vec![];
    let mut names: BTreeMap<&str, usize> = BTreeMap::new();
    for p in parts { *names.entry(&p.name).or_insert(0) += 1; }
    for (n, c) in names { if c > 1 { out.push(other(n, "", format!("{c} parts are named \"{n}\": give each its own name"))); } }

    // Broken meshes are check's business; skip them here.
    let sound: Vec<&Part> = parts.iter().filter(|p| !p.mesh.tri.is_empty() && p.mesh.pos.iter().flatten().all(|c| c.is_finite())
        && p.mesh.tri.iter().flatten().all(|i| (*i as usize) < p.mesh.pos.len()))
        .collect();
    let keys: Vec<u128> = sound.iter().map(|p| Seen::part(p)).collect();
    let geo: Vec<(&str, Arc<Geo>, bool)> = sound.iter().zip(seen.all(&keys, &|i| Known::Geo(Arc::new(Geo::new(&sound[i].mesh)))))
        .filter_map(|(p, g)| if let Known::Geo(g) = g { Some((p.name.as_str(), g, p.alpha < 1.0)) } else { None }).collect();
    let bx: Vec<Bx> = geo.iter().map(|g| g.1.bounds()).collect();
    let n = geo.len();
    let mut group: Vec<usize> = (0..n).collect();
    fn root(g: &mut [usize], mut i: usize) -> usize { while g[i] != i { g[i] = g[g[i]]; i = g[i]; } i }
    fn link(g: &mut [usize], i: usize, j: usize) { let (x, y) = (root(g, i), root(g, j)); g[x.max(y)] = x.min(y); }
    let pairs: Vec<(usize, usize)> = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j))).filter(|&(i, j)| bx[i].gap2(&bx[j]) <= TOUCH * TOUCH).collect();
    // What each pair says is worked out on all cores, then taken in order.
    let known: Vec<u128> = pairs.iter().map(|&(i, j)| Seen::key(3, &[keys[i], keys[j]])).collect();
    let said = seen.all(&known, &|k| {
            let (i, j) = pairs[k];
            let (mut out, mut fix, mut joined) = (vec![], vec![], false);
            let (a, b) = (&geo[i].1, &geo[j].1);
            let near = a.gap(b, TOUCH * 1.0001, 1e-4);
            if near.is_some() {
                joined = true;
                if let Some(s) = fight(a, b, geo[i].0, geo[j].0) {
                    out.push(s);
                    fix.extend([0.01, 0.02, -0.01, -0.02].map(|by| Mend::Grow(geo[i].0.into(), geo[j].0.into(), by)));
                }
            }
            if near.is_none_or(|g| g.0 > 1e-4) {
                for (x, y) in [(i, j), (j, i)] { // x inside y?
                    let inside = (0..3).all(|k| bx[x].lo[k] >= bx[y].lo[k] && bx[x].hi[k] <= bx[y].hi[k]);
                    if inside && geo[y].1.winding(geo[x].1.t[0][0], [0.0; 3], 0.0, |_| false).is_some_and(|w| w > 0) {
                        // Inside glass is where a bulb belongs.
                        if !geo[y].2 { out.push(other(geo[x].0, geo[y].0, format!("{} is buried inside {} and can never be seen: delete it or move it out", geo[x].0, geo[y].0))); }
                        joined = true;
                    }
                }
            }
            Known::Pair(Arc::new((out, fix, joined)))
    });
    for (&(i, j), s) in pairs.iter().zip(said) {
        let Known::Pair(s) = s else { continue };
        out.extend_from_slice(&s.0);
        mend.extend_from_slice(&s.1);
        if s.2 { link(&mut group, i, j); }
    }

    // Whatever stands on the lowest level is supported; every other loose group floats.
    let floor = bx.iter().map(|b| b.lo[1]).fold(f32::INFINITY, f32::min);
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in 0..n { let r = root(&mut group, i); groups.entry(r).or_default().push(i); }
    let flies = |g: &[usize]| g.iter().all(|i| bx[*i].lo[1] > floor + TOUCH as f32);
    let closest = |g: &[usize], to: &[usize]| {
        let mut pairs: Vec<(f64, usize, usize)> = g.iter().flat_map(|i| to.iter().map(move |j| (*i, *j))).map(|(i, j)| (bx[i].gap2(&bx[j]).sqrt(), i, j)).collect();
        pairs.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut best: Option<(f64, D, D, usize, usize)> = None;
        for (low, i, j) in pairs {
            let limit = best.map_or(f64::INFINITY, |b| b.0);
            if low >= limit { break; }
            if let Some((dist, p, q)) = geo[i].1.gap(&geo[j].1, limit, 0.0) { best = Some((dist, p, q, i, j)); }
        }
        best
    };
    let firm: Vec<usize> = groups.values().filter(|g| !flies(g)).flatten().copied().collect();
    for g in groups.values().filter(|g| flies(g)) {
        let rest: Vec<usize> = (0..n).filter(|j| !g.contains(j)).collect();
        let Some((dist, p, q, i, j)) = closest(g, &rest) else { continue };
        // What is nearest may float itself.
        let sure = if !loose || firm.contains(&j) { sub(q, p) } else { closest(g, &firm).map_or(sub(q, p), |b| sub(b.2, b.1)) };
        let mv = sub(q, p);
        let k = (0..3).max_by(|a, b| mv[*a].abs().total_cmp(&mv[*b].abs()).then(b.cmp(a))).unwrap();
        let place = [["left of", "right of"], ["below", "above"], ["in front of", "behind"]][k][(mv[k] < 0.0) as usize];
        let more = if g.len() > 1 { format!(" (with {} attached)", n_of(g.len() - 1, "part", "parts")) } else { String::new() };
        let all: Vec<String> = g.iter().map(|i| geo[*i].0.to_string()).collect();
        out.push(Fault { a: geo[i].0.into(), b: String::new(), what: format!("{more} floats: {} studs {place} {}, touching nothing", num(dist), geo[j].0), n: 1, kind: Kind::Float(all.clone(), mv, sure) });
        mend.push(Mend::Move(all, mv));
    }
    if loose {
        // Whether all pieces are held depends on the ground and the parts within reach, nothing else.
        let mut todo: Vec<(usize, u128)> = (0..n).map(|i| {
            let near = (0..n).filter(|j| *j != i && bx[i].gap2(&bx[*j]) <= TOUCH * TOUCH);
            (i, Seen::key(4 + ((floor.to_bits() as u64) << 32), &std::iter::once(i).chain(near).map(|k| keys[k]).collect::<Vec<_>>()))
        }).collect();
        { let k = seen.0.lock().unwrap(); todo.retain(|t| !k.0.contains_key(&t.1)); }
        let got = crate::app::parallel(&todo, |t| pieces(&sound[t.0].mesh, t.0, &geo, floor));
        let mut k = seen.0.lock().unwrap();
        for (t, f) in todo.iter().zip(got) { match f { Some(f) => out.push(f), None => { k.0.insert(t.1, Known::Quiet); } } }
    }
    (out, mend)
}

/// Separate solids of part `me` that touch nothing: neither the rest of it, nor another part, nor the ground.
fn pieces(m: &Mesh, me: usize, geo: &[(&str, Arc<Geo>, bool)], floor: f32) -> Option<Fault> {
    let m = m.weld();
    // Triangles that share a point hang together.
    let mut up: Vec<u32> = (0..m.pos.len() as u32).collect();
    fn root(up: &mut [u32], mut i: u32) -> u32 { while up[i as usize] != i { up[i as usize] = up[up[i as usize] as usize]; i = up[i as usize]; } i }
    for t in &m.tri { for k in 1..3 { let (a, b) = (root(&mut up, t[0]), root(&mut up, t[k])); up[a.max(b) as usize] = a.min(b); } }
    let mut sets: BTreeMap<u32, Vec<[u32; 3]>> = BTreeMap::new();
    for t in &m.tri { sets.entry(root(&mut up, t[0])).or_default().push(*t); }
    if sets.len() < 2 { return None; }
    let mut all: Vec<Geo> = sets.into_values().map(|tri| Geo::of(&m.pos, tri)).collect();
    // A hollow is not a piece.
    all.retain(|g| { let c = g.t[0][0]; g.t.iter().map(|t| dot(sub(t[0], c), cross(sub(t[1], c), sub(t[2], c)))).sum::<f64>() > 0.0 });
    let bx: Vec<Bx> = all.iter().map(|g| g.bounds()).collect();
    let holds = |a: &Geo, x: &Bx, b: &Geo, y: &Bx| (0..3).all(|k| y.lo[k] >= x.lo[k] && y.hi[k] <= x.hi[k]) && a.winding(b.t[0][0], [0.0; 3], 0.0, |_| false).is_some_and(|w| w > 0);
    let close = |a: &Geo, x: &Bx, b: &Geo, y: &Bx| x.gap2(y) <= TOUCH * TOUCH && (a.gap(b, TOUCH * 1.0001, 1e-4).is_some() || holds(a, x, b, y) || holds(b, y, a, x));
    let near: Vec<(usize, Bx)> = (0..geo.len()).filter(|j| *j != me).map(|j| (j, geo[j].1.bounds())).collect();
    let mut held: Vec<bool> = (0..all.len()).map(|i| bx[i].lo[1] <= floor + TOUCH as f32 || near.iter().any(|(j, b)| close(&all[i], &bx[i], &geo[*j].1, b))).collect();
    // When nothing holds any of it, the part as a whole floats, and that is said already.
    if held.iter().all(|h| *h) || !held.iter().any(|h| *h) { return None; }
    let mut todo: Vec<usize> = (0..all.len()).filter(|i| held[*i]).collect();
    while let Some(i) = todo.pop() {
        for j in 0..all.len() { if !held[j] && close(&all[i], &bx[i], &all[j], &bx[j]) { held[j] = true; todo.push(j); } }
    }
    let loose: Vec<usize> = (0..all.len()).filter(|i| !held[*i]).collect();
    let mut groups: Vec<Vec<usize>> = vec![];
    let mut seen = vec![false; all.len()];
    for &i in &loose {
        if seen[i] { continue; }
        seen[i] = true;
        let (mut g, mut k) = (vec![i], 0);
        while k < g.len() {
            for &j in &loose { if !seen[j] && close(&all[g[k]], &bx[g[k]], &all[j], &bx[j]) { seen[j] = true; g.push(j); } }
            k += 1;
        }
        groups.push(g);
    }
    let g = groups.first()?;
    let b = g.iter().fold(Bx::NONE, |b, i| b.join(bx[*i]));
    let mut best = (f64::INFINITY, [0.0; 3], [0.0; 3], "");
    let mut to: Vec<(f64, usize, &Geo, &str)> = g.iter().flat_map(|i| (0..all.len()).filter(|j| held[*j]).map(|j| (bx[*i].gap2(&bx[j]).sqrt(), *i, &all[j], geo[me].0))
        .chain(near.iter().map(|(j, b)| (bx[*i].gap2(b).sqrt(), *i, &*geo[*j].1, geo[*j].0)))).collect();
    to.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (low, i, o, name) in to {
        if low >= best.0 { break; }
        if let Some((dist, p, q)) = all[i].gap(o, best.0, 0.0) { best = (dist, p, q, name); }
    }
    let r = |x: f64| num((x * 100.0).round() / 100.0);
    let size = (0..3).map(|k| r((b.hi[k] - b.lo[k]) as f64)).collect::<Vec<_>>().join("x");
    let mid_of = at(std::array::from_fn(|k| (((b.lo[k] + b.hi[k]) * 0.5) as f64 * 100.0).round() / 100.0));
    let gap = format!("{} from {}", num(best.0), best.3);
    let what = if groups.len() == 1 { format!("a piece {size} at {mid_of} floats, {gap}") } else { format!("{} pieces float, e.g. {size} at {mid_of}, {gap}", groups.len()) };
    let spots: Vec<(D, D)> = g.iter().flat_map(|i| all[*i].t.iter().map(mid).zip(all[*i].n.iter().copied())).collect();
    let step = spots.len().div_ceil(40);
    Some(Fault { a: geo[me].0.into(), b: String::new(), what, n: groups.len(), kind: Kind::Piece(sub(best.2, best.1), spots.into_iter().step_by(step).collect()) })
}

/// Faces of two parts in the same plane, facing the same way, overlapping.
fn fight(a: &Geo, b: &Geo, na: &str, nb: &str) -> Option<Fault> {
    const NEAR: f64 = 0.002;
    // (normal, plane offset, area, example point, size and middle of every overlap)
    let mut planes: Vec<(D, f64, f64, D, Vec<(f64, D)>)> = vec![];
    a.query(&b.bounds().grow(NEAR as f32), 0, |i| {
        let (n, t) = (a.n[i], &a.t[i]);
        let near = t.iter().fold(Bx::NONE, |x, p| { let p = p.map(|c| c as f32); x.join(Bx { lo: p, hi: p }) }).grow(NEAR as f32);
        b.query(&near, 0, |j| {
            let u = &b.t[j];
            if dot(n, b.n[j]) < 0.9999 || u.iter().any(|p| dot(sub(*p, t[0]), n).abs() > NEAR) { return; }
            let (size, c) = flat_area(t, u, n);
            if size < 1e-9 { return; }
            let off = dot(t[0], n);
            match planes.iter_mut().find(|p| dot(p.0, n) > 0.9999 && (p.1 - off).abs() <= NEAR) {
                Some(p) => { p.2 += size; p.4.push((size, c)); }
                None => planes.push((n, off, size, lap(t, u), vec![(size, c)])),
            }
        });
    });
    planes.retain(|p| p.2 > 1e-3);
    planes.sort_by(|x, y| y.2.total_cmp(&x.2));
    let p = planes.first()?;
    let k = (0..3).max_by(|x, y| p.0[*x].abs().total_cmp(&p.0[*y].abs())).unwrap();
    let plane = if p.0[k].abs() > 0.9999 {
        format!("{}{} faces at {} = {}", if p.0[k] > 0.0 { '+' } else { '-' }, ["X", "Y", "Z"][k], ["x", "y", "z"][k], num(p.3[k]))
    } else { format!("sloped faces (normal {})", at(p.0)) };
    let more = if planes.len() > 1 { format!(" and {}", n_of(planes.len() - 1, "more plane", "more planes")) } else { String::new() };
    let what = format!("{plane} overlap over {} square studs near {}{more}", num(p.2), at(p.3));
    Some(Fault { a: na.into(), b: nb.into(), what, n: planes.len(), kind: Kind::Flicker(planes.iter_mut().map(|p| {
        p.4.sort_by(|x, y| y.0.total_cmp(&x.0));
        (p.0, p.4.iter().take(60).map(|c| c.1).collect())
    }).collect()) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::test_box as bx;

    fn join(ms: &[Mesh]) -> Mesh {
        let mut o = Mesh::default();
        for m in ms {
            let n = o.pos.len() as u32;
            o.pos.extend(&m.pos);
            o.tri.extend(m.tri.iter().map(|t| t.map(|i| i + n)));
        }
        o
    }
    fn flip(m: &Mesh) -> Mesh { Mesh { pos: m.pos.clone(), tri: m.tri.iter().map(|t| [t[0], t[2], t[1]]).collect() } }
    fn unit_box() -> Mesh { bx([0.0; 3], [1.0; 3]) }
    #[track_caller]
    fn clean(m: &Mesh) -> Report { let r = check(m); assert!(r.errors.is_empty(), "{:?}", r.errors); assert!(r.closed); r }
    #[track_caller]
    fn fails(m: &Mesh, word: &str) -> Report { let r = check(m); assert!(r.errors.iter().any(|e| e.contains(word)), "no '{word}' in {:?}", r.errors); r }
    fn part(name: &str, mesh: Mesh) -> Part { Part { name: name.into(), color: [0; 3], pivot: [0.0; 3], mesh, crease: 30.0, mat: "plastic", stud: 1.0, alpha: 1.0, shade: vec![] } }
    fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }

    struct Rng(u64);
    impl Rng {
        fn f(&mut self) -> f64 {
            self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn n(&mut self, n: usize) -> usize { (self.f() * n as f64) as usize }
        fn r(&mut self, a: f64, b: f64) -> f64 { a + (b - a) * self.f() }
    }
    fn blob(r: &mut Rng) -> Manifold {
        let m = match r.n(3) {
            0 => Manifold::cube(v(r.r(0.3, 3.0), r.r(0.3, 3.0), r.r(0.3, 3.0)), true),
            1 => Manifold::sphere(r.r(0.3, 1.5), 8 + 4 * r.n(8) as i32),
            _ => Manifold::cylinder(r.r(0.3, 3.0), r.r(0.2, 1.2), r.r(0.2, 1.2), 5 + r.n(30) as i32),
        };
        let m = if r.n(3) == 0 { m } else { m.rotate(r.r(0.0, 360.0), r.r(0.0, 360.0), r.r(0.0, 360.0)) };
        m.translate(v(r.r(-1.0, 1.0), r.r(-1.0, 1.0), r.r(-1.0, 1.0)))
    }
    /// Box with every face cut into n x n pairs of triangles.
    fn grid(a: [f32; 3], b: [f32; 3], n: u32) -> Mesh {
        let (b0, mut m) = (bx(a, b), Mesh::default());
        for t in 0..12 {
            let c = b0.corners(t);
            let p = |i: u32, j: u32| -> [f32; 3] { std::array::from_fn(|k| c[0][k] + ((c[1][k] - c[0][k]) * i as f32 + (c[2][k] - c[0][k]) * j as f32) / n as f32) };
            let mut tri = |x: [[f32; 3]; 3]| { let s = m.pos.len() as u32; m.pos.extend(x); m.tri.push([s, s + 1, s + 2]); };
            for i in 0..n { for j in 0..n - i {
                tri([p(i, j), p(i + 1, j), p(i, j + 1)]);
                if i + j + 1 < n { tri([p(i + 1, j), p(i + 1, j + 1), p(i, j + 1)]); }
            } }
        }
        m.weld()
    }

    #[test]
    fn box_is_clean() {
        let r = clean(&unit_box());
        assert_eq!((r.holes, r.solids, r.voids, r.tris), (Some(0), 1, 0, 12));
        assert!((r.volume - 1.0).abs() < 1e-9 && (r.thinnest - 1.0).abs() < 1e-6 && r.warnings.is_empty(), "{r:?}");
        // Unwelded corners are fine, and so is being far from the origin.
        let m = unit_box();
        clean(&Mesh { pos: (0..12).flat_map(|t| m.corners(t)).collect(), tri: (0..12).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect() });
        clean(&bx([1000.0; 3], [1001.0; 3]));
    }
    #[test]
    fn bad_input_never_panics() {
        fails(&Mesh::default(), "empty");
        fails(&Mesh { pos: vec![[0.0; 3]], tri: vec![] }, "empty");
        fails(&Mesh { pos: vec![[0.0; 3]; 3], tri: vec![[0, 1, 2]] }, "collapsed");
        let mut m = unit_box(); m.pos[3][1] = f32::NAN;
        fails(&m, "NaN"); assert!(fix(&m, 100).is_err());
        let mut m = unit_box(); m.pos[3][1] = f32::INFINITY; fails(&m, "NaN");
        let mut m = unit_box(); m.tri[5][0] = 99;
        fails(&m, "missing vertices"); assert!(fix(&m, 100).is_err());
        assert!(fix(&Mesh::default(), 100).is_err());
    }
    #[test]
    fn topology_errors() {
        let mut m = unit_box(); m.tri.remove(4);
        let r = fails(&m, "3 open edges"); assert!(!r.closed && r.holes.is_none());
        let mut m = unit_box(); m.tri[4].swap(0, 1); fails(&m, "winding across 3 edges");
        let mut m = unit_box(); m.tri.push(m.tri[4]); fails(&m, "1 duplicate"); fails(&m, "more than 2");
        let r = fails(&flip(&unit_box()), "inside-out"); assert_eq!((r.voids, r.solids), (0, 1));
        // One of two bodies inverted, with positive total volume.
        fails(&join(&[bx([0.0; 3], [3.0; 3]), flip(&bx([5.0; 3], [6.0; 3]))]), "inside-out");
    }
    #[test]
    fn edge_and_vertex_contact() {
        let r = fails(&join(&[unit_box(), bx([1.0, 1.0, 0.0], [2.0, 2.0, 1.0])]), "touch along 1 edge");
        assert_eq!(r.errors.len(), 1, "{:?}", r.errors);
        // An edge resting on the middle of a face shares no vertices, so only a warning tells.
        let tilted = to_mesh(&Manifold::cube(v(1.0, 1.0, 1.0), true).rotate(0.0, 0.0, 45.0).translate(v(0.5, 1.0 + 0.5f64.sqrt(), 0.5)));
        assert!(check(&join(&[bx([-1.0, 0.0, -1.0], [2.0, 1.0, 2.0]), tilted])).warnings.iter().any(|w| w.contains("touch along a line")));
        // Only shared corners: proper solids, no invented hole.
        let r = clean(&join(&[unit_box(), bx([1.0; 3], [2.0; 3]), bx([-1.0; 3], [0.0; 3])]));
        assert_eq!((r.holes, r.solids), (Some(0), 3));
    }
    #[test]
    fn zero_thickness() {
        fails(&bx([0.0; 3], [1.0, 0.0, 1.0]), "zero thickness");
        fails(&bx([0.0; 3], [1.0, 1e-6, 1.0]), "zero thickness");
        fails(&Mesh { pos: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], tri: vec![[0, 1, 2], [0, 2, 1]] }, "zero thickness");
        // A cube with a flat fin folded out of one side: closed, positive volume, still broken.
        let mut m = unit_box();
        let on = |t: &[u32; 3]| (0..3).find(|k| (t[*k], t[(*k + 1) % 3]) == (3, 7));
        let i = m.tri.iter().position(|t| on(t).is_some()).unwrap();
        let c = m.tri[i][(on(&m.tri[i]).unwrap() + 2) % 3];
        m.pos.push([1.0, 2.0, 0.5]); // 8: tip of the fin
        m.pos.push([1.0, 1.0, 0.5]); // 9: middle of the edge 3-7
        // Edge 3-7 becomes 3-9-7 on both sides, with the fin 9-7-8 standing between them.
        let j = m.tri.iter().position(|t| (0..3).any(|k| (t[k], t[(k + 1) % 3]) == (7, 3))).unwrap();
        let e = *m.tri[j].iter().find(|x| **x != 3 && **x != 7).unwrap();
        m.tri[i] = [3, 9, c];
        m.tri[j] = [7, 9, e];
        m.tri.extend([[9, 3, e], [9, 8, c], [8, 7, c], [9, 7, 8]]);
        // c - 8 is not planar with the fin, so move the fin base: side c now runs over the tip.
        assert!(!check(&m).errors.is_empty(), "fin");
        // Fold lying in one plane: a flap up and back down along x = 1.
        let mut m = unit_box();
        m.tri[i] = [3, 7, 7];
        m.tri.remove(i);
        m.pos.push([1.0, 2.0, 0.5]);
        m.tri.extend([[3, 8, c], [8, 7, c]]); // big side bulges up above y = 1 in the same plane
        m.tri.extend([[3, 7, 8]]); // and comes back down, facing the other way
        let _ = fails(&m, "zero thickness");
        // Two boxes pressed face to face without a union.
        fails(&join(&[unit_box(), bx([0.2, 1.0, 0.2], [0.8, 2.0, 0.8])]), "zero thickness");
    }
    #[test]
    fn self_intersection() {
        fails(&join(&[unit_box(), bx([0.5; 3], [1.5; 3])]), "passes through itself");
        fails(&join(&[unit_box(), unit_box()]), "duplicate");
        fails(&join(&[bx([0.0; 3], [3.0; 3]), bx([1.0; 3], [2.0; 3])]), "inside another solid");
        fails(&join(&[bx([0.0; 3], [2.0; 3]), bx([0.5, 1.0, 0.5], [1.5, 2.0, 1.5])]), "itself"); // flush tops
        // A vertex pushed through the far side keeps topology perfect.
        let mut m = unit_box(); m.pos[0] = [2.0, 2.0, 2.0]; fails(&m, "itself");
    }
    /// Crossings that happen exactly along existing edges, where no triangle pair crosses properly.
    #[test]
    fn crossing_along_edges() {
        let big = grid([0.0; 3], [4.0; 3], 4);
        clean(&big);
        for (a, b, n) in [([1.0, 1.0, 1.0], [3.0, 3.0, 5.0], 2), ([1.0, 1.0, 1.0], [2.0, 2.0, 6.0], 1), ([2.0, 1.0, -1.0], [3.0, 3.0, 5.0], 1)] {
            assert!(!check(&join(&[big.clone(), grid(a, b, n)])).errors.is_empty(), "{a:?} {b:?} {n}");
        }
        // A diamond bar whose side edges pass exactly through the corners of an octahedron's belt.
        let bar = Mesh {
            pos: [0.0, 2.0].iter().flat_map(|z| [[1.0, 0.0, *z], [0.0, 1.0, *z], [-1.0, 0.0, *z], [0.0, -1.0, *z]]).collect(),
            tri: vec![[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]],
        };
        let oct = Mesh {
            pos: vec![[1.0, 0.0, 1.0], [0.0, 1.0, 1.0], [-1.0, 0.0, 1.0], [0.0, -1.0, 1.0], [0.0, 0.0, 3.0], [0.0, 0.0, 0.5]],
            tri: vec![[0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4], [1, 0, 5], [2, 1, 5], [3, 2, 5], [0, 3, 5]],
        };
        clean(&bar);
        clean(&oct);
        assert!(!check(&join(&[bar, oct])).errors.is_empty());
    }
    /// A body resting on an edge that runs exactly through the middle of the other's largest face.
    #[test]
    fn contact_under_probe_point() {
        let slab = bx([0.0; 3], [3.0, 1.0, 3.0]);
        let wedge = |y: f32| Mesh { // its sharp edge passes through (1, 0, 1), the other end is at height y
            pos: [-1.0, 4.0].iter().flat_map(|z| [[1.0, 0.0, *z], [0.5, y, *z], [1.5, y, *z]]).collect(),
            tri: vec![[0, 1, 2], [3, 5, 4], [0, 3, 4], [0, 4, 1], [1, 4, 5], [1, 5, 2], [2, 5, 3], [2, 3, 0]],
        };
        let r = clean(&join(&[slab.clone(), flip(&wedge(-1.0))]));
        assert!(r.solids == 2 && r.voids == 0 && r.warnings.iter().any(|w| w.contains("touch along")), "{r:?}");
        // A round bar standing against a wall, where rounding puts the contact a hair behind the probe point.
        let bar = Manifold::cylinder_centered(2.5, 0.25, 0.25, 16, false).translate(v(0.25, 0.25, 0.5));
        let wall = Manifold::cube(v(1.25, 2.75, 2.0), false).translate(v(1.0, 0.0, 1.0));
        let cut = Manifold::cube(v(0.75, 1.5, 2.75), false).translate(v(0.5, -0.25, 0.5));
        assert_eq!(clean(&to_mesh(&bar.difference(&wall).union(&cut))).solids, 2);
        // The same edge on a wedge that runs up through the slab: its faces disagree, so still refused.
        let through = join(&[slab, wedge(2.0)]);
        fails(&through, "itself");
        let (g, o) = (Geo::new(&through), topo(&through));
        assert_eq!(around(&g, &o, 0, shells(&through, &g, &o)[0].big, tolerance(&g.bounds())), None);
        // Touching inside a sealed void: the void stays a void and the core a solid.
        let hollow = join(&[bx([-3.0, -5.0, -3.0], [6.0; 3]), flip(&bx([-2.0, -4.0, -2.0], [5.0; 3])), bx([0.0; 3], [3.0, 1.0, 3.0]), flip(&wedge(-1.0))]);
        let r = clean(&hollow);
        assert_eq!((r.solids, r.voids), (3, 1));
        // A solid resting that way inside another solid is still refused.
        fails(&join(&[bx([-3.0, -5.0, -3.0], [6.0; 3]), bx([0.0; 3], [3.0, 1.0, 3.0]), flip(&wedge(-1.0))]), "itself");
    }
    #[test]
    fn holes_voids_solids() {
        let cube = Manifold::cube(v(4.0, 4.0, 4.0), true);
        let drill = |x: f64| Manifold::cylinder_centered(9.0, 0.4, 0.4, 24, true).translate(v(x, 0.0, 0.0));
        let r = clean(&to_mesh(&cube.difference(&drill(1.0))));
        assert_eq!((r.holes, r.solids, r.voids), (Some(1), 1, 0));
        assert_eq!(clean(&to_mesh(&cube.difference(&drill(1.0)).difference(&drill(-1.0)))).holes, Some(2));
        let hollow = to_mesh(&cube.difference(&Manifold::sphere(1.0, 24)));
        let r = clean(&hollow);
        assert_eq!((r.holes, r.solids, r.voids), (Some(0), 1, 1));
        assert!(r.warnings.iter().any(|w| w.contains("void")));
        // A ball rattling in the void is a second solid.
        let r = clean(&join(&[hollow.clone(), to_mesh(&Manifold::sphere(0.5, 16))]));
        assert_eq!((r.solids, r.voids), (2, 1));
        // Inside-out as a whole: an error, and fix turns it back including the void.
        fails(&flip(&hollow), "inside-out");
        let (m, log) = fix(&flip(&hollow), MAX_TRIS).unwrap();
        assert_eq!((check(&m[0]).voids, log.len()), (1, 1), "{log:?}");
    }
    #[test]
    fn walls_sizes_crumbs() {
        let thin = |r: &Report| r.warnings.iter().any(|w| w.contains("thinnest"));
        let r = clean(&bx([0.0; 3], [2.0, 0.03, 2.0]));
        assert!((r.thinnest - 0.03).abs() < 1e-5 && thin(&r));
        assert!(clean(&bx([0.0; 3], [2.0, 0.05, 2.0])).warnings.is_empty());
        // Thin tube wall, both coarsely and finely faceted.
        for n in [12, 64] {
            let m = Manifold::cylinder(2.0, 1.0, 1.0, n).difference(&Manifold::cylinder_centered(9.0, 0.97, 0.97, n, true));
            let r = clean(&to_mesh(&m));
            assert!(r.thinnest < 0.031 && r.thinnest > 0.02, "{}", r.thinnest);
        }
        // A thin plate stays visible to the sampler next to a heavily tessellated ball.
        let m = Manifold::sphere(1.0, 96).union(&Manifold::cube(v(8.0, 0.04, 8.0), true));
        assert!((clean(&to_mesh(&m)).thinnest - 0.04).abs() < 1e-3);
        // Tips are not walls.
        for (h, r1, n) in [(3.0, 0.5, 32), (1.0, 1.0, 8), (4.0, 0.3, 64)] {
            let r = clean(&to_mesh(&Manifold::cylinder(h, r1, 0.0, n)));
            assert!(!thin(&r), "{h} {:?}", r.warnings);
        }
        let wedge = Manifold::cube(v(2.0, 2.0, 2.0), false).rotate(0.0, 0.0, 20.0).trim_by_plane(v(0.0, -1.0, 0.0), -0.5);
        for m in [wedge.clone(), wedge.refine(24)] { let r = clean(&to_mesh(&m)); assert!(!thin(&r), "{:?}", r.warnings); }
        assert!(clean(&join(&[unit_box(), bx([3.0; 3], [3.01; 3])])).warnings.iter().any(|w| w.contains("crumb")));
        assert!(clean(&bx([0.0; 3], [3000.0, 1.0, 1.0])).warnings.iter().any(|w| w.contains("2048")));
        assert!(clean(&bx([0.0; 3], [1.0, 0.04, 1.0])).warnings.iter().any(|w| w.contains("start at 0.05")));
        let mut m = unit_box(); m.tri.push([0, 0, 1]);
        assert!(clean(&m).warnings.iter().any(|w| w.contains("sliver")));
    }
    #[test]
    fn too_many_triangles_and_stray() {
        fails(&to_mesh(&Manifold::sphere(3.0, 256)), "Roblox takes 20,000");
        let mut m = to_mesh(&Manifold::sphere(1.0, 32));
        m.pos[10] = m.pos[10].map(|c| c * 500.0);
        fails(&m, "displaced");
    }

    #[test]
    fn fuzz_booleans_clean_and_damage_caught() {
        let cases: Vec<u64> = (0..if cfg!(debug_assertions) { 250 } else { 4000 }).collect();
        // Every case has its own seed, so all cores can share the work and one case can be run alone.
        let got = crate::app::parallel(&cases, |&case| {
            let mut rng = Rng((case + 1).wrapping_mul(0x9E3779B97F4A7C15));
            let mut m = blob(&mut rng);
            for _ in 0..1 + rng.n(4) {
                let b = blob(&mut rng);
                m = match rng.n(5) { 0 => m.intersection(&b), 1 | 2 => m.union(&b), _ => m.difference(&b) };
            }
            let m = to_mesh(&m);
            if m.tri.len() < 8 { return None; }
            let mut unfixed = false;
            let r = check(&m);
            assert!(r.errors.is_empty(), "case {case}: {:?}", r.errors);
            assert_eq!(fix(&m, MAX_TRIS).unwrap(), (vec![m.clone()], vec![]));
            let t = rng.n(m.tri.len());
            let mut x = m.clone(); x.tri.remove(t);
            assert!(!check(&x).errors.is_empty(), "case {case}: missing triangle passed");
            match fix(&x, MAX_TRIS) {
                Ok((f, _)) => {
                    let q = check(&f[0]);
                    assert_eq!((q.holes, q.solids, q.voids), (r.holes, r.solids, r.voids), "case {case}");
                    assert!((q.volume / r.volume - 1.0).abs() < 1e-6, "case {case}");
                }
                Err(_) => unfixed = true,
            }
            let mut x = m.clone(); x.tri[t].swap(1, 2);
            assert!(!check(&x).errors.is_empty(), "case {case}: flipped triangle passed");
            let mut x = m.clone(); x.tri.push(x.tri[t]);
            assert!(!check(&x).errors.is_empty(), "case {case}: duplicate passed");
            let mut x = m.clone();
            x.pos[m.tri[t][0] as usize] = [500.0, 300.0 * (rng.f() as f32 - 0.5), 700.0];
            assert!(!check(&x).errors.is_empty(), "case {case}: displaced vertex passed");
            Some(unfixed)
        });
        let (done, unfixed) = (got.iter().flatten().count(), got.iter().flatten().filter(|u| **u).count());
        println!("{done} booleans, {unfixed} single-triangle gaps not repairable");
        assert!(unfixed * 20 < done);
    }

    /// Everything on a 0.25 stud grid, the way props are really built: flush faces, shared edges, exact contacts.
    #[test]
    fn fuzz_aligned() {
        let snap = |r: &mut Rng| {
            let mut q = |a: f64, b: f64| (r.r(a, b) * 4.0).round() / 4.0;
            let (size, pos, kind) = ([q(0.25, 3.0), q(0.25, 3.0), q(0.25, 3.0)], v(q(-1.0, 1.0), q(-1.0, 1.0), q(-1.0, 1.0)), q(0.0, 1.0));
            let m = if kind > 0.6 { Manifold::cylinder_centered(size[0], size[1] * 0.5, size[1] * 0.5, 16, false) }
                else if kind > 0.4 { Manifold::cube(v(size[0], size[0], size[1]), true).rotate(0.0, 0.0, 45.0) }
                else { Manifold::cube(v(size[0], size[1], size[2]), false) };
            m.translate(pos)
        };
        let mut rng = Rng(0xD1B54A32D192ED03);
        // Every case takes 21 numbers, so where each one starts is known up front and all cores can share the work.
        let cases: Vec<(usize, u64)> = (0..if cfg!(debug_assertions) { 300 } else { 5000 })
            .map(|i| { let at = rng.0; for _ in 0..21 { rng.f(); } (i, at) }).collect();
        let got = crate::app::parallel(&cases, |&(case, at)| {
            let mut rng = Rng(at);
            let (mut touching, mut cracks, mut passed, mut caught) = (0, 0, 0, 0);
            let (a, b, c) = (snap(&mut rng), snap(&mut rng), snap(&mut rng));
            let m = to_mesh(&if case % 2 == 0 { a.union(&b).difference(&c) } else { a.difference(&b).union(&c) });
            if m.tri.is_empty() { return [0; 4]; }
            let r = check(&m);
            // Results may meet along an edge, and rotated flush faces miss each other by a rounding
            // error, which leaves a real zero-width crack. Nothing else may be wrong.
            let crack = r.errors.iter().any(|e| e.contains("zero thickness"));
            assert!(r.errors.iter().all(|e| e.contains("touch along") || e.contains("zero thickness")), "case {case}: {:?}", r.errors);
            if crack {
                cracks += 1;
                println!("case {case}: {:?} -> {:?}", r.errors, fix(&m, MAX_TRIS).map(|f| (check(&f.0[0]).volume / r.volume, f.1)));
            }
            touching += !r.errors.is_empty() as usize;
            // Two solids thrown together without a union must be refused whenever they share space.
            let both = join(&[to_mesh(&a), to_mesh(&b)]);
            let shared = a.intersection(&b).volume();
            let r = check(&both);
            if shared > 1e-4 { assert!(!r.errors.is_empty(), "case {case}: overlap of {shared} passed"); caught += 1; }
            else if r.errors.is_empty() { passed += 1; }
            [touching, cracks, passed, caught]
        });
        let [touching, cracks, passed, caught] = got.iter().fold([0; 4], |s, g| std::array::from_fn(|k| s[k] + g[k]));
        println!("{touching} touching results, {caught} overlaps refused, {passed} separate pairs passed");
        assert!(passed > 100 && caught > 100 && cracks * 100 < passed);
    }

    #[test]
    fn fix_repairs() {
        let b = unit_box();
        assert_eq!(fix(&b, MAX_TRIS).unwrap(), (vec![b.clone()], vec![]));
        let ok = |m: &Mesh, word: &str| {
            let (f, log) = fix(m, MAX_TRIS).unwrap();
            assert!(log.iter().any(|l| l.contains(word)), "{log:?}");
            clean(&f[0])
        };
        let mut m = b.clone(); m.tri.remove(3); assert_eq!(ok(&m, "capped").volume, 1.0);
        let mut m = b.clone(); m.tri[3].swap(0, 1); ok(&m, "flipped 1 triangle");
        let mut m = b.clone(); m.tri.push(m.tri[3]); ok(&m, "dropped 1 duplicate");
        ok(&flip(&b), "right side out");
        assert!((ok(&join(&[b.clone(), bx([0.5; 3], [1.5; 3])]), "rebuilt").volume - 1.875).abs() < 1e-6);
        assert!((ok(&join(&[bx([0.0; 3], [3.0; 3]), bx([1.0; 3], [2.0; 3])]), "rebuilt").volume - 27.0).abs() < 1e-5);
        // A small flat gap in a finely meshed side.
        let mut m = grid([0.0; 3], [4.0; 3], 8);
        let hub = m.tri.iter().flatten().copied().find(|i| { let p = m.pos[*i as usize]; p[2] == 0.0 && p[0] == 2.0 && p[1] == 1.0 }).unwrap();
        m.tri.retain(|t| !t.contains(&hub));
        assert!((ok(&m, "capped flat opening with 6").volume - 64.0).abs() < 1e-6);
        // Not guessable: a missing side, a bent opening, a flat sheet, bodies touching along an edge.
        let mut m = b.clone(); m.tri.drain(0..2);
        assert!(fix(&m, MAX_TRIS).unwrap_err().contains("open side"));
        let mut m = grid([0.0; 3], [4.0; 3], 4);
        let rim = m.pos.iter().position(|p| *p == [2.0, 0.0, 0.0]).unwrap() as u32;
        m.tri.retain(|t| !t.contains(&rim));
        assert!(fix(&m, MAX_TRIS).unwrap_err().contains("not flat"));
        assert!(fix(&bx([0.0; 3], [1.0, 0.0, 1.0]), MAX_TRIS).is_err());
        assert!(fix(&join(&[b.clone(), bx([1.0, 1.0, 0.0], [2.0, 2.0, 1.0])]), MAX_TRIS).is_err());
    }
    #[test]
    fn fix_reduces_or_splits() {
        let big = to_mesh(&Manifold::sphere(3.0, 256).difference(&Manifold::cylinder_centered(9.0, 0.5, 0.5, 64, true)));
        assert!(big.tri.len() > MAX_TRIS);
        let go = |m: &Mesh, max: usize| {
            let t = std::time::Instant::now();
            let r = fix(m, max);
            match &r { Ok(r) => println!("{:?} {:?}", t.elapsed(), r.1), Err(e) => println!("{:?} Err {e}", t.elapsed()) }
            r
        };
        // Many separate balls cannot be simplified away: must split.
        let ball = Manifold::sphere(0.4, 16);
        let row: Vec<Manifold> = (0..400).map(|i| ball.translate(v((i % 20) as f64, (i / 20) as f64, 0.0))).collect();
        let many = to_mesh(&Manifold::compose(&row));
        assert!(many.tri.len() > MAX_TRIS, "{}", many.tri.len());
        let mut all = crate::app::parallel(&[(&many, MAX_TRIS), (&many, 1500), (&big, MAX_TRIS), (&big, 2000), (&big, 40)], |(m, max)| go(m, *max)).into_iter();
        let mut next = || all.next().unwrap();
        let (split, few) = (next(), next());
        let (f, log) = next().unwrap();
        assert!(f.len() == 1 && f[0].tri.len() <= MAX_TRIS && log[0].starts_with("reduced"));
        assert_eq!(clean(&f[0]).holes, Some(1));
        let (f, _) = next().unwrap();
        assert!(f.len() == 1 && f[0].tri.len() <= 2000);
        let (f, log) = next().unwrap();
        assert!(f.len() == 1 && log[0].contains("tris=40 not reached") && f[0].tri.len() < 2000);
        assert!(few.unwrap_err().contains("drop tris="));
        let (out, log) = split.unwrap();
        assert!(log[0].starts_with("split 51,200"));
        let vol: f64 = crate::app::parallel(&out, |m| clean(m).volume).iter().sum();
        assert!(out.len() > 1 && (vol / check(&many).volume - 1.0).abs() < 1e-3);
    }

    #[test]
    fn related_with_a_memory() {
        let (seen, mut r, mut loose) = (Seen::default(), Rng(77), 0);
        for _ in 0..200 {
            let mut at = |w: f32| { let p = [0; 3].map(|_| r.n(12) as f32 * 0.5); bx(p, p.map(|c| c + w)) };
            let s = [part("A", bx([0.0; 3], [6.0, 1.0, 6.0])), part("B", join(&[at(1.0), at(0.25)])), part("C", join(&[at(0.5), at(0.25)])), part("D", at(1.0))];
            let text = |f: &[Fault]| f.iter().map(|f| format!("{} {}", f.n, f.text("", "", None))).collect::<Vec<_>>();
            let (a, b) = (related(&s, true, &seen), related(&s, true, &Seen::default()));
            assert_eq!(text(&a.0), text(&b.0));
            assert_eq!(a.1.len(), b.1.len());
            loose += a.0.iter().filter(|f| matches!(f.kind, Kind::Piece(..))).count();
        }
        assert!(loose > 20, "{loose}");
    }
    #[test]
    fn relations_floating() {
        let (base, lid) = (bx([0.0; 3], [2.0, 1.0, 2.0]), bx([0.0, 1.0, 0.0], [2.0, 1.2, 2.0]));
        let s = [part("Base", base.clone()), part("Lid", lid), part("Handle", bx([0.8, 1.32, 0.8], [1.2, 1.5, 1.2]))];
        let r = relations(&s);
        assert_eq!(r.len(), 1, "{r:?}");
        assert!(r[0].starts_with("Handle floats: 0.12 studs above Lid") && r[0].contains("(0, -0.12, 0)"), "{r:?}");
        assert!(relations(&s[..2]).is_empty() && relations(&s[2..]).is_empty() && relations(&[]).is_empty());
        // Things standing apart on the same ground are a layout, not a mistake.
        assert!(relations(&[part("A", base.clone()), part("B", bx([5.0, 0.0, 0.0], [6.0, 3.0, 1.0]))]).is_empty());
        // Chained contact counts; a floating pair is reported once.
        let r = relations(&[part("A", base), part("B", bx([3.0, 2.0, 0.0], [4.0, 3.0, 1.0])), part("C", bx([4.0, 2.0, 0.0], [5.0, 3.0, 1.0]))]);
        assert!(r.len() == 1 && r[0].starts_with("B (with 1 part attached) floats"), "{r:?}");
    }
    #[test]
    fn relations_fighting_buried_names() {
        let a = bx([0.0; 3], [2.0; 3]);
        let with = |name: &str, m: Mesh| relations(&[part("A", a.clone()), part(name, m)]);
        let r = with("Badge", bx([0.5, 0.5, 1.0], [1.5, 1.5, 2.0]));
        assert!(r.len() == 1 && r[0].contains("A and Badge") && r[0].contains("+Z faces at z = 2") && r[0].contains("over 1 square"), "{r:?}");
        assert!(with("Badge", bx([0.5, 0.5, 1.0], [1.5, 1.5, 2.02])).is_empty());
        assert!(with("Lid", bx([0.0, 2.0, 0.0], [2.0, 3.0, 2.0])).is_empty());
        let r = with("Core", bx([0.5; 3], [1.5; 3]));
        assert!(r.len() == 1 && r[0].starts_with("Core is buried inside A"), "{r:?}");
        let mut glass = part("A", a.clone()); glass.alpha = 0.5;
        assert!(relations(&[glass, part("Core", bx([0.5; 3], [1.5; 3]))]).is_empty());
        assert!(with("A", bx([2.0, 0.0, 0.0], [3.0, 1.0, 1.0])).iter().any(|w| w.contains("2 parts are named \"A\"")));
    }

    #[test]
    fn timing() {
        let ball = to_mesh(&Manifold::sphere(3.0, 196).difference(&Manifold::cylinder_centered(9.0, 0.5, 0.5, 64, true)));
        let best = |f: &dyn Fn()| (0..2).map(|_| { let t = std::time::Instant::now(); f(); t.elapsed() }).min().unwrap();
        println!("check {} tris: {:?}", ball.tri.len(), best(&|| { clean(&ball); }));
        let (g, o) = (Geo::new(&ball), topo(&ball));
        println!("  weld {:?} tree {:?} topo {:?} crossings {:?} thinnest {:?}", best(&|| { ball.weld(); }), best(&|| { Geo::new(&ball); }),
            best(&|| { topo(&ball); }), best(&|| { crossings(&g, &o, true, 1e-6); }), best(&|| { thinnest(&g, 1e-6); }));
        let flat = grid([0.0; 3], [5.0; 3], 40);
        println!("check flat {} tris: {:?}", flat.tri.len(), best(&|| { clean(&flat); }));
        let s = Manifold::sphere(0.6, 32);
        let parts: Vec<Part> = (0..100).map(|i| part(&format!("P{i}"), to_mesh(&s.translate(v((i % 10) as f64, (i / 10) as f64, 0.0))))).collect();
        println!("relations {} parts {} tris: {:?}", parts.len(), parts.iter().map(|p| p.mesh.tri.len()).sum::<usize>(), best(&|| { relations(&parts); }));
    }
}
// x
// x

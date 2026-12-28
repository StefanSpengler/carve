//! Soft shading baked into the model: corners, undersides and contact points get darker.
//!
//! Roblox has no ambient occlusion of its own for meshes, but it multiplies a MeshPart's color by its
//! vertex colors. So every (point, normal) gets one grey value, found by casting rays at all parts and
//! the floor. Big flat faces have too few points to show a gradient; edges are split where one is needed.

use crate::app::parallel;
use crate::check::check;
use carve_hot::{Bundle, Rays, W};
use crate::mesh::{add, cross, dot, mul, norm, sub, Mesh, Part, Scene, V3};
use crate::mesh::Map as HashMap;
use crate::cache::{of_mesh, of_spot, Shade};
use std::sync::Mutex;

/// How much to bake into one part, and the most triangles it may end up with.
#[derive(Clone, Copy)]
pub struct Plan { pub strength: f32, pub max_tris: usize }

/// Rays per spot, and for the corners of tiny triangles.
const RAYS: usize = 32;
/// Split an edge when a straight blend along it is off by more than this,
const ERROR: f32 = 0.035;
/// and by more than this once weighed by the size of the triangle: a small error on a small face shows nowhere.
const VISIBLE: f32 = 0.015;
/// Shortest edge worth halving, and the size of a tiny triangle, both as a share of the reach of the shading.
const LEAST: f32 = 0.06;
const TINY: f32 = 0.03;
const ROUNDS: u32 = 7;
/// Marks a spot nobody can see: it lies inside another solid.
const HIDDEN: f32 = -1.0;

type Key = [i32; 6];
struct Spot { p: V3, n: V3, inward: V3, few: bool }

struct Light { geo: Rays, floor: f32, reach: f32, rays: Vec<[V3; W]>, few: Vec<[V3; W]> }

impl Light {
    fn new(scene: &Scene) -> Light {
        let (lo, hi) = scene.bounds();
        let d = sub(hi, lo);
        // Even spread of directions, denser towards the normal (z), as light counts more from there.
        let spread = |n: usize| (0..n).map(|i| {
            let (a, r2) = (i as f32 * 2.399_963, (i as f32 + 0.5) / n as f32);
            [r2.sqrt() * a.cos(), r2.sqrt() * a.sin(), (1.0 - r2).sqrt()]
        }).collect::<Vec<V3>>();
        let mut rays = spread(RAYS);
        // Rays that travel together are traced together: a middle and a ring, each cut like a cake.
        let (middle, ring) = rays.split_at_mut(RAYS / 3 / W * W);
        for part in [middle, ring] { part.sort_by(|a, b| a[1].atan2(a[0]).total_cmp(&b[1].atan2(b[0]))); }
        let bundles = |r: Vec<V3>| r.chunks_exact(W).map(|c| c.try_into().unwrap()).collect();
        let tris = scene.parts.iter().filter(|p| p.alpha >= 1.0).flat_map(|p| (0..p.mesh.tri.len()).map(|t| p.mesh.corners(t))).collect();
        Light { geo: Rays::new(tris), floor: lo[1], reach: (dot(d, d).sqrt() * 0.25).max(1e-3), rays: bundles(rays), few: bundles(spread(W)) }
    }

    fn key(&self, p: V3, n: V3) -> Key {
        let g = self.reach * 1e-4;
        let q = |v: f32, s: f32| (v / s).round() as i32;
        [q(p[0], g), q(p[1], g), q(p[2], g), q(n[0], 0.01), q(n[1], 0.01), q(n[2], 0.01)]
    }

    /// 0 = open, 1 = fully enclosed, HIDDEN = under another surface. Hits count less the farther they are.
    fn covered(&self, s: &Spot) -> f32 {
        let (mut sum, mut inside, mut n) = (0.0, 0, 0);
        for (mut b, _) in self.bundles(s) {
            self.geo.trace(&mut b);
            n += W;
            sum += b.far().iter().map(|f| 1.0 - f / self.reach).sum::<f32>();
            inside += b.inside().iter().filter(|x| **x).count();
            if inside * 4 > n { return HIDDEN; }
        }
        sum / n as f32
    }
    /// Does any ray of this spot meet `these`?
    fn touches(&self, s: &Spot, these: &Rays) -> bool {
        self.bundles(s).any(|(mut b, far)| { these.trace(&mut b); b.far() != far })
    }
    fn bundles<'a>(&'a self, s: &Spot) -> impl Iterator<Item = (Bundle, [f32; W])> + 'a {
        let n = s.n;
        // A point on an edge lies exactly on the neighbouring surface: step off it, into its own face.
        let o = add(add(s.p, mul(n, self.reach * 1e-3)), mul(s.inward, self.reach * 2e-3));
        let side = norm(cross(if n[1].abs() < 0.9 { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] }, n));
        let up = cross(n, side);
        (if s.few { &self.few } else { &self.rays }).iter().map(move |rays| {
            let dir = rays.map(|r| add(add(mul(side, r[0]), mul(up, r[1])), mul(n, r[2])));
            let far = dir.map(|d| if d[1] < -1e-4 { self.reach.min(((self.floor - o[1]) / d[1]).max(0.0)) } else { self.reach });
            (Bundle::new(o, &dir, far), far)
        })
    }
}

fn mid(a: V3, b: V3, f: f32) -> V3 { [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * f) }

#[derive(Default)]
struct Cache(HashMap<Key, f32>);
impl Cache {
    /// The spots that still have to be traced, each once.
    fn missing(&self, l: &Light, spots: impl Iterator<Item = Spot>) -> Vec<(Key, Spot)> {
        let mut new: HashMap<Key, u32> = HashMap::default();
        let mut out: Vec<(Key, Spot)> = vec![];
        for s in spots {
            let k = l.key(s.p, s.n);
            if self.0.contains_key(&k) { continue; }
            match new.entry(k) {
                std::collections::hash_map::Entry::Occupied(e) => out[*e.get() as usize].1.few &= s.few,
                std::collections::hash_map::Entry::Vacant(e) => { e.insert(out.len() as u32); out.push((k, s)); }
            }
        }
        out
    }
    fn get(&self, l: &Light, p: V3, n: V3) -> f32 { self.0.get(&l.key(p, n)).copied().unwrap_or(0.0) }
}

/// Points on triangle t where the blend is tested: along each edge, then the middle.
const TESTS: [(usize, f32); 9] = [(0, 0.25), (0, 0.5), (0, 0.75), (1, 0.25), (1, 0.5), (1, 0.75), (2, 0.25), (2, 0.5), (2, 0.75)];

/// One part on its way to being shaded.
struct Job<'a> { part: &'a Part, plan: Plan, m: Mesh, ns: Vec<[V3; 3]>, cache: Cache, ask: Vec<(Key, Spot)>, visible: f32, rounds: u32, fresh: Vec<u32> }

impl Job<'_> {
    fn max(&self) -> usize { self.plan.max_tris.min(self.part.mesh.tri.len() * 2 + 600) }
    fn open(&self) -> bool { self.rounds < ROUNDS && self.m.tri.len() + 2 <= self.max() }

    fn start(&mut self, l: &Light) {
        self.ns = self.m.corner_normals(self.part.crease);
        self.fresh = (0..self.m.tri.len() as u32).collect();
        self.next(l);
    }
    fn next(&mut self, l: &Light) {
        let (m, ns, open) = (&self.m, &self.ns, self.open());
        let all = self.fresh.iter().flat_map(|&t| corners(l, m, ns, t as usize)).chain(self.fresh.iter().filter(|_| open).flat_map(|&t| tests(l, m, ns, t as usize)).map(|x| x.1));
        self.ask = self.cache.missing(l, all);
    }
    /// All asked spots are known: split where needed, or finish. True when there is more to ask.
    fn step(&mut self, l: &Light) -> bool {
        if self.open() {
            self.rounds += 1;
            let (marks, hit) = wanted(l, &self.cache, &self.m, &self.ns, self.plan.strength, self.max(), self.visible, &self.fresh);
            if !marks.is_empty() {
                (self.m, self.ns, self.fresh) = split(&self.m, &self.ns, &marks, &hit);
                self.next(l);
                return true;
            }
        }
        // Splitting keeps the surface, but rounding could fold a needle-thin triangle. Then keep the original.
        if self.m.tri.len() > self.part.mesh.tri.len() && !check(&self.m).errors.is_empty() {
            self.m = self.part.mesh.clone();
            self.ns = self.m.corner_normals(self.part.crease);
        }
        false
    }
}

/// Give every part with strength > 0 its grey values, adding triangles where the shading needs them.
pub fn bake(scene: &mut Scene, plans: &[Plan]) { bake_with(scene, plans, usize::MAX, &mut Shade::default()) }

/// The same, reusing what the last build found out where no ray can tell the difference. When the whole scene would get
/// more than `budget` triangles, only the most visible splits are made.
pub fn bake_with(scene: &mut Scene, plans: &[Plan], budget: usize, last: &mut Shade) {
    for p in &mut scene.parts { p.shade.clear(); }
    if plans.iter().all(|p| p.strength <= 0.0) || scene.parts.iter().all(|p| p.mesh.tri.is_empty()) { return; }
    // The shapes, which of them stop light, and what is asked for each: the same again means the same result.
    let mut h = crate::cache::Hash::new();
    for (p, plan) in scene.parts.iter().zip(plans) {
        h.bytes(&of_mesh(&p.mesh).to_le_bytes());
        for v in [(p.alpha >= 1.0) as u32, p.crease.to_bits(), plan.strength.to_bits(), plan.max_tris as u32] { h.u(v as u64); }
    }
    h.u(budget as u64);
    let sig = h.done();
    if last.sig == sig && last.out.len() == scene.parts.len() {
        for (p, (m, s)) in scene.parts.iter_mut().zip(&last.out) { (p.mesh, p.shade) = (m.clone(), s.clone()); }
        return;
    }
    let light = Light::new(scene);
    // A ray that meets nothing that came or went ends where it did last time.
    let opaque: Vec<Mesh> = scene.parts.iter().filter(|p| p.alpha >= 1.0).map(|p| p.mesh.clone()).collect();
    let usable = last.reach.to_bits() == light.reach.to_bits() && last.floor.to_bits() == light.floor.to_bits();
    let (mut moved, mut old) = (vec![], HashMap::<u64, f32>::default());
    if usable {
        let (now, then): (Vec<u128>, Vec<u128>) = (opaque.iter().map(of_mesh).collect(), last.opaque.iter().map(of_mesh).collect());
        moved = opaque.iter().zip(&now).filter(|x| !then.contains(x.1)).chain(last.opaque.iter().zip(&then).filter(|x| !now.contains(x.1)))
            .flat_map(|(m, _)| (0..m.tri.len()).map(|t| m.corners(t))).collect();
        old = last.spots.iter().copied().collect();
    }
    let moved = Rays::new(moved);
    let value = |s: &Spot| -> (u64, f32) {
        let k = of_spot(s.p, s.n, s.inward, s.few);
        match old.get(&k) { Some(v) if !light.touches(s, &moved) => (k, *v), _ => (k, light.covered(s)) }
    };
    let mut spots: Vec<(u64, f32)> = vec![];
    let bare: usize = scene.parts.iter().map(|p| p.mesh.tri.len()).sum();
    // None as soon as it goes over the budget.
    let mut run = |visible: f32| -> Option<Vec<(usize, Mesh, Vec<[f32; 3]>)>> {
    let known: HashMap<u64, f32> = spots.iter().copied().collect();
    let jobs: Vec<(usize, Mutex<Job>)> = scene.parts.iter().zip(plans).enumerate().filter(|(_, (p, plan))| plan.strength > 0.0 && !p.mesh.tri.is_empty())
        .map(|(i, (part, plan))| (i, Mutex::new(Job { part, plan: *plan, m: part.mesh.clone(), ns: vec![], cache: Cache::default(), ask: vec![], visible, rounds: 0, fresh: vec![] }))).collect();
    let mut busy: Vec<&Mutex<Job>> = jobs.iter().map(|j| &j.1).collect();
    parallel(&busy, |j| j.lock().unwrap().start(&light));
    // All parts go round together, so the rays of one round are one big parallel job.
    while !busy.is_empty() {
        let ask: Vec<(usize, Key, Spot)> = busy.iter().enumerate()
            .flat_map(|(i, j)| std::mem::take(&mut j.lock().unwrap().ask).into_iter().map(move |(k, s)| (i, k, s))).collect();
        for ((i, k, _), v) in ask.iter().zip(parallel(&ask, |a| known.get(&of_spot(a.2.p, a.2.n, a.2.inward, a.2.few)).map_or_else(|| (value(&a.2), true), |v| ((0, *v), false)))) { let (v, new) = v; if new { spots.push(v); } busy[*i].lock().unwrap().cache.0.insert(*k, v.1); }
        let mut more = parallel(&busy, |j| j.lock().unwrap().step(&light)).into_iter();
        busy.retain(|_| more.next().unwrap());
        if visible.is_finite() && bare + jobs.iter().map(|(i, j)| j.lock().unwrap().m.tri.len() - scene.parts[*i].mesh.tri.len()).sum::<usize>() > budget { return None; }
    }
    Some(jobs.into_iter().map(|(i, j)| {
        let j = j.into_inner().unwrap();
        let all: Vec<u32> = (0..j.m.tri.len() as u32).collect();
        let shade = settle(&light, &j.cache, &j.m, &j.ns, &all).iter().map(|v| v.map(|v| 1.0 - j.plan.strength * v)).collect();
        (i, j.m, shade)
    }).collect())
    };
    let mut done = if bare < budget { run(VISIBLE) } else { None };
    if done.is_none() {
        // The mildest limit on what counts as visible that keeps the budget; every spot is traced only once.
        let (mut a, mut b) = (0.0, 8.0);
        for _ in 0..if bare < budget { 7 } else { 0 } {
            let x: f32 = (a + b) / 2.0;
            match run(VISIBLE * x.exp2()) { Some(d) => { done = Some(d); b = x; } None => a = x }
        }
    }
    let done = done.unwrap_or_else(|| run(f32::INFINITY).unwrap());
    for (i, m, shade) in done { (scene.parts[i].mesh, scene.parts[i].shade) = (m, shade); }
    *last = Shade { sig, reach: light.reach, floor: light.floor, opaque, out: scene.parts.iter().map(|p| (p.mesh.clone(), p.shade.clone())).collect(), spots };
}

fn corners(l: &Light, m: &Mesh, ns: &[[V3; 3]], t: usize) -> [Spot; 3] {
    let (c, n) = (m.corners(t), ns[t]);
    let g = mul(add(add(c[0], c[1]), c[2]), 1.0 / 3.0);
    let few = { let n = m.face_normal(t); dot(n, n).sqrt() * 0.5 < (l.reach * TINY).powi(2) };
    [0, 1, 2].map(|k| Spot { p: c[k], n: n[k], inward: norm(sub(g, c[k])), few })
}

type Edge = (u32, u32);
fn edge(t: &[u32; 3], k: usize) -> Edge { let (a, b) = (t[k], t[(k + 1) % 3]); (a.min(b), a.max(b)) }

/// Which edge of a triangle is the longest.
fn longest(m: &Mesh, t: usize) -> usize {
    (0..3).max_by(|&a, &b| len(m, t, a).total_cmp(&len(m, t, b)).then(edge(&m.tri[t], a).cmp(&edge(&m.tri[t], b)))).unwrap()
}
fn len(m: &Mesh, t: usize, k: usize) -> f32 { let c = m.corners(t); let d = sub(c[(k + 1) % 3], c[k]); dot(d, d).sqrt() }

/// Where the blend over triangle t is tested: the edge to split if it is off, the spot, the corner weights.
fn tests(l: &Light, m: &Mesh, ns: &[[V3; 3]], t: usize) -> impl Iterator<Item = (usize, Spot, [f32; 3])> {
    let least = l.reach * LEAST;
    let (c, n, long) = (m.corners(t), ns[t], longest(m, t));
    let g = mul(add(add(c[0], c[1]), c[2]), 1.0 / 3.0);
    let fine = { let n = m.face_normal(t); dot(n, n).sqrt() * 0.5 > (l.reach * VISIBLE * 2.0).powi(2) };
    let size = [0, 1, 2].map(|k| if fine { len(m, t, k) } else { 0.0 });
    let edges = TESTS.into_iter().filter(move |(k, _)| size[*k] >= 2.0 * least).map(move |(k, f)| {
        let j = (k + 1) % 3;
        let p = mid(c[k], c[j], f);
        let mut w = [0.0; 3];
        (w[k], w[j]) = (1.0 - f, f);
        (k, Spot { p, n: norm(mid(n[k], n[j], f)), inward: norm(sub(g, p)), few: false }, w)
    });
    edges.chain((size[long] > 4.0 * least).then(|| (long, Spot { p: g, n: norm(add(add(n[0], n[1]), n[2])), inward: [0.0; 3], few: false }, [1.0 / 3.0; 3])))
}

/// Darkness of every corner. A hidden corner takes the value that suits the visible spots around it best,
/// as a blend towards its own black would smear dirt over what can be seen.
fn settle(l: &Light, cache: &Cache, m: &Mesh, ns: &[[V3; 3]], list: &[u32]) -> Vec<[f32; 3]> {
    let mut at: Vec<[f32; 3]> = list.iter().map(|&t| { let t = t as usize; let c = m.corners(t); [0, 1, 2].map(|k| cache.get(l, c[k], ns[t][k])) }).collect();
    let mut fit: HashMap<Key, (f32, f32)> = HashMap::default();
    for (q, &t) in list.iter().enumerate() {
        let (t, at) = (t as usize, &at[q]);
        if at.iter().all(|v| *v >= 0.0) { continue; }
        let c = m.corners(t);
        for (_, s, w) in tests(l, m, ns, t) {
            let v = cache.get(l, s.p, s.n);
            let h: f32 = (0..3).filter(|&i| at[i] < 0.0).map(|i| w[i]).sum();
            if v < 0.0 || h <= 0.0 { continue; }
            let x = (v - (0..3).filter(|&i| at[i] >= 0.0).map(|i| w[i] * at[i]).sum::<f32>()) / h;
            for i in 0..3 { if at[i] < 0.0 && w[i] > 0.0 { let f = fit.entry(l.key(c[i], ns[t][i])).or_default(); f.0 += x * w[i] * w[i]; f.1 += w[i] * w[i]; } }
        }
    }
    for (q, &t) in list.iter().enumerate() {
        let (t, at) = (t as usize, &mut at[q]);
        if at.iter().all(|v| *v >= 0.0) { continue; }
        let c = m.corners(t);
        let known: Vec<f32> = at.iter().copied().filter(|v| *v >= 0.0).collect();
        let rest = if known.is_empty() { 0.5 } else { known.iter().sum::<f32>() / known.len() as f32 };
        for i in 0..3 { if at[i] < 0.0 { at[i] = fit.get(&l.key(c[i], ns[t][i])).map_or(rest, |f| (f.0 / f.1).clamp(0.0, 1.0)); } }
    }
    at
}

/// Edges to split, worst first, each with the longest edges of its triangles so none turn into needles.
fn wanted(l: &Light, cache: &Cache, m: &Mesh, ns: &[[V3; 3]], strength: f32, max: usize, visible: f32, fresh: &[u32]) -> (HashMap<Edge, u32>, Vec<bool>) {
    let mut bad: HashMap<Edge, f32> = HashMap::default();
    let seen = settle(l, cache, m, ns, fresh);
    for (t, at) in fresh.iter().map(|t| *t as usize).zip(seen) {
        let (mut worst, mut wk) = (0.0f32, 3);
        for (k, s, w) in tests(l, m, ns, t) {
            let v = cache.get(l, s.p, s.n);
            if v < 0.0 { continue; }
            let e = strength * (v - (0..3).map(|i| at[i] * w[i]).sum::<f32>()).abs();
            if e > ERROR && e > worst { (worst, wk) = (e, k); }
        }
        if wk == 3 { continue; }
        let n = m.face_normal(t);
        let area = dot(n, n).sqrt() * 0.5 / (l.reach * l.reach);
        if worst * area.sqrt() < visible { continue; }
        // Only the worst edge: cutting it often settles the others.
        let b = bad.entry(edge(&m.tri[t], wk)).or_default();
        *b = b.max(worst * area.sqrt());
    }
    let mut marks: HashMap<Edge, u32> = HashMap::default();
    if bad.is_empty() { return (marks, vec![]); }
    let mut hit = vec![false; m.tri.len()];
    // Triangles around each point; those that also hold the other end lie on the edge.
    let mut start = vec![0u32; m.pos.len() + 2];
    for t in &m.tri { for v in t { start[*v as usize + 2] += 1; } }
    for i in 1..start.len() { start[i] += start[i - 1]; }
    let mut ring = vec![0u32; m.tri.len() * 3];
    for (i, t) in m.tri.iter().enumerate() { for v in t { let s = &mut start[*v as usize + 1]; ring[*s as usize] = i as u32; *s += 1; } }
    let sides = |e: Edge| ring[start[e.0 as usize] as usize..start[e.0 as usize + 1] as usize].iter().map(|t| *t as usize).filter(move |t| m.tri[*t].contains(&e.1));
    let mut list: Vec<(Edge, f32)> = bad.into_iter().collect();
    list.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    let mut count = m.tri.len();
    for (e, _) in list {
        let mut todo = vec![e];
        while let Some(e) = todo.pop() {
            if marks.contains_key(&e) { continue; }
            let n = sides(e).count();
            if count + n > max { return (marks, hit); }
            count += n;
            marks.insert(e, 0);
            for t in sides(e) { hit[t] = true; todo.push(edge(&m.tri[t], longest(m, t))); }
        }
    }
    (marks, hit)
}

/// Halve the marked edges. Both neighbours use the same new point, so the surface stays closed.
fn split(m: &Mesh, ns: &[[V3; 3]], marks: &HashMap<Edge, u32>, hit: &[bool]) -> (Mesh, Vec<[V3; 3]>, Vec<u32>) {
    let mut fresh = vec![];
    let mut out = Mesh { pos: m.pos.clone(), tri: Vec::with_capacity(m.tri.len() + marks.len() * 2) };
    let mut on = Vec::with_capacity(out.tri.capacity());
    let mut order: Vec<Edge> = marks.keys().copied().collect();
    order.sort_unstable();
    let point: HashMap<Edge, u32> = order.into_iter().map(|e| {
        out.pos.push(mid(m.pos[e.0 as usize], m.pos[e.1 as usize], 0.5));
        (e, out.pos.len() as u32 - 1)
    }).collect();
    for ((t, n), hit) in m.tri.iter().zip(ns).zip(hit) {
        if !hit { out.tri.push(*t); on.push(*n); continue; }
        let mut todo = vec![(*t, *n)];
        while let Some((t, n)) = todo.pop() {
            let far = |k: usize| { let d = sub(m.pos[t[k] as usize], m.pos[t[(k + 1) % 3] as usize]); dot(d, d) };
            // Only original edges are in `point`, so their ends are original points and `far` is safe.
            let cut = (0..3).filter(|&k| point.contains_key(&edge(&t, k)))
                .max_by(|&a, &b| far(a).total_cmp(&far(b)).then(edge(&t, a).cmp(&edge(&t, b))));
            let Some(k) = cut else { fresh.push(out.tri.len() as u32); out.tri.push(t); on.push(n); continue };
            let (i, j, o) = (k, (k + 1) % 3, (k + 2) % 3);
            let (p, q) = (point[&edge(&t, k)], norm(add(n[i], n[j])));
            todo.push(([t[i], p, t[o]], [n[i], q, n[o]]));
            todo.push(([p, t[j], t[o]], [q, n[j], n[o]]));
        }
    }
    (out, on, fresh)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::test_box;

    fn scene(boxes: &[(V3, V3)]) -> Scene {
        Scene { name: "s".into(), parts: boxes.iter().map(|b| Part { name: "p".into(), color: [200; 3], pivot: [0.0; 3], stud: 1.0,
            mesh: test_box(b.0, b.1), crease: 35.0, mat: "plastic", alpha: 1.0, shade: vec![] }).collect() }
    }
    fn value(s: &Scene, part: usize, pick: impl Fn(V3) -> bool) -> f32 {
        let p = &s.parts[part];
        let v: Vec<f32> = (0..p.mesh.tri.len()).flat_map(|t| { let c = p.mesh.corners(t); [0, 1, 2].map(|k| (c[k], p.shade[t][k])) })
            .filter(|x| pick(x.0)).map(|x| x.1).collect();
        assert!(!v.is_empty());
        v.iter().sum::<f32>() / v.len() as f32
    }
    const PLAN: Plan = Plan { strength: 1.0, max_tris: 20_000 };

    #[test]
    fn darker_at_the_floor_and_under_things() {
        let mut s = scene(&[([-3.0, 0.0, -3.0], [3.0, 2.0, 3.0]), ([-1.0, 2.0, -1.0], [1.0, 5.0, 1.0])]);
        bake(&mut s, &[PLAN; 2]);
        let low = value(&s, 0, |p| p[1] == 0.0);
        let rim = value(&s, 0, |p| p[1] == 2.0 && p[0].abs() == 3.0);
        assert!(low < 0.6 && rim > 0.85, "{low} {rim}");
        let hat = value(&s, 1, |p| p[1] == 5.0);
        assert!(hat > 0.95, "{hat}");
        // The big flat top must have gained points near the box standing on it, and they are darker.
        let near = value(&s, 0, |p| p[1] == 2.0 && p[0].abs() < 1.2 && p[2].abs() < 1.2);
        assert!(near < rim - 0.15, "{near} {rim}");
        for p in &s.parts {
            let r = check(&p.mesh);
            assert!(r.errors.is_empty() && r.closed && p.shade.len() == p.mesh.tri.len(), "{:?}", r.errors);
            assert!(p.shade.iter().flatten().all(|v| (0.0..=1.0).contains(v)));
        }
        assert!((check(&s.parts[0].mesh).volume - 72.0).abs() < 1e-3);
    }

    #[test]
    fn respects_the_triangle_budget_and_strength_zero() {
        let mut s = scene(&[([-3.0, 0.0, -3.0], [3.0, 2.0, 3.0]), ([-1.0, 2.0, -1.0], [1.0, 5.0, 1.0])]);
        bake(&mut s, &[Plan { strength: 0.0, ..PLAN }, Plan { max_tris: 40, ..PLAN }]);
        assert!(s.parts[0].shade.is_empty() && s.parts[0].mesh.tri.len() == 12);
        assert!(s.parts[1].mesh.tri.len() <= 40 && !s.parts[1].shade.is_empty());
    }

    #[test]
    fn same_input_same_output() {
        let run = || { let mut s = scene(&[([-3.0, 0.0, -3.0], [3.0, 2.0, 3.0]), ([-1.0, 2.0, -1.0], [1.0, 5.0, 1.0])]); bake(&mut s, &[PLAN; 2]); s };
        assert_eq!(run(), run());
    }
}

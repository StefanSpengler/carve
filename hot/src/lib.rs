//! Closest hits for many rays from one point, 16 at a time. Only for shading, so f32 is exact enough.

type V3 = [f32; 3];
fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn dot(a: V3, b: V3) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: V3, b: V3) -> V3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }

pub const W: usize = 16;

/// Four floats. Spelled out, because a compiler set to "small" does not vectorise loops.
#[cfg(target_arch = "aarch64")]
mod four {
    use std::arch::aarch64::*;
    #[derive(Clone, Copy)]
    pub struct F4(float32x4_t);
    #[derive(Clone, Copy)]
    pub struct M4(uint32x4_t);
    // SAFETY, all of them: every aarch64 chip has NEON; loads and stores go through [f32; 4].
    impl F4 {
        #[inline(always)] pub fn all(v: f32) -> F4 { unsafe { F4(vdupq_n_f32(v)) } }
        #[inline(always)] pub fn from(v: &[f32; 4]) -> F4 { unsafe { F4(vld1q_f32(v.as_ptr())) } }
        #[inline(always)] pub fn to(self) -> [f32; 4] { let mut v = [0.0; 4]; unsafe { vst1q_f32(v.as_mut_ptr(), self.0) }; v }
        #[inline(always)] pub fn min(self, o: F4) -> F4 { unsafe { F4(vminnmq_f32(self.0, o.0)) } }
        #[inline(always)] pub fn max(self, o: F4) -> F4 { unsafe { F4(vmaxnmq_f32(self.0, o.0)) } }
        #[inline(always)] pub fn mul(self, o: F4) -> F4 { unsafe { F4(vmulq_f32(self.0, o.0)) } }
        /// self + a * b
        #[inline(always)] pub fn plus(self, a: F4, b: F4) -> F4 { unsafe { F4(vfmaq_f32(self.0, a.0, b.0)) } }
        #[inline(always)] pub fn inverse(self) -> F4 { unsafe { F4(vdivq_f32(vdupq_n_f32(1.0), self.0)) } }
        #[inline(always)] pub fn le(self, o: F4) -> M4 { unsafe { M4(vcleq_f32(self.0, o.0)) } }
        #[inline(always)] pub fn or(self, o: F4, pick: M4) -> F4 { unsafe { F4(vbslq_f32(pick.0, o.0, self.0)) } }
    }
    impl M4 {
        #[inline(always)] pub fn and(self, o: M4) -> M4 { unsafe { M4(vandq_u32(self.0, o.0)) } }
        #[inline(always)] pub fn not(self) -> M4 { unsafe { M4(vmvnq_u32(self.0)) } }
        #[inline(always)] pub fn any(self) -> bool { unsafe { vmaxvq_u32(self.0) != 0 } }
    }
}
#[cfg(not(target_arch = "aarch64"))]
mod four {
    #[derive(Clone, Copy)]
    pub struct F4([f32; 4]);
    #[derive(Clone, Copy)]
    pub struct M4([bool; 4]);
    fn zip<T>(a: F4, b: F4, f: impl Fn(f32, f32) -> T) -> [T; 4] { std::array::from_fn(|i| f(a.0[i], b.0[i])) }
    impl F4 {
        pub fn all(v: f32) -> F4 { F4([v; 4]) }
        pub fn from(v: &[f32; 4]) -> F4 { F4(*v) }
        pub fn to(self) -> [f32; 4] { self.0 }
        pub fn min(self, o: F4) -> F4 { F4(zip(self, o, f32::min)) }
        pub fn max(self, o: F4) -> F4 { F4(zip(self, o, f32::max)) }
        pub fn mul(self, o: F4) -> F4 { F4(zip(self, o, |a, b| a * b)) }
        pub fn plus(self, a: F4, b: F4) -> F4 { F4(std::array::from_fn(|i| self.0[i] + a.0[i] * b.0[i])) }
        pub fn inverse(self) -> F4 { F4(self.0.map(|v| 1.0 / v)) }
        pub fn le(self, o: F4) -> M4 { M4(zip(self, o, |a, b| a <= b)) }
        pub fn or(self, o: F4, pick: M4) -> F4 { F4(std::array::from_fn(|i| if pick.0[i] { o.0[i] } else { self.0[i] })) }
    }
    impl M4 {
        pub fn and(self, o: M4) -> M4 { M4(std::array::from_fn(|i| self.0[i] & o.0[i])) }
        pub fn not(self) -> M4 { M4(self.0.map(|b| !b)) }
        pub fn any(self) -> bool { self.0 != [false; 4] }
    }
}
use four::F4;

const Q: usize = W / 4;
type Row = [F4; Q];
fn row(f: impl Fn(usize) -> f32) -> Row { std::array::from_fn(|q| F4::from(&std::array::from_fn(|i| f(q * 4 + i)))) }

/// Rays with one origin. `far` starts as the limit of each ray and ends as its hit distance.
pub struct Bundle { o: V3, d: [Row; 3], inv: [Row; 3], far: Row, det: Row, back: [bool; 3] }

impl Bundle {
    pub fn new(o: V3, dir: &[V3; W], far: [f32; W]) -> Bundle {
        Bundle {
            o, d: std::array::from_fn(|k| row(|i| dir[i][k])), far: row(|i| far[i]), det: row(|_| 1.0),
            inv: std::array::from_fn(|k| row(|i| { let c = dir[i][k]; 1.0 / if c.abs() < 1e-12 { 1e-12 } else { c } })),
            back: std::array::from_fn(|k| dir.iter().map(|d| d[k]).sum::<f32>() < 0.0),
        }
    }
    pub fn far(&self) -> [f32; W] { let f = self.far.map(F4::to); std::array::from_fn(|i| f[i / 4][i % 4]) }

    /// Which rays end on the inside of a surface.
    pub fn inside(&self) -> [bool; W] { let f = self.det.map(F4::to); std::array::from_fn(|i| f[i / 4][i % 4] < 0.0) }

    #[inline(always)]
    fn meets(&self, n: &Node) -> bool {
        let (lo, hi) = (sub(n.lo, self.o).map(F4::all), sub(n.hi, self.o).map(F4::all));
        let mut any = false;
        for q in 0..Q {
            let (mut a, mut b) = (F4::all(0.0), self.far[q]);
            for k in 0..3 {
                let (x, y) = (lo[k].mul(self.inv[k][q]), hi[k].mul(self.inv[k][q]));
                (a, b) = (a.max(x.min(y)), b.min(x.max(y)));
            }
            any |= a.le(F4::all(1e-6).plus(b, F4::all(1.000_001))).any();
        }
        any
    }

    #[inline(always)]
    fn hit(&mut self, [a, e1, e2]: &[V3; 3]) {
        // Moller-Trumbore, arranged so that all but three dot products are shared by the bundle.
        let s = sub(self.o, *a);
        let v = cross(s, *e1);
        let (t, n, u, v) = (F4::all(dot(*e2, v)), cross(*e2, *e1).map(F4::all), cross(*e2, s).map(F4::all), v.map(F4::all));
        let (low, one) = (F4::all(-1e-6), F4::all(1.0));
        for q in 0..Q {
            let f = |p: [F4; 3]| p[0].mul(self.d[0][q]).plus(p[1], self.d[1][q]).plus(p[2], self.d[2][q]);
            let det = f(n);
            let inv = det.inverse();
            let (u, v, t) = (f(u).mul(inv), f(v).mul(inv), t.mul(inv));
            let ok = low.le(u).and(low.le(v)).and(u.plus(v, one).le(F4::all(1.000_001))).and(F4::all(0.0).le(t)).and(t.le(self.far[q]));
            // Of two surfaces at the very same distance the outside counts, whichever is met first.
            let tie = ok.and(self.far[q].le(t));
            self.det[q] = self.det[q].or(det.max(self.det[q].or(det, tie.not())), ok);
            self.far[q] = self.far[q].or(t, ok);
        }
    }
}

/// `n` > 0: a leaf with n triangles from `at`. Otherwise the children are the next node and node `at`.
struct Node { lo: V3, hi: V3, at: u32, n: u16, axis: u16 }

pub struct Rays { tris: Vec<[V3; 3]>, nodes: Vec<Node> }

type Box3 = (V3, V3);
const NOTHING: Box3 = ([f32::MAX; 3], [f32::MIN; 3]);
fn join(a: Box3, b: Box3) -> Box3 { (std::array::from_fn(|k| a.0[k].min(b.0[k])), std::array::from_fn(|k| a.1[k].max(b.1[k]))) }
fn around(t: &[V3; 3]) -> Box3 { t.iter().fold(NOTHING, |b, p| join(b, (*p, *p))) }
fn skin(b: Box3) -> f32 { let d = sub(b.1, b.0); if d[0] < 0.0 { 0.0 } else { d[0] * d[1] + d[1] * d[2] + d[2] * d[0] } }

impl Rays {
    pub fn new(tris: Vec<[V3; 3]>) -> Rays {
        let mut nodes = Vec::with_capacity(tris.len());
        let mut items: Vec<Item> = tris.iter().enumerate().map(|(i, t)| {
            let b = around(t);
            Item { lo: b.0, hi: b.1, mid: std::array::from_fn(|k| b.0[k] + b.1[k]), i: i as u32 }
        }).collect();
        if !tris.is_empty() { build(&mut items, 0, &mut nodes); }
        Rays { tris: items.iter().map(|i| { let t = &tris[i.i as usize]; [t[0], sub(t[1], t[0]), sub(t[2], t[0])] }).collect(), nodes }
    }

    pub fn trace(&self, b: &mut Bundle) {
        if self.nodes.is_empty() { return; }
        let (mut stack, mut top) = ([0u32; 64], 1);
        while top > 0 {
            top -= 1;
            let i = stack[top] as usize;
            let n = &self.nodes[i];
            if !b.meets(n) { continue; }
            if n.n > 0 {
                for t in &self.tris[n.at as usize..][..n.n as usize] { b.hit(t); }
                continue;
            }
            // Nearer child on top, so that hits there rule out most of the other one.
            let back = b.back[n.axis as usize];
            let (l, r) = (i as u32 + 1, n.at);
            (stack[top], stack[top + 1]) = if back { (l, r) } else { (r, l) };
            top += 2;
        }
    }
}

#[derive(Clone, Copy)]
struct Item { lo: V3, hi: V3, mid: V3, i: u32 }

fn build(t: &mut [Item], base: u32, nodes: &mut Vec<Node>) {
    const BINS: usize = 12;
    let (mut bx, mut c) = (NOTHING, NOTHING);
    for i in t.iter() { bx = join(bx, (i.lo, i.hi)); c = join(c, (i.mid, i.mid)); }
    let d = sub(c.1, c.0);
    let axis = (0..3).max_by(|&a, &b| d[a].total_cmp(&d[b])).unwrap();
    let me = nodes.len();
    nodes.push(Node { lo: bx.0, hi: bx.1, at: base, n: t.len().min(4) as u16, axis: axis as u16 });
    if t.len() <= 4 { return; }
    // Cut where the two halves are cheapest to test: surface times count.
    let scale = BINS as f32 / d[axis];
    let bin = |t: &Item| (((t.mid[axis] - c.0[axis]) * scale) as usize).min(BINS - 1);
    let mut cut = None;
    if d[axis] > 0.0 {
        let mut bins = [(NOTHING, 0usize); BINS];
        for t in t.iter() { let b = &mut bins[bin(t)]; *b = (join(b.0, (t.lo, t.hi)), b.1 + 1); }
        let mut right = [0.0f32; BINS];
        let mut s = (NOTHING, 0);
        for i in (1..BINS).rev() { s = (join(s.0, bins[i].0), s.1 + bins[i].1); right[i] = skin(s.0) * s.1 as f32; }
        let (mut s, mut best) = ((NOTHING, 0), f32::MAX);
        for i in 1..BINS {
            s = (join(s.0, bins[i - 1].0), s.1 + bins[i - 1].1);
            if s.1 == 0 || s.1 == t.len() { continue; }
            let cost = skin(s.0) * s.1 as f32 + right[i];
            if cost < best { (best, cut) = (cost, Some((i, s.1))); }
        }
    }
    // The stack holds 64: a lopsided cut far down falls back to halves.
    let h = match cut {
        Some((i, h)) if h * 8 >= t.len() && (t.len() - h) * 8 >= t.len() => {
            let mut a = 0;
            for k in 0..t.len() { if bin(&t[k]) < i { t.swap(a, k); a += 1; } }
            h
        }
        _ => { let h = t.len() / 2; t.select_nth_unstable_by(h, |a, b| a.mid[axis].total_cmp(&b.mid[axis]).then(a.i.cmp(&b.i))); h }
    };
    let (l, r) = t.split_at_mut(h);
    build(l, base, nodes);
    (nodes[me].at, nodes[me].n) = (nodes.len() as u32, 0);
    build(r, base + h as u32, nodes);
}

#[cfg(test)]
mod tests {
    use super::*;
    fn add(a: V3, b: V3) -> V3 { std::array::from_fn(|k| a[k] + b[k]) }
    fn mul(a: V3, s: f32) -> V3 { a.map(|c| c * s) }
    fn norm(a: V3) -> V3 { mul(a, 1.0 / dot(a, a).sqrt()) }

    #[test]
    fn same_hits_as_trying_every_triangle() {
        let mut seed = 7u32;
        let mut r = || { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; seed as f32 / u32::MAX as f32 * 2.0 - 1.0 };
        let tris: Vec<[V3; 3]> = (0..500).map(|_| { let c = [r() * 5.0, r() * 5.0, r() * 5.0]; [c, add(c, [r(), r(), r()]), add(c, [r(), r(), r()])] }).collect();
        let (tree, all) = (Rays::new(tris.clone()), tris);
        let mut hits = 0;
        for _ in 0..200 {
            let (o, main) = ([r() * 6.0, r() * 6.0, r() * 6.0], [r(), r(), r()]);
            let dir: [V3; W] = std::array::from_fn(|_| norm(add(main, mul([r(), r(), r()], 0.5))));
            let (mut a, mut b) = (Bundle::new(o, &dir, [8.0; W]), Bundle::new(o, &dir, [8.0; W]));
            tree.trace(&mut a);
            for t in &all { b.hit(&[t[0], sub(t[1], t[0]), sub(t[2], t[0])]); }
            assert_eq!(a.far(), b.far());
            hits += a.far().iter().filter(|f| **f < 8.0).count();
        }
        assert!(hits > 500, "{hits}");
    }
}

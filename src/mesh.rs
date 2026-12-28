//! Shared data types. Units are studs, Y up, right-handed, front = -Z (Roblox).
//! Triangles wind counter-clockwise seen from outside.

pub type V3 = [f32; 3];

pub fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
pub fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
pub fn mul(a: V3, s: f32) -> V3 { [a[0] * s, a[1] * s, a[2] * s] }
pub fn dot(a: V3, b: V3) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn norm(a: V3) -> V3 {
    let l = dot(a, a).sqrt();
    if l > 0.0 { mul(a, 1.0 / l) } else { a }
}

/// Indexed triangles. Positions are welded: one index per distinct point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    pub pos: Vec<V3>,
    pub tri: Vec<[u32; 3]>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    pub name: String,
    /// sRGB.
    pub color: [u8; 3],
    /// World-space pivot. Positions in `mesh` are world space, not pivot-relative.
    pub pivot: V3,
    pub mesh: Mesh,
    /// Edges sharper than this (degrees) shade hard. 0 = fully faceted.
    pub crease: f32,
    /// Name from `MATERIALS`.
    pub mat: &'static str,
    /// Width of one stud of the stud texture.
    pub stud: f32,
    /// 1 = solid, 0 = invisible.
    pub alpha: f32,
    /// Grey per triangle corner, 1 = full color. Empty when nothing is baked.
    pub shade: Vec<[f32; 3]>,
}

/// Carve's names for Roblox materials. "studs" is plastic with the classic stud texture on it.
pub const MATERIALS: &[(&str, &str)] = &[
    ("plastic", "Plastic"), ("smooth", "SmoothPlastic"), ("studs", "Plastic"), ("metal", "Metal"), ("plate", "DiamondPlate"),
    ("foil", "Foil"), ("rust", "CorrodedMetal"), ("glass", "Glass"), ("neon", "Neon"), ("wood", "Wood"), ("planks", "WoodPlanks"),
    ("brick", "Brick"), ("concrete", "Concrete"), ("stone", "Slate"), ("cobble", "Cobblestone"), ("marble", "Marble"),
    ("fabric", "Fabric"), ("leather", "Leather"), ("rubber", "Rubber"), ("grass", "Grass"), ("ice", "Ice"),
];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    pub name: String,
    pub parts: Vec<Part>,
}

/// Hash map for our own numbers: quick, and in the same order every run.
pub type Map<K, V> = std::collections::HashMap<K, V, std::hash::BuildHasherDefault<Mix>>;
#[derive(Default)]
pub struct Mix(u64);
impl std::hash::Hasher for Mix {
    fn write(&mut self, b: &[u8]) { for c in b.chunks(8) { let mut w = [0; 8]; w[..c.len()].copy_from_slice(c); self.write_u64(u64::from_le_bytes(w)); } }
    fn write_u32(&mut self, v: u32) { self.write_u64(v as u64); }
    fn write_i32(&mut self, v: i32) { self.write_u64(v as u32 as u64); }
    fn write_usize(&mut self, v: usize) { self.write_u64(v as u64); }
    fn write_u64(&mut self, v: u64) { self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x517c_c1b7_2722_0a95); }
    fn finish(&self) -> u64 { self.0 ^ self.0 >> 32 }
}

impl Mesh {
    /// (min, max); all zeros when empty.
    pub fn bounds(&self) -> (V3, V3) {
        let Some(&f) = self.pos.first() else { return ([0.0; 3], [0.0; 3]) };
        self.pos.iter().fold((f, f), |(mut lo, mut hi), p| {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
            (lo, hi)
        })
    }

    pub fn corners(&self, t: usize) -> [V3; 3] {
        self.tri[t].map(|i| self.pos[i as usize])
    }

    /// Unnormalised face normal (length = 2 x area).
    pub fn face_normal(&self, t: usize) -> V3 {
        let [a, b, c] = self.corners(t);
        cross(sub(b, a), sub(c, a))
    }

    /// Merge exactly equal positions and drop triangles that collapse because of it.
    pub fn weld(&self) -> Mesh {
        let mut seen = Map::default();
        let mut pos = Vec::new();
        let map: Vec<u32> = self.pos.iter().map(|p| {
            // +0.0 folds -0.0 into 0.0
            let key = p.map(|c| (c + 0.0).to_bits());
            *seen.entry(key).or_insert_with(|| { pos.push(*p); pos.len() as u32 - 1 })
        }).collect();
        let tri = self.tri.iter().map(|t| t.map(|i| map[i as usize]))
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]).collect();
        Mesh { pos, tri }
    }

    /// One fixed order for the same surface, whichever thread built its pieces first.
    pub fn sorted(self) -> Mesh {
        let key = |p: &V3| p.map(|c| { let b = c.to_bits() as i32; b ^ ((b >> 31) as u32 >> 1) as i32 });
        let mut order: Vec<u32> = (0..self.pos.len() as u32).collect();
        order.sort_unstable_by_key(|i| key(&self.pos[*i as usize]));
        let mut to = vec![0u32; order.len()];
        for (new, old) in order.iter().enumerate() { to[*old as usize] = new as u32; }
        let mut tri: Vec<[u32; 3]> = self.tri.iter().map(|t| {
            let t = t.map(|i| to[i as usize]);
            let k = (0..3).min_by_key(|k| t[*k]).unwrap();
            [t[k], t[(k + 1) % 3], t[(k + 2) % 3]]
        }).collect();
        tri.sort_unstable();
        Mesh { pos: order.iter().map(|i| self.pos[*i as usize]).collect(), tri }
    }

    /// Unit normal per triangle corner, area-and-angle weighted within the crease angle.
    /// Used by both the GLB writer and the preview so they shade alike.
    pub fn corner_normals(&self, crease_deg: f32) -> Vec<[V3; 3]> {
        let face: Vec<V3> = (0..self.tri.len()).map(|t| norm(self.face_normal(t))).collect();
        if crease_deg <= 0.0 { return face.iter().map(|n| [*n; 3]).collect(); }
        let cos = crease_deg.to_radians().cos();
        // Compact vertex -> incident corners table.
        let mut start = vec![0u32; self.pos.len() + 1];
        for t in &self.tri { for &v in t { start[v as usize + 1] += 1; } }
        for i in 1..start.len() { start[i] += start[i - 1]; }
        let mut fill = start.clone();
        let mut inc = vec![(0u32, 0.0f32); self.tri.len() * 3];
        for (t, vs) in self.tri.iter().enumerate() {
            let c = self.corners(t);
            for k in 0..3 {
                let (u, w) = (norm(sub(c[(k + 1) % 3], c[k])), norm(sub(c[(k + 2) % 3], c[k])));
                let slot = &mut fill[vs[k] as usize];
                inc[*slot as usize] = (t as u32, dot(u, w).clamp(-1.0, 1.0).acos());
                *slot += 1;
            }
        }
        self.tri.iter().enumerate().map(|(t, vs)| vs.map(|v| {
            let (a, b) = (start[v as usize] as usize, start[v as usize + 1] as usize);
            let sum = inc[a..b].iter().filter(|(o, _)| dot(face[*o as usize], face[t]) >= cos)
                .fold([0.0; 3], |s, (o, w)| add(s, mul(face[*o as usize], *w)));
            if dot(sum, sum) > 1e-12 { norm(sum) } else { face[t] }
        })).collect()
    }
}

impl Scene {
    pub fn bounds(&self) -> (V3, V3) {
        let mut it = self.parts.iter().filter(|p| !p.mesh.pos.is_empty()).map(|p| p.mesh.bounds());
        let Some(first) = it.next() else { return ([0.0; 3], [0.0; 3]) };
        it.fold(first, |(lo, hi), (l, h)| {
            (std::array::from_fn(|k| lo[k].min(l[k])), std::array::from_fn(|k| hi[k].max(h[k])))
        })
    }
}

#[cfg(test)]
pub fn test_box(lo: V3, hi: V3) -> Mesh {
    let pos = (0..8).map(|i| [
        if i & 1 == 0 { lo[0] } else { hi[0] },
        if i & 2 == 0 { lo[1] } else { hi[1] },
        if i & 4 == 0 { lo[2] } else { hi[2] },
    ]).collect();
    let tri = vec![[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
                   [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
    Mesh { pos, tri }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn box_winding_and_normals() {
        let m = test_box([-1.0; 3], [1.0; 3]);
        for t in 0..12 {
            let [a, b, c] = m.corners(t);
            let mid = mul(add(add(a, b), c), 1.0 / 3.0);
            assert!(dot(m.face_normal(t), mid) > 0.0, "tri {t} faces inward");
        }
        assert!(m.corner_normals(35.0).iter().flatten().all(|n| n.iter().filter(|c| c.abs() > 0.99).count() == 1));
        assert!(m.corner_normals(120.0).iter().flatten().all(|n| n.iter().all(|c| c.abs() > 0.3)));
    }
}

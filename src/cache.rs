//! What the last build of this output already worked out. Lives in the system's temporary folder, one
//! pair of files per output, and is only ever a shortcut: missing, old or damaged means "build it all".
use crate::mesh::{Mesh, V3};
use std::path::PathBuf;

fn mum(a: u64, b: u64) -> u64 { let r = a as u128 * b as u128; r as u64 ^ (r >> 64) as u64 }
/// 128 bits, so two different inputs never meet in practice.
#[derive(Clone)]
pub struct Hash(u64, u64);
impl Hash {
    pub fn new() -> Hash { let mut h = Hash(0x9e37_79b9_7f4a_7c15, 0xc2b2_ae3d_27d4_eb4f); h.bytes(env!("CARVE_BUILD").as_bytes()); h }
    pub fn u(&mut self, v: u64) {
        self.0 = mum(self.0 ^ v, 0xa076_1d64_78bd_642f).wrapping_add(self.1.rotate_left(17));
        self.1 = mum(self.1 ^ v.rotate_left(32), 0xe703_7ed1_a0b4_28db).wrapping_add(v ^ 0x8ebc_6af0_9c88_c6e3);
    }
    pub fn bytes(&mut self, b: &[u8]) {
        let c = b.chunks_exact(8);
        let r = c.remainder();
        let mut w = [0; 8];
        w[..r.len()].copy_from_slice(r);
        for x in c { self.u(u64::from_le_bytes(x.try_into().unwrap())); }
        self.u(u64::from_le_bytes(w));
        self.u(b.len() as u64);
    }
    pub fn done(&self) -> u128 { let mut h = self.clone(); h.u(1); h.u(2); (h.0 as u128) << 64 | h.1 as u128 }
}
pub fn of(b: &[u8]) -> u128 { let mut h = Hash::new(); h.bytes(b); h.done() }
pub fn of_mesh(m: &Mesh) -> u128 {
    let mut h = Hash::new();
    for p in &m.pos { h.u(p[0].to_bits() as u64 | (p[1].to_bits() as u64) << 32); h.u(p[2].to_bits() as u64); }
    h.u(m.pos.len() as u64);
    for t in &m.tri { h.u(t[0] as u64 | (t[1] as u64) << 32); h.u(t[2] as u64); }
    h.done()
}
pub fn of_spot(p: V3, n: V3, i: V3, few: bool) -> u64 {
    let b = |a: f32, b: f32| a.to_bits() as u64 | (b.to_bits() as u64) << 32;
    let mut h = Hash(1, 2);
    for v in [b(p[0], p[1]), b(p[2], n[0]), b(n[1], n[2]), b(i[0], i[1]), b(i[2], few as u32 as f32)] { h.u(v); }
    h.0 ^ h.1
}

/// The final meshes of one part of the script, before shading.
#[derive(Clone, Default)]
pub struct Geo { pub bounds: [f64; 6], pub pivot: V3, pub meshes: Vec<Mesh>, pub did: Vec<String>,
    /// How much coarser it may still get; see `check::fix_left`.
    pub left: f32 }
/// Everything between one `part` line and the next.
#[derive(Clone, Default)]
pub struct Chunk { pub key: u128, pub lines: u128, pub steps: usize, pub warnings: Vec<(usize, String)>, pub parts: Vec<Geo> }
#[derive(Clone, Default)]
pub struct Shade { pub sig: u128, pub reach: f32, pub floor: f32, pub opaque: Vec<Mesh>, pub out: Vec<(Mesh, Vec<[f32; 3]>)>, pub spots: Vec<(u64, f32)> }
/// `early` is not kept in the file.
#[derive(Default)]
pub struct Work { pub chunks: Vec<Chunk>, pub shade: Shade, pub early: crate::lang::Ahead }
/// What a rebuild of the very same thing says, and the files it left.
#[derive(Default)]
pub struct Top { pub key: u128, pub glb: u128, pub lua: u128, pub png: (u128, u128), pub text: String, pub refs: String }

#[derive(Default)]
struct Out(Vec<u8>);
impl Out {
    fn n(&mut self, v: usize) { self.0.extend((v as u64).to_le_bytes()); }
    fn h(&mut self, v: u128) { self.0.extend(v.to_le_bytes()); }
    fn f(&mut self, v: f32) { self.0.extend(v.to_le_bytes()); }
    fn s(&mut self, v: &str) { self.n(v.len()); self.0.extend(v.as_bytes()); }
    fn mesh(&mut self, m: &Mesh) {
        self.n(m.pos.len()); for p in &m.pos { for c in p { self.0.extend(c.to_le_bytes()); } }
        self.n(m.tri.len()); for p in &m.tri { for c in p { self.0.extend(c.to_le_bytes()); } }
    }
    fn end(mut self) -> Vec<u8> { let h = of(&self.0); self.h(h); self.0 }
}
struct In<'a>(&'a [u8]);
impl In<'_> {
    fn b<const N: usize>(&mut self) -> [u8; N] { let (a, b) = self.0.split_at(N); self.0 = b; a.try_into().unwrap() }
    fn n(&mut self) -> usize { u64::from_le_bytes(self.b()) as usize }
    fn h(&mut self) -> u128 { u128::from_le_bytes(self.b()) }
    fn f(&mut self) -> f32 { f32::from_le_bytes(self.b()) }
    fn s(&mut self) -> String { let n = self.n(); let (a, b) = self.0.split_at(n); self.0 = b; String::from_utf8_lossy(a).into() }
    fn list<T>(&mut self, mut f: impl FnMut(&mut Self) -> T) -> Vec<T> { (0..self.n()).map(|_| f(self)).collect() }
    fn mesh(&mut self) -> Mesh {
        Mesh { pos: self.list(|i| [i.f(), i.f(), i.f()]), tri: self.list(|i| [0; 3].map(|_| u32::from_le_bytes(i.b()))) }
    }
}

fn place(slot: &str, ext: &str) -> PathBuf {
    // On a Mac the temporary folder belongs to the user alone and empties itself. Elsewhere it is shared.
    let own = || if cfg!(target_os = "linux") { std::env::var_os("HOME").map_or_else(std::env::temp_dir, |h| PathBuf::from(h).join(".cache")) } else { std::env::temp_dir() };
    let dir = std::env::var_os("CARVE_CACHE").map_or_else(|| own().join("carve-cache"), PathBuf::from);
    dir.join(format!("{:032x}.{ext}", of(std::path::absolute(slot).unwrap_or_default().to_string_lossy().as_bytes())))
}
fn load(slot: &str, ext: &str) -> Option<Vec<u8>> {
    let mut b = std::fs::read(place(slot, ext)).ok()?;
    let k = b.len().checked_sub(16)?;
    // The checksum starts from the program's own number, so another version's file never fits.
    if of(&b[..k]).to_le_bytes() != b[k..] { return None; }
    b.truncate(k);
    Some(b)
}
fn store(slot: &str, ext: &str, b: Vec<u8>) {
    let p = place(slot, ext);
    let tmp = p.with_extension(format!("{ext}{}", std::process::id()));
    let _ = std::fs::create_dir_all(p.parent().unwrap());
    if std::fs::write(&tmp, b).and_then(|_| std::fs::rename(&tmp, &p)).is_err() { let _ = std::fs::remove_file(&tmp); }
}

impl Top {
    pub fn load(slot: &str) -> Option<Top> {
        let b = load(slot, "top")?;
        let mut i = In(&b);
        Some(Top { key: i.h(), glb: i.h(), lua: i.h(), png: (i.h(), i.h()), text: i.s(), refs: i.s() })
    }
    pub fn store(&self, slot: &str) {
        let mut o = Out::default();
        for h in [self.key, self.glb, self.lua, self.png.0, self.png.1] { o.h(h); }
        o.s(&self.text); o.s(&self.refs);
        store(slot, "top", o.end());
    }
}
impl Work {
    pub fn load(slot: &str) -> Option<Work> {
        let b = load(slot, "work")?;
        let mut i = In(&b);
        let chunks = i.list(|i| Chunk { key: i.h(), lines: i.h(), steps: i.n(), warnings: i.list(|i| (i.n(), i.s())), parts: i.list(|i| Geo {
            bounds: [0; 6].map(|_| f64::from_le_bytes(i.b())), pivot: [i.f(), i.f(), i.f()], meshes: i.list(|i| i.mesh()), did: i.list(|i| i.s()), left: i.f() }) });
        let shade = Shade { sig: i.h(), reach: i.f(), floor: i.f(), opaque: i.list(|i| i.mesh()),
            out: i.list(|i| (i.mesh(), i.list(|i| [i.f(), i.f(), i.f()]))), spots: i.list(|i| (i.n() as u64, i.f())) };
        Some(Work { chunks, shade, ..Default::default() })
    }
    pub fn store(&self, slot: &str) {
        let mut o = Out::default();
        o.n(self.chunks.len());
        for c in &self.chunks {
            o.h(c.key); o.h(c.lines); o.n(c.steps);
            o.n(c.warnings.len()); for w in &c.warnings { o.n(w.0); o.s(&w.1); }
            o.n(c.parts.len());
            for p in &c.parts {
                for b in p.bounds { o.0.extend(b.to_le_bytes()); }
                for b in p.pivot { o.f(b); }
                o.n(p.meshes.len()); for m in &p.meshes { o.mesh(m); }
                o.n(p.did.len()); for d in &p.did { o.s(d); }
                o.f(p.left);
            }
        }
        let s = &self.shade;
        o.h(s.sig); o.f(s.reach); o.f(s.floor);
        o.n(s.opaque.len()); for m in &s.opaque { o.mesh(m); }
        o.n(s.out.len());
        for (m, g) in &s.out { o.mesh(m); o.n(g.len()); for t in g { for v in t { o.f(*v); } } }
        o.n(s.spots.len()); for (k, v) in &s.spots { o.n(*k as usize); o.f(*v); }
        store(slot, "work", o.end());
    }
}

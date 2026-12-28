//! One number for "this exact program": sources, dependency versions, compiler, target, flags.
use std::hash::Hasher;
fn walk(p: &std::path::Path, all: &mut Vec<std::path::PathBuf>) {
    if p.is_dir() { for e in std::fs::read_dir(p).unwrap() { walk(&e.unwrap().path(), all); } } else { all.push(p.into()); }
}
fn main() {
    let mut all = vec![];
    for p in ["src", "hot", "Cargo.lock", "Cargo.toml", "build.rs"] { println!("cargo:rerun-if-changed={p}"); walk(p.as_ref(), &mut all); }
    all.sort();
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for p in all { h.write(p.to_str().unwrap().as_bytes()); h.write(&std::fs::read(p).unwrap()); }
    h.write(&std::process::Command::new(std::env::var("RUSTC").unwrap()).arg("-vV").output().unwrap().stdout);
    for v in ["TARGET", "PROFILE", "OPT_LEVEL", "CARGO_ENCODED_RUSTFLAGS"] { h.write(std::env::var(v).unwrap_or_default().as_bytes()); }
    println!("cargo:rustc-env=CARVE_BUILD={}", h.finish());
}

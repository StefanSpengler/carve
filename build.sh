#!/bin/sh
# Smallest carve: also compiles Rust's standard library for size, without the crash backtrace code.
# Needs `rustup component add rust-src` once. Plain `cargo build --release` works too, about half as big again.
set -e
cd "$(dirname "$0")"
host=$(rustc -vV | sed -n 's/^host: //p')
# Bug reports then lack a line number; a plain cargo build has it.
export RUSTFLAGS="$RUSTFLAGS -Zlocation-detail=none"
RUSTC_BOOTSTRAP=1 cargo build --release --target "$host" -Zbuild-std=std,panic_abort -Zbuild-std-features=optimize_for_size
mkdir -p target/release
cp "target/$host/release/carve" target/release/carve.new
mv target/release/carve.new target/release/carve
ls -l target/release/carve | awk '{printf "target/release/carve: %.2f MB\n", $5 / 1e6}'

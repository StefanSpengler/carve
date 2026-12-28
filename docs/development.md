# Development

`./build.sh` makes the small binary. `cargo test --workspace --profile quick` runs the checks that live next to the code.

## On purpose

There is no library of ready-made props or pieces. Agents build everything from general shapes and commands, so nothing looks like it came from a kit.

## Files

| File | Job |
|---|---|
| `src/lang.rs` | Script language |
| `src/shapes.rs` | Shapes, bevel, smooth, bend and so on |
| `src/loft.rs` | Bodies through cross-sections |
| `src/check.rs` | Roblox checks, repair, reduce, split |
| `src/check/advice.rs` | Finds the script lines behind a warning and tries fixes |
| `src/rules.rs` | `expect` rules on the finished model |
| `src/send.rs` | Upload to Roblox through `curl` |
| `src/shade.rs`, `hot/` | Baked shading and its ray tracer |
| `src/cache.rs` | What a rebuild can reuse |
| `src/render.rs` | Software preview renderer |
| `src/compare.rs` | Comparison with a picture, PNG reader |
| `src/glb.rs` | GLB in and out |
| `src/app.rs`, `src/main.rs` | Receipt and command line |

## Dependencies

[manifold-rust](https://crates.io/crates/manifold-rust) (Apache-2.0) for booleans, [miniz_oxide](https://crates.io/crates/miniz_oxide) (MIT) for PNG compression. Both are pure Rust.

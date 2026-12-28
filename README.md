<h1 align="center">Carve</h1>

<p align="center">3D modeling for AI agents.<br>Text in, Roblox-ready model out.</p>

<br>

<p align="center"><img src="docs/img/models.webp" width="100%" alt="A tree, a homemade AI machine, a house, a robot, a desk with an old computer and a bicycle, all made with Carve"></p>

<p align="center"><sub>Every model here was written as text by an agent.</sub></p>

<br>

## Example

<img src="docs/img/mug.webp" align="right" width="215" alt="A red mug of coffee">

```
prop Mug
part Cup red pivot=bottom
cyl 1 2 sides=48 on 0 0 0
cut cyl 0.8 2 sides=48 on 0 0.2 0
bevel 0.06 seg=3
pipe 0.15 0.9,0.5,0 1.6,0.5,0 1.6,1.5,0 0.9,1.5,0 soft=0.4
expect holes 1

part Coffee brown
cyl 0.82 0.1 sides=48 on 0 1.5 0
```

## Start

You need [Rust](https://rustup.rs).

```bash
rustup component add rust-src
./build.sh
target/release/carve build examples/mug.carve -o mug.glb -p mug.png
```

You get the model, a picture to check it and a short receipt. `carve help` prints the whole manual, about 6 KB. An agent needs nothing else.

## Why

- **Small.** One 1.6 MB program in pure Rust. No window, no Blender.
- **Fast.** A shaded tree with 4,000 triangles takes 37 ms and 15 MB of memory.
- **Honest.** A broken model is never written. Errors name the line and often the fix.
- **Made for teams.** Several agents can build one model at the same time, each in its own file.

## Docs

[Modeling](docs/modeling.md) · [Into Roblox](docs/roblox.md) · [Development](docs/development.md)

## License

[MIT with the Commons Clause](LICENSE). Use it, change it, share it and build parts of it into your own app. Keep the license with it, and don't sell Carve itself or a product that is mostly Carve. Models you make with it are yours, to sell too.

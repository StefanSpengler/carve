# Modeling

`carve help` prints the whole language. This page explains what sits behind it.

Each `part` becomes one MeshPart with one colour and its own pivot. 1 unit = 1 stud, Y is up, front is -Z.

## Commands

| Command | What it does |
|---|---|
| `build prop.carve -o out.glb -p out.png` | Run a script (`-` reads stdin), check it, write the GLB, its Studio script and a picture |
| `view file.glb -p out.png` | Picture of any GLB or script. `--views`, `--close Part`, `--only Part`, `--cut y=1.5` |
| `build` or `view` with `--ref left=sheet.png@x,y,w,h` | Compare the model with a picture |
| `check file.glb` | Run the Roblox checks on any GLB |
| `fix in.glb -o out.glb --tris 5000` | Repair, reduce, or split a GLB |
| `send out.glb --at 0,5,0` | Upload to Roblox, wait for approval, print the line that places it |
| `studio` | Print the script that installs the Carve module in a Roblox place |
| `studio out.glb` | Print the one line that puts that model into the place |

Exit codes: 0 good, 1 script error, 2 geometry failed (nothing is written), 3 usage or file problem.

On a 10-core Apple laptop, medians of 5 with a preview: `examples/tree.carve` (4,022 triangles, shaded) takes 37 ms and 15 MB of RAM. Twelve test props together take 1.2 s to build, 0.4 s after changing one colour in each, and 0.05 s when nothing changed.

## Studs, materials and shading

`part Case #d9cfb4 mat=studs` puts the classic Roblox stud texture on a part, tinted by its colour. It is a texture, laid out from the middle of the part, so make parts an even number of studs wide, high and deep (the receipt says when one is not). The studs suit the size of the prop: 1 wide from 6 up, 0.5 from 3, 0.25 from 1.5 and 0.125 below that. `stud=0.5` on a part or the prop sets it by hand, for example for the windows of a house. `alpha=0.4` makes a part see-through; glass is 0.5 by itself. Other names (`metal`, `glass`, `neon`, `wood`, ...) are in `carve help`.

Soft shading is baked into the model: corners, undersides and places where parts meet get darker, in Roblox as well as in the preview. `shade=0` turns it off and `shade=1` is strongest, on one `part` or on the whole `prop`. Large flat faces get extra triangles where a gradient needs them. `prop Name tris=9000` caps the whole model: shading triangles go first, then shapes are simplified as far as nobody sees it. It is stored as grey vertex colours, so parts can still be recoloured in Studio.

`examples/computer.carve` uses all of this.

## Points and lists

`let Knee = 1,3,0.5` names a point and `let tail = 0,7,1 0,5,3 0,4,5` a list. Shapes that share a joint share its name, so moving the joint moves both. `tail+(0,1,0)` shifts every point, `Knee*(-1,1,1)` mirrors one, `tail[1.5]` lies halfway between two. They work wherever coordinates do, also as values of a `def`.

## Loft

`loft` makes one closed body through cross-sections: a car body, a leg, a bottle, a shoe. A section is a point with its width and height (`x,y,z,w,h`) or its radius (`x,y,z,r`); size 0 at an end makes a tip. `curve=1` rounds the way between them, `outline=` gives them another shape. For full control, each section can be a list of points of its own. `examples/loft.carve` shows all of them.

## Building from a picture

`--ref left=sheet.png@300,40,270,240` puts the picture, the model and the outline of the model on the picture next to each other. It prints how much of the two shapes overlaps, and what is missing or extra, with its place in studs. The first run finds the size and position by itself and prints them as `--fit left=430,263,10`. Pass that from then on, so that the scale stays put while the model grows. It compares outlines, so look at the picture for what lies inside them, like a wheel in front of a car body. It reads PNG files and expects a plain background.

## Working in teams

Several agents can write one model: `use walls.carve` adds another file, and each file also builds alone. `prop House tris=9000` keeps the whole model under a triangle limit, taking away first what shows least.

## Checks

Errors that block export: open or non-manifold edges, wrong winding, no volume or zero thickness, self-intersection, over 20,000 triangles that can not be reduced or split cleanly. Repairs are applied only when the result passes every check again, and each one is reported.

## Rebuilds

`build` remembers its last result for each output file, in the system's temporary folder (`~/.cache/carve-cache` on Linux). Only parts whose own lines, variables, defs or neighbours changed are worked out again, and the result is byte for byte what a first build gives. `CARVE_NO_CACHE=1` turns this off, `CARVE_CACHE=folder` moves it.

## Limits

- Two flush solids turned 45 degrees to each other can rarely leave a zero-width crack. The checks catch it and refuse or repair the part.
- Thin walls are sampled, so a very small one can be missed.

Not in version 1: rigging, UV unwrapping, image textures, baking, animation, sculpting, a GUI.

## Compared with headless Blender

| In Blender | Here |
|---|---|
| Scripts can fail and still exit 0 | Every failure has its own exit code, and no file is written |
| One error per run | All errors at once, with line numbers and "did you mean" |
| A boolean that misses does nothing, silently | A cut that removes nothing is an error that shows both boxes; `through` and `expect holes 2` check the result |
| Selection, modes, active object, context errors | None of these exist |
| Order of rotate and move changes the result | `rot` always turns a shape in place |
| Trigonometry for lids, planks, rivets and coins | `ring` copies along an arc and turns each copy, `drop` lands a shape on a surface and leans it, `scatter` spreads many, `round` softens any solid, `curve=1` bends a pipe smoothly, `inset` makes linings and panes, `under Roof` trims posts to a slope, `soft=` curves outlines and `round=` rounds their edges |
| A cut hits things it was not meant for | `group ... end` keeps a cut to the shapes inside it |
| Coordinates worked out in your head | `snap left Body` slides a shape until it touches, also on curves; `align top Body` and `center A,B` line it up; `Body.top`, `Leg1.right`, `me.h` measure what is already there; `on x y z` rests a shape on a point and `hang x y z` hangs it from one |
| Camera, lights and several renders to look once | One picture with four labelled views, sizes in studs and a grid |
| Every look and every edit costs a full run | A rebuild redoes only the parts that changed; the same script again takes about 2 ms |
| Extra renders to see details, then cleaning them up | The one picture adds close-ups of small spots by itself, and `--close Lid,Lock` picks them |
| No idea what an edit changed | The receipt lists what changed since the last build |
| Parts float or flicker and stills hide it | Hairline gaps and flickering faces are mended by up to 0.1 stud, and each mend is noted; warnings for the rest: floating parts, z-fighting, buried parts and thin walls |
| Warnings name a problem, not the place or the cure | They name the script lines, and a change that was tried and removed the warning |
| Whether a lid opens or a prop stands is checked by eye | `expect swing Lid 0 95 ...`, `stable`, `grounded`, `touching`, `apart`, `symmetric` and `tris` check it on every build |
| The preview flatters metal | Metal and glass reflect a sky like the default one in Studio |
| The export differs from the scene | The checks run on the GLB after reading it back |

# Into Roblox

**With an MCP (fastest).** Once per place, run what `carve studio` prints; it adds a small `Carve` module to ServerStorage. Then for each model:

1. Upload `out.glb` through Open Cloud.
2. Run the line that `carve studio out.glb` prints, with the asset id filled in and, if you like, a position. It inserts the model, finishes it and waits until it is loaded, so a screenshot straight after shows it.

On `examples/tree.carve`, placing it and getting a good screenshot took 4.6 s this way, against 19.7 s with the full script (one run each).

Or let `carve send out.glb` do step 1 and fill in the line. It needs an Open Cloud key with `asset:read` and `asset:write` in `ROBLOX_API_KEY`, and `ROBLOX_USER_ID` or `ROBLOX_GROUP_ID`. The key goes to the system's `curl` over stdin, so it is never shown or stored. If approval takes over a minute, it prints the `--resume` command to go on with, so nothing is uploaded twice. First real upload on 2026-12-27: a 430 KB truck with 21 parts was uploaded and approved in 3.9 s.

**By hand.** Nothing to install:

1. Bring `out.glb` into Workspace with File > Import and the default Scale Unit (Studs). Keep the model's name the same as `prop`.
2. Run `out.luau`, which `build` writes beside the GLB, in the command bar.

The finishing step is needed because Roblox drops part colours, materials and pivots and wraps each MeshPart in its own Model. The script restores colours, materials and pivots, names and anchors the parts, and first checks every size and position. If something is off it says what and changes nothing.

What a real Open Cloud import did with a test model on 2026-12-27:

| | Result |
|---|---|
| Size, shape, spacing | Kept, 1 unit = 1 stud |
| Direction | Turned half a turn around Y, so the exporter now turns the file the other way |
| `baseColorFactor` | Ignored, part arrives grey; the script sets it |
| Vertex colours | Kept, and multiplied by the part's colour, so they carry the shading |
| Pivots | Lost; the script sets them |

A second import, with the turned file and the script, matched native parts in size, direction, colours and pivots. **Not yet checked:** the File > Import window.

For `mat=studs` the script adds a `MaterialVariant` called `CarveStuds` to MaterialService, and one like `CarveStuds_0.25` for each other stud width. Copy them along when moving a model to another place. Its picture is a free Creator Store image (6348166067) by another creator, so it could disappear one day; change `ColorMap` on `CarveStuds` to use your own. `examples/computer.carve` was imported this way on 2026-12-27: all 14 parts passed the script's checks, with studs and shading showing in Studio.

`--unit meter` is for the Meters setting (1 stud = 0.28 m).

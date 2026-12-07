# GigaVox

Experimental open-source multiresolution voxel engine and interactive sandbox/editor. Long-term goal: massive editable worlds, fine voxel assets, beautiful lighting and physically interactive matter, inspired by John Lin's demonstrations. Current implementation is an adaptive CPU octree world and packed GPU voxel raycaster.

## Project documents
- [Vision](VISION.md) — priorities and The Living Forest showcase.
- [Architecture](ARCHITECTURE.md) — current baseline, proposed modular volume framework and historical decisions.
- [Roadmap](ROADMAP.md) — dependency-driven milestones and acceptance gates.
- [Design principles](DESIGN_PRINCIPLES.md) — invariants for future implementation.
- [Research notebook](RESEARCH.md) — candidate techniques and experiments.
- [Development log](DEVLOG.md) — implementation history and user validation.

## Spring Ravine

Run `cargo run --release --locked --bin viewer`. This branch opens in a 48 × 48 m ravine with a winding channel, rock arch and wooded banks. All solid surfaces use 6.25 cm voxels. The design reference is John Lin’s [Waterfalls, Rivers and Tunnels](https://www.youtube.com/watch?v=1R5WFZk86kE).

Press **I** to visit the ledge. The spring feeds an 8 m simulation volume using 25 cm water cells. Carve into the bank or place blocks in the channel to change the flow. **F1** returns to the walking viewpoint and **P** toggles walking. Press **T** and left-click on a fresh level to sever a trunk. Watch the crown fall and rotate against the bank, then aim at it and **middle-click** to grab it. Move or look around to carry it and **middle-click again** to throw it. **Esc** releases the held body when releasing the mouse. Try the same sequence with a supported span of ordinary terrain blocks. Grass is decorative.

Any cut can detach a face-connected piece of terrain once its last path to bedrock is gone. For the limestone arch, clear its contacts with the banks as well as the rock under its feet. Chips, trunks, and large stone sections use the same extraction path. The viewer supports 64 live pieces, a maximum span of 16 m per piece, and a shared 32 MiB body mesh budget. A cut that would exceed capacity is rolled back. Parts that reach the loaded terrain boundary are treated as supported until their connections can be checked. Moving bodies collide with terrain and each other. Left-click to carve a moving piece. Hold **Alt** while carrying it to steady the grip point and aim the brush elsewhere. Use **Z** to shrink the brush for a notch. Cut through the remaining connection to split the piece. The fragment nearest the grip stays in hand. Middle-click again to throw it at the other fragment.

At **I**, drop a cut log in the channel. Wood responds to buoyancy and local flow. Moving solids block occupied water cells and the brook can route around them. Contacts use voxel samples and the water uses its existing 25 cm lattice. Walking on moving bodies remains future work. Terrain brush edits save to `spring-ravine.save`. Body poses and automatic terrain extraction are session-local, so on reload the viewer checks saved cuts and recreates disconnected pieces at their original positions. Water starts flowing from the spring on each launch. Older sections below describe earlier experiments.

### Start a fresh world

Close the viewer, then rename `spring-ravine.save` in the directory where you launched it. For example, in PowerShell use `Rename-Item spring-ravine.save spring-ravine.backup.save`. Launch the viewer again to generate a fresh ravine. To keep multiple worlds, set `GIGAVOX_SAVE` to a different filename before launch.

Detached pieces keep their original per-voxel colors as they move. Terrain generates its color from a palette and position. Each moving voxel stores its color separately from its material ID.

## Windows setup
Install Git, Rust via rustup (stable MSVC toolchain), and Visual Studio Build Tools with Desktop development with C++ and Windows SDK. VS Code with rust-analyzer is optional.

```powershell
cargo test
cargo run --release --bin viewer
```

`cargo run --release` still launches the CPU demo.

## Viewer controls
| Control | Action |
|---|---|
| Tab | Switch between orbit and free flight |
| F1 | Visit the terrain detail plot |
| P | Toggle walking from free flight |
| WASD, Q/E | Move, descend/ascend in flight |
| Shift, scroll | Sprint or boost, adjust flight speed |
| 1–5 | Select material (5 = luminous) |
| Left/right click | Remove/place |
| Z/X | Smaller/larger brush (0.0625–8 m) |
| G | Aligned/flexible brush |
| C/V | Adjust tangential snapping in flexible mode |
| F2 | Toggle VSync if supported |
| F3 | Toggle reference traversal |
| F4 | Toggle streaming (Horizon II) |
| F5/F6 | Decrease/increase resident terrain width |
| F7/F8/F9/F10 | Visit/rotate/hide or show/select next exhibit |
| F11 | Cycle object detail |
| H | Cycle sun shadow reach (off/64/256/1024 m) |
| J | Cycle ambient occlusion ray count (0/2/4/8) |
| K/L | Rotate sun azimuth / cycle elevation |
| Space | Jump while walking, or pause orbit |
| Esc | Release mouse or exit |

The title displays region, streaming status, edit bytes and other diagnostics. Streaming maintains a moving window of 128 m regions, adjustable from 2 to 16 regions per axis (256–2048 m width). Accepted edits are replayed when returning during the same running session; not saved to disk. Region swaps can hitch. The experimental `GIGAVOX_TIGHT_ARENA` environment variable removes initial arena headroom for growth testing.

For previous milestone controls and validation details, see DEVLOG.md. The project is experimental; proposed capabilities are not claims of current functionality.

Matter Framework II: CPU demo now includes a transformed local microvoxel object, optional color/normal channels and mass calculation. Viewer F5/F6 decrease/increase resident terrain width in two-tile increments (2–16 tiles per axis); F4 controls streaming. Title shows active and requested width; console reports resident geometry and arena usage. Larger settings may take longer to load and cause significant integration hitches. Object rendering and physics remain planned.

Micro Matter I: F7 visits the independent crystal exhibit, F8 rotates it by 22.5 degrees, F9 toggles visibility. Left-click removes individual 1.5625 cm samples when aiming at the exhibit. Right-click does not place on the exhibit. Terrain generation v2 uses seeded gradient noise. Single demonstration asset remains resident; no physics, disk saves or multiple-object rendering yet. See [Lin research dossier](LIN_RESEARCH.md).

Micro Matter II: three crystal exhibits at 32³, 64³ and 128³ per metre. F10 selects next, F7 visits selected, F8 rotates selected, F9 toggles all. Left-click carves nearest visible object and uploads one 4-byte packed sample. Title reports selected object. Dense asset arena is experimental; no compressed detail modes yet.

Micro Matter III: sparse colored object hierarchy and 256^3 amber exhibit (3.90625 mm). F11 cycles Native, 32/m, 16/m, 8/m object detail; original samples and edits remain intact. Editing requires Native detail, or hide exhibits with F9 to edit terrain. F3 compares hierarchical vs reference traversal. Startup reports sparse and dense GPU payloads; object removals report sample/summary bytes uploaded. CPU source remains dense, terrain resolution unchanged.

Living Light I: real-time hard sunlight shadows and short-range ray-sampled ambient occlusion query both terrain and independent objects. Use H/J to disable or adjust effects separately. K/L change sunlight direction; material 5 is self-emissive but does not illuminate neighboring surfaces yet. Default shadows 256 m and AO 2 rays. Range is bounded by loaded geometry. GPU validation and timing pending.

Voxel Artistry I: six selectable exhibits (three crystals, branching tree, mossy rock, fern). F10 selects next, F7 visits selected. All natural assets share 15.625 mm pitch; tree has 4 m cubic bounds. Existing shadow/AO, local carving, rotation and object detail controls apply. Natural assets form a fixed demonstration garden; no world-wide detailed vegetation scatter or asset streaming yet. See roadmap for staged soft shadows, indirect illumination and temporal accumulation before path tracing.

World Foundation I: incoming terrain is integrated into the existing GPU node arena, preserving overlapping roots; console reports worker time, integration time and node/page upload bytes. Full page table upload and main-thread integration remain, and GPU growth still requires a full node upload. No control changes. This is a preparatory scalability slice, not yet distance-based world LOD.

### World Detail I terrain test

Run `cargo run --locked --release --bin viewer` and press F1 to fly to the plot near world origin. The central 8 × 8 m uses 6.25 cm terrain samples. A 25 cm band extends to 32 × 32 m, followed by a 50 cm band out to 64 × 64 m. Beyond the plot, generated terrain uses the original 1 m samples. Fly close to the ground and out across a band to compare the slopes and silhouettes. The bands are fixed in world space for this test.

Use Z to select a 0.0625 m brush and try carving or placing across the x=0 or z=0 tile boundary. Fly far enough to unload the plot, then use F1 to return with streaming enabled. After streaming reports Ready, check both the placement and the carved space. Edits are retained during the session. The test uses the existing free-flight camera, terrain grid, and streaming path.

### Walking mode

Press F1, then P once the terrain is ready. The collision capsule is 2 m from soles to top, the height of two original 1 m blocks. The eye is at 1.7 m. Walk with WASD, sprint with Shift, and jump with Space. The player automatically steps up ledges up to 25 cm. To feel the scale, try walking over four 6.25 cm voxels stacked as a step, then compare that with a 1 m wall. Press P again to resume flying from the same position.

Walking uses a 6 m editing reach and prevents placing a block inside the capsule. Collision covers terrain, including edits, while the separate microvoxel exhibits remain pass-through. Walking pauses during the terrain snapshot handoff and stays within the loaded region.

World Foundation II: terrain integration/encoding now runs on a worker while the old GPU snapshot stays visible. Incoming data uploads in batches of at most 4 MiB/64 writes per redraw, then the new node/page buffers publish together. This retains a second GPU arena/page pair and copies the active node prefix on GPU each transition. Editing is temporarily paused during Integrating/Uploading (not Generating); F4 completes an in-flight handoff then stops. Console reports worker phase timings, GPU copy bytes and maximum upload batch CPU time. No visual or LOD changes; performance validation pending.

## Living Forest prototype

Run `cargo run --locked --release --bin viewer` from this branch. Press **F1** for the clearing and **P** to walk. Follow the opening between the pines, or fly out over the canopy. Distance-based terrain sampling starts disabled. **F12** toggles it for comparison. When enabled, the rendered cells grow to 1, 4, and 8 m beyond approximately 32, 64, and 128 m. Walking and close-up editing use the original terrain. Free-flight edit reach is 24 m while distance LOD is on.

- **Terrain edits** — Carve and place near the clearing, press **Ctrl+S**, then exit and relaunch from the same directory. The viewer also saves terrain edits on normal exit. The versioned journal stores accepted edits in `living-forest.save`. Set `GIGAVOX_SAVE` to use a separate file for experiments.
- **Pine** — Press **T** and left-click once on a fresh world. The shortcut lines up a half-metre cut across the trunk. The detached crown settles onto the stump. Cut lower or remove the stump to give it farther to drop. A crown touching a neighbouring grounded tree can stay supported.
- **Meadow** — From **F1**, walk forward into the grass patch. Wind moves the blade tips in discrete voxel steps. Dig beneath a clump to remove its roots. Exposed stone shows grain and layers on freshly cut faces.
- **Suspended log** — Press **U**. The crosshair aims at the wooden support beneath the log and the brush changes to 0.5 m. Left-click to cut away the support. The log falls vertically onto the terrain, including any steps you build below it.
- **Reservoir** — Press **I**. Left-click the earthen bank at the crosshair with the 0.5 m brush to open an outlet. Water moves down into the catchment. Adding material back across the outlet closes it.

Aim directly at the log and left-click to carve individual 12.5 cm voxels. Terrain contact follows its remaining underside. The log keeps its orientation, and its carvings last for the session. The pool moves fixed-volume 0.5 m cells inside a closed simulation domain. Saves preserve terrain edits, including the opened bank and cut support. The simulations restart against the saved terrain. Distant render sampling uses representative point samples and can change thin silhouettes. The current resident-window memory budget still applies.

### Ravine tools and camera water

Run `cargo run --release --bin viewer`. The bottom-right **Ravine tools** window opens with the pointer free. Escape switches between pointer aiming and mouse look. Under **Tools**, choose a material and brush size for the chisel, or select **Spray water** and hold the left mouse button over the scene. In mouse look, spray follows the crosshair. **Commands** includes camera destinations, walking, lighting and terrain saving.

For a repeatable water experiment, visit the spring using **Commands**, disable **Spring source** under **Water**, and clear the particle water. Spray into a hollow, then chisel an outlet below the waterline. The water panel shows simulated litres and CPU time per step. Moving water uses MLS-MPM on a 25 cm transfer grid at 120 Hz. Resting water occupies 6.25 cm terrain cells. A moving jet wakes nearby resting water before the grid transfer, and a submerged outlet releases parcels according to the height of water above it. The combined budget is 8,000 L in a 64 m cube around the ravine. Water leaving the cube drains. Particle water collides with editable terrain and lasts for the current session. The earlier grid brook, including its rigid-body interaction, remains selectable under **Water**.

### Water demo

Run `cargo run --release --bin viewer -- --water-demo` for a temporary four-metre channel containing 250 L behind a wooden gate. With the default chisel, click the top of the wooden gate once and watch the front advance down the channel. Select **Spray water** and aim a short burst along the pool. Restart the command to reset the experiment. The demo uses its own in-memory terrain and water. Run the viewer without the flag for the saved ravine.

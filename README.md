# GigaVox
Experimental open-source multiresolution voxel engine. Currently an experimental interactive GPU voxel sandbox. Gigascale prototype: 256³ bounded terrain, sparse GPU bricks, uniform-page compression and empty-region skipping.

See [vision](VISION.md), [architecture](ARCHITECTURE.md), [roadmap](ROADMAP.md) and [devlog](DEVLOG.md).

## Windows setup
Install Git, Rust via rustup (stable MSVC toolchain), and Visual Studio Build Tools with Desktop development with C++ and Windows SDK. VS Code with rust-analyzer is optional.

```powershell
cargo test
cargo run --release --bin viewer
```
Tab toggles free flight; WASD moves, Q/E descends/ascends, Shift boosts, scroll changes speed, 1–4 selects materials, left/right click removes/places, F2 toggles VSync if supported, Esc releases the mouse or exits. Space pauses orbit. `cargo run --release` still launches the CPU demo. Latest Gigascale changes await local verification. No streaming, saves, physics or true adaptive cell sizes yet.

Adaptive Matter I controls: Z/X decrease/increase aligned edit cell size (1, 2, 4, 8 finest units). Coarse removal replaces the selected aligned cube; placement adds an adjacent aligned cube only if entirely empty. F3 toggles reference traversal. This update awaits local testing.

Adaptive Matter II supersedes the previous brush scale: Z/X selects 0.25–8 m, starting at 1 m. The landscape keeps its physical size. Scroll down to slow flight for precision sculpting. GPU traversal now samples adaptive octree leaves. This prototype rebuilds the GPU arena after edits and awaits Windows validation.

Adaptive Matter III: title bar `edit N B` reports the raw GPU payload of the last successful edit. The GPU cache now updates only the affected root, with reusable node groups. Controls unchanged; Windows testing pending.

Flexible construction: G toggles aligned/flexible mode. In flexible mode C/V decrease/increase tangential snap interval (minimum 0.25 m, effective maximum brush size). Z/X still adjusts brush size. Right-click attaches to the hit face without overwriting geometry; left-click removes inward from that face. Selection tint previews removal. Existing world bounds still apply. New update awaits local testing.

Beyond the Horizon I: explore a 512 × 512 m landscape with sixteen 128 m regions, including negative world coordinates. Title shows current camera region. All regions are generated at startup; outer boundaries and fixed residency still apply. Existing controls unchanged.

Beyond the Horizon II: enter free flight with Tab and fly beyond the old island. F4 toggles automatic streaming; title shows Ready/Loading/Off. Terrain regenerates and accepted edits are replayed when returning during the same session. World window remains 512 m square; horizontal camera travel currently capped at ±32,768 m. Region swaps can hitch; disk saves and LOD are not implemented.

# Development journal
## 2026-12-01 — Foundation
Founder confirmed configurable voxel aesthetics, sandbox/editor with first-person exploration and procedural worlds, broad hardware scaling and adjustable game-oriented physics. Initial Rust core is proposed as a dependency-free reference baseline. GPU rendering, true adaptive storage, physics and audio are not implemented. Local Windows and GPU testing pending.

## GPU viewer experiment
Founder reports successful CPU executable with expected output on Windows. Unit-test output not independently confirmed. Added a native orbit viewer with fragment-shader DDA over a 32^3 dense GPU reference grid populated from sparse CPU bricks. Uses older pinned wgpu 0.19/winit 0.29 APIs as a provisional baseline; upgrade after validation. GPU build and shader validation pending. No sparse GPU traversal, editing, shadows or free-flight yet.

## First GPU validation — user report
Windows 11 / RTX 5090: compilation, adapter detection, window, terrain, stone structure, orbit, pause/resume, resize, minimize/restore and Escape exit all passed. Reported 180 FPS; resolution, present mode and GPU timings not measured. This is a smoke test, not an uncapped benchmark. Next: first-person free-flight camera and interactive editing. No unit-test output separately verified.

## Interactive viewer
Added Tab-toggle free flight, raw mouse look, WASD/E/Q, Shift boost, scroll speed, material keys 1–4, crosshair and selected voxel tint. Left removes; right places in preceding empty cell. CPU DDA picking tests added; edits update authoritative sparse CPU world and upload only one 4-byte GPU cell. Existing orbit mode retained. Prototype limited to 32^3, no collisions or persistence. Compilation and Windows mouse capture testing pending.

## Interactive sandbox validation — user report
All 16 checks passed: compilation and unit tests, orbit, free flight, mouse look, WASD, vertical movement, boost, scroll speed, crosshair, selection tint, removal, placement, all materials, Escape capture release, Alt-Tab and resize. Reported 180 FPS at 1920x1017 on RTX 5090. No issues reported. FPS may be presentation-limited; this is not a GPU timing benchmark. Next: sparse GPU brick representation and hierarchical traversal.

## Sparse GPU prototype
128^3 bounded terrain, 8^3 bricks, 16^3 dense page table, GPU pool with 512 extra slots (bounded by page count), slot reuse and incremental updates. Empty brick traversal jumps to next brick boundary; CPU picking remains cell DDA. F2 toggles FIFO/Immediate if supported. Title shows active bricks and presentation mode; terminal reports reserved GPU payload. No GPU timestamps yet. Pool capacity exhaustion rejects edits; no streaming, mixed resolution or automatic pool growth yet. Build, shader and visual regression testing pending; check seams and grazing rays.

## Sparse GPU validation — user report
All 12 checks passed, including unit tests, terrain, visible seams/holes, camera, picking, edits across brick boundaries, VSync toggling and resizing/capture. RTX 5090, NVIDIA driver 591.44, Vulkan. VSync 180 FPS; uncapped over 3500 FPS, resolution not supplied. 729 active / 1241 reserved bricks; GPU pool plus page table 2,557,952 bytes. Dense equivalent 8,388,608 bytes; reserved sparse payload reduction 69.5%. No issues observed. FPS is user-reported throughput, not a timestamp measurement; no controlled dense-vs-sparse speed comparison yet. Next: reproducible benchmarks, GPU timestamps and scalable hierarchy.

## Gigascale — compressed landscape prototype
256³ addressable volume (16,777,216 cells), deterministic valley with ridges and trees. Uniform GPU pages encode a material directly; mixed bricks allocated from a bounded reusable pool. Added 32³ occupancy counts to skip larger empty regions, and direct sparse CPU brick iteration instead of scanning the full volume during GPU initialization. Edits split and recompress uniform GPU pages; regression tests cover allocation/reuse and split/merge. Picking bounds and orbit expanded; existing controls retained. CPU storage remains fixed-resolution; no streaming or true mixed-size cells yet. Full-brick edit uploads are a temporary correctness-first choice. Compilation, shader validation and visual tests pending.

## Gigascale validation — user report
All nine checks passed: compilation and unit tests, valley/hills, trees, no visible holes/flicker, flight controls, rock removal/replacement, cross-brick building and VSync. RTX 5090 / Vulkan / driver 591.44. 5696 active CPU/GPU bricks, 3386 uniform, 2310 mixed, 4358 mixed-slot capacity; GPU reserved voxel payload including page tables 9,058,304 bytes (8.64 MiB), versus 64 MiB dense u32 baseline (86.5% reduction). No issues reported; FPS not supplied. Split/merge unit tests passed per user report; exact runtime transition counters not measured. Next: adaptive geometry and variable-size editing, with region addressing/streaming to follow.

## World boundary artifact — user report and candidate fix
Screenshot shows clipped/fuzzy outer terrain edge at 1920x1017, 180 FPS VSync. Suspected slab entry rounding and incorrect first-hit normal; exact cause unconfirmed. Snap ray entry to known outer face after positive slab interval, use direction-aware cell selection and set entry normal. CPU picking mirrors entry change; tests cover six faces and a grazing ray. F3 switches hierarchical skipping off/on using same sparse storage and shader shading to isolate traversal artifacts. No antialiasing yet; normal pixel stair-stepping can remain. Patch uncompiled and needs Windows visual regression test before adaptive geometry work.

## Boundary validation and Adaptive Matter I
User confirms outer-edge issue fixed. CPU world now stores sparse 8³ roots as octrees with material leaves at levels 0–3; aligned coarse edits replace subtrees, fine edits split leaves, identical children merge. GPU cache remains existing brick format with expansion on upload; coarse edits affect one aligned brick or subregion. Z/X adjust brush edge 1/2/4/8 finest units; left removes aligned volume, right adds adjacent aligned cube only if empty. Selection highlights affected removal volume. Title reports CPU node count (not byte memory). Added split/merge and CPU/GPU cache agreement tests. New code uncompiled; visual and test validation pending. No sub-unit geometry, cross-root merging, LOD or streaming yet.

## Adaptive Matter I validation — user report
All 12 checks passed, including compilation and unit tests, landscape, world boundary, brush sizes, selection, coarse/fine removal and placement, node merging, non-overwriting placement, camera and visual correctness. User reported dead_code warning for Pool::edit wrapper used only by tests. Removed wrapper and migrated tests to edit_cell(..., 0, ...); cleanup build awaits verification. Next: finer geometry and region-local GPU addressing.

## Adaptive Matter II — quarter-metre geometry
Finest coordinate grid now four units per metre. Existing 256 m landscape is generated at level 2 (one metre) and roots remain eight metres wide, with six adaptive levels. GPU nodes encoded as contiguous groups of eight child words, leaf high bit and material ID, zero air. Shader traverses the adaptive hierarchy and skips empty leaves; CPU picking uses finest-grid DDA. Z/X selects 0.25, 0.5, 1, 2, 4, 8 m; default 1 m. Current implementation rebuilds and uploads packed GPU arena on edits, with bounded reserve and rollback if full. This is intentionally temporary; incremental allocation is next. Tests and GPU execution pending; warning cleanup not separately verified. No streaming or automatic render LOD yet.

## Adaptive Matter II validation — user report
13 of 14 checks passed, including warning-free compilation, unit tests, all brush scales, quarter-metre editing, mixed-scale geometry, merge behavior, boundary correction and slow flight. F3 comparison not confirmed: user saw no visible change, which is expected if modes agree; title/terminal mode switch not yet confirmed. RTX 5090 / Vulkan / driver 591.44. 5696 roots, 3386 uniform, 425537 GPU node words, 1,835,268 bytes used including page tables; reserved node arena 4,194,304 bytes plus 133,120 bytes page tables. No other issues reported. Next: incremental GPU node allocation and region-local addressing.

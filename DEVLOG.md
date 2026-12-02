# Development journal
## 2026-12-01 — Foundation
Founder confirmed configurable voxel aesthetics, sandbox/editor with first-person exploration and procedural worlds, broad hardware scaling and adjustable game-oriented physics. Initial Rust core is proposed as a dependency-free reference baseline. GPU rendering, true adaptive storage, physics and audio are not implemented. Local Windows and GPU testing pending.

## GPU viewer experiment
Founder reports successful CPU executable with expected output on Windows. Unit-test output not independently confirmed. Added a native orbit viewer with fragment-shader DDA over a 32^3 dense GPU reference grid populated from sparse CPU bricks. Uses older pinned wgpu 0.19/winit 0.29 APIs as a provisional baseline; upgrade after validation. GPU build and shader validation pending. No sparse GPU traversal, editing, shadows or free-flight yet.

## First GPU validation — user report
Windows 11 / RTX 5090: compilation, adapter detection, window, terrain, stone structure, orbit, pause/resume, resize, minimize/restore and Escape exit all passed. Reported 180 FPS; resolution, present mode and GPU timings not measured. This is a smoke test, not an uncapped benchmark. Next: first-person free-flight camera and interactive editing. No unit-test output separately verified.

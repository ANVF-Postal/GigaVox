# GigaVox roadmap

Status: proposed dependency-driven roadmap, 2026-12-02. Order is flexible where dependencies allow. Each milestone should deliver a runnable slice, regression tests and an explicit acceptance gate. See VISION.md, ARCHITECTURE.md, DESIGN_PRINCIPLES.md and RESEARCH.md.

## 0. Stabilize the baseline — immediate
- First Light, Gigascale, Adaptive Matter I–III, Creative Freedom, Horizon I and Dynamic Arena have user validation in DEVLOG.md.
- Horizon II is committed, not yet compiled or runtime-tested by the user. Verify moving-window rendering, negative coordinates, edit replay and memory behavior before layering disruptive changes onto it.
- Track streaming integration hitches and tight-arena editing stutter; profile before optimizing. Add focused diagnostics for failures rather than broad repetitive benchmark exercises.
- Preserve the validated reference path; keep experimental work isolated until its tests pass.

Gate: warning-free build, unit tests, exploration/return test with construction and excavation, no known geometry corruption. Record any remaining performance limitations.

## 1. Matter Framework I — next implementation
Small concrete interfaces, not an all-purpose abstract framework.
- Define explicit volume descriptors (bounds, resolution, coordinate frame, supported channels), read access and bounded edit operations.
- Adapt existing World as authoritative material/occupancy storage; do not rewrite renderer or change physical units yet.
- Introduce material definitions with stable IDs, air semantics and optional defaults for visual/physical properties.
- Define dirty regions and revisioned change batches; keep CPU edit transactions atomic and GPU cache derivation explicit.
- Implement a bounded dense working volume and exact conversion in both directions for material/occupancy, including negative origins and air.
- Keep existing viewer operational. No new dependencies unless justified.

Gate: existing tests plus equivalence of dense and adaptive samples, round-trip conversion, cross-boundary edits, invalid bounds rejection, and no loss of authoritative geometry. Demonstrate two real consumers of the interfaces before generalizing them further.

## 2. Micro Matter — early
- Prototype independent local volumes at 6.25 cm, 3.125 cm and 1.5625 cm candidate voxel pitches without globally refining terrain.
- Establish stable local-to-world transforms, conservative bounds, material/color channels and exact local edits.
- Render one microvoxel asset in the sandbox; then add multiple instances and ray picking.
- Compare packed octrees, occupancy-masked bricks and wide trees on identical scenes. Keep reference renderer.
- Separate simulation resolution from storage/render resolution.

Gate: an independently translated and rotated detailed asset renders and picks correctly; no global fine-grid allocation; conversions preserve supported attributes. Measure representative memory and traversal costs.

## 3. Living Light and Voxel Artistry — parallel early visual tracks
- Material palette, per-voxel color and optional normals; distinguish geometric from shading normals.
- Add direct shadows, ambient occlusion and emissive materials, then temporal accumulation/denoising and indirect-light experiments.
- Build a deterministic procedural vegetation generator and simple voxel asset import pipeline with explicit scale, occupancy and material rules.
- Generate a detailed tree, rock and grass patch; then integrate terrain scatter, variation and instancing.
- Add distance-aware asset representation and test edits, moving objects and lighting invalidation.

Gate: reproducible comparison scene that looks materially closer to the Living Forest target, with editable assets and measured frame times. Full global illumination is not required for initial progress.

## 4. Physical Matter — early after local volumes
- Independent object IDs, poses, velocities, bounds and static/dynamic ownership.
- Broad phase and conservative collision queries; use fixed timestep and existing physics library where suitable after evaluation.
- One voxel body falls onto terrain; test rotation, stacking, sleeping and collision after an edit.
- Prototype connectivity detection and detach a disconnected piece, preserving mass/material and geometry. Use simpler collision proxies first.
- Add bounded debris and destruction workloads; later investigate fracture, joints, deformation and structural support.

Gate: controlled falling/stacking scene and repeatable detach test, no lost matter during ownership transfer, no physics assumptions tied to renderer format. Game-oriented rather than engineering-grade simulation.

## 5. Living Worlds — simulation research
Start a small water experiment once active tiles and geometry queries exist; do not require completed rigid-body destruction to test a standalone fluid box.
- Separate dense/sparse active simulation tiles, scalar/vector channels, boundary conditions and fixed simulation timestep.
- Prototype a conservative gravity-driven liquid in a bounded container; then exchange flux across tiles and handle terrain edits.
- Compare grid/particle/heightfield approaches by required behavior, conservation, stability and cost.
- Extend to granular material and vegetation motion. Couple to rigid bodies only after standalone solvers are stable.
- Audio: sound events and basic spatial playback can begin earlier; add HRTF, obstruction and dynamic reverb using independent acoustic proxies.

Gate: reproducible conservation/stability tests, bounded active memory, clear behavior at unloaded boundaries; no claim of realistic fluids from a visual effect alone.

## 6. The Living Forest — integrated showcase
Combine streaming, detailed foliage/assets, microvoxel editing, lighting and basic physical objects into one coherent explorable scene. Include save/load of edited terrain and assets, approachable controls and settings. Assess visual quality through screenshots and exploration, and performance through frame-time distributions, memory budgets and representative edit/physics workloads. See VISION.md.

## 7. Beyond the Horizon — scalability and persistence (ongoing)
- Incremental region residency and uploads; bounded worker scheduling, cancellation, priority and cache budgets.
- Versioned disk persistence with generator version, seed, journal compaction, crash-safe writes and round-trip tests.
- Camera-relative precision and origin rebasing; horizontal and vertical scalability.
- Rendering LOD with conservative coverage, transitions and preservation of fine edits; independently adjustable simulation LOD.
- Hardware-aware geometry budgets, multiple GPU arenas and clear fallback modes.
- These improvements proceed when required by earlier slices; do not defer correctness or save safety until the showcase.

## 8. Later extensions
Advanced GI and atmosphere, complex fluid/rigid coupling, granular and deformable objects, dynamic vegetation, acoustic propagation, scripting/modding, richer editor, multiplayer research. Multiplayer is intentionally late; stable identifiers and explicit mutation boundaries are useful now but do not imply deterministic network replication.

## Development rhythm
Plan the next one or two slices, implement a small vertical feature, verify, then revise. Keep unit tests and manual regression checks proportional to risk. Report build/runtime validation status separately from implementation status. Do not equate an unchecked item with a completed feature or an extrapolation with a benchmark.


### Distance-tiered world detail — founder proposal (2026-12-03)
Use increasingly coarse representations of chunks as distance from the camera increases, so the apparent horizon can extend far beyond the full-detail resident area. Example research tiers (not fixed shipping thresholds): native detail near the player, 2x/4x/8x larger cells in successive bands, coarse distant terrain/impostors at the horizon. Select tiers using projected screen-space error, distance and hardware budgets; use hysteresis, asynchronous generation, stable priorities and transition handling to avoid flicker and seams. A distant representation is a derived cache, not a destructive edit to the source; keep generator seed/version and fine edit journal authoritative. Promote a chunk before precise interaction or simulation, and preserve edits on demotion/promotion. Integrate object/vegetation detail, shadow caster detail, streaming and fog independently. Conservative occupancy can over-thicken geometry; compare coverage and representative materials, preserve silhouettes, test adjoining levels and signed tile boundaries. Record CPU/GPU bytes, upload time, generation cost and frame-time percentiles. Do not load the entire horizon at native microvoxel pitch; do not promise a view distance before measuring. This is a future scalability milestone, not implemented by Living Light I.

### Lighting sequence — explicit acceptance gates
Living Light I (hard shadows, AO and self-emission) validated. Voxel Artistry I supplies natural reference geometry. Follow with independently selectable soft sunlight shadows, then single-bounce indirect illumination including emissive transport and color bleeding, then temporal accumulation with camera/edit/stream/pose invalidation and denoising. Only after those steps expand to optional multi-bounce path tracing, with a portable fallback and separate hardware acceleration research. Keep each effect independently testable; no existing milestone is superseded by path tracing. Incremental streaming, coherent distance-tiered LOD, detail-independent editing, physics and fluids remain outstanding.

### Near-term integration pivot — after Voxel Artistry I validation
Replace the earlier tentative milestone ordering with an integration-first sequence. 1) Beyond the Horizon III / World Foundation: split viewer responsibilities, introduce explicit region/asset residency and revisioned derived caches; instrument and reduce full-window integration hitches. 2) World detail vertical slice: parameterized hierarchical terrain with one candidate fine authored pitch in a bounded near-player test region, coarse distance tiers generated directly, signed boundaries, deterministic regeneration, fine edits preserved across promotion/demotion; no world-wide dense microvoxel allocation. Retain reference traversal and old terrain mode until equivalence/regression tests pass. 3) Voxel Artistry II: shared asset definitions and instance IDs, spatial acceleration, deterministic terrain scatter, per-instance edit ownership/copy-on-write, varied species and palettes, independent LOD and streaming. 4) Living Motion I: fixed-time wind animation of grass and branch groups, stable deterministic phases; common animated transforms for rendering/shadows and explicit picking/collision policy; separately prototype animated emissive fire (not a combustion solver). Test lighting-history invalidation with moving geometry. 5) Continue Living Light II soft shadows, III indirect illumination and emissive transport, IV temporal accumulation/denoising, V optional multi-bounce path tracing; these remain ordered dependencies even if small experiments run in parallel. Physical Matter, fluids, persistence, audio and broader hardware scalability remain in roadmap. Gate for the first integrated world: explore a generated forest across multiple LOD tiers, edit a fine region, leave/return, preserve edits and test seamless transitions; report memory/frame times and distinguish authored pitch from displayed LOD. Avoid expanding the fixed exhibit descriptor list as a substitute for spatial world infrastructure. Initial terrain pitch, tier thresholds and animation algorithms remain research decisions, not promises.

### Living Forest branch priorities

Use the clearing as the acceptance scene before extending the horizon. The next physics milestone is a single pine that can be cut, tip under gravity, strike uneven ground, and be cut again while it moves. Terrain and moving bodies need the same brush and material semantics, including splitting a body after a second cut and restoring its pose and edits on reload. The current vertical settling pass provides a repeatable connectivity fixture.

For vegetation, judge the scene from the 1.7 m walking eye height. Extend the grass experiment into several densities along the clearing edge, add branch motion with stable voxel silhouettes, and check freshly exposed rock under moving shadows. Revisit distant LOD when increasing render distance becomes the goal.

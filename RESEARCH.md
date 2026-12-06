# GigaVox research notebook

This is a set of research directions and proposed experiments, not a specification of John Lin's proprietary engine. Record sources, hypotheses, test scenes, measurements, trade-offs and decisions as experiments mature.

## Inspiration: John Lin
- [The Perfect Voxel Engine](https://voxely.net/blog/the-perfect-voxel-engine/) — architectural inspiration: choose formats appropriate to their jobs; allocation, tagging and conversion as useful organizing ideas. Our interpretation is a modular volume pipeline rather than a mandate to abandon octrees. The article does not establish the exact implementation of Lin's sandbox.
- [Exploring an Infinite Voxel Forest](https://www.youtube.com/watch?v=1wufuXY3l0) — visual reference for continuous detailed vegetation and environments.
- [Crystal Islands Experiment](https://www.youtube.com/watch?v=8ptH79R53c0) — visual/technical reference for microgeometry, fracturing and lighting.

Do not infer proprietary storage layouts, algorithms or measured performance from screenshots or videos. Comparable visual and functional behavior is the goal; independent implementation is required.

## R1. Geometry representations
Baseline: sparse signed 32^3 root octrees with packed GPU groups and uniform leaves.
Candidates: dense local working grids, occupancy-masked bricks, sparse wide trees, hybrid brick hierarchies. DAG/shared subtrees may help repeated static assets but mutation and ownership complicate them.
Starting references: [VoxelRT](https://github.com/dubiousconst282/VoxelRT), [Sparse 64-tree ray tracing](https://dubiousconst282.github.io/2024/10/03/voxel-ray-tracing/).
Hypothesis: fewer dependent hierarchy reads and compact masks can improve traversal for some scenes; no universal winner.
Experiment: same material/occupancy data in all formats; verify ray/pick equivalence against dense reference. Measure actual CPU/GPU bytes, build/conversion time, edit latency, traversal frame times and memory growth.

## R2. Multi-resolution matter and attributes
Candidate pitches: terrain 1/4 m today; independent assets at 1/16, 1/32 and 1/64 m. Dense 1/64 m material-only data costs 512 KiB per cubic metre (u16 IDs), before metadata. Avoid global refinement.
Investigate uniform/sparse channels, palettes, bit masks, surface colors, normals and custom fields; exact conversion and explicit defaults.
Experiment: detailed branch/leaf asset, uniform solid, noisy fractured object; compare storage, conversion and local edit costs.

## R3. Dynamic voxel objects and physics
Investigate local coordinates, transform-aware rays, conservative bounds, broad phase, occupancy-based collision, convex proxies and compound shapes. Evaluate a Rust physics library (e.g. Rapier) against custom minimal prototypes; no dependency selection yet.
Experiment: rotated microvoxel block, falling cube, stack, edited terrain collision, detached fragment. Measure contacts, stability, fixed-step cost and mass/inertia consistency. Avoid coupling render tree internals to physics.

## R4. Fluids and granular matter
Candidate approaches: heightfield for distant water, grid/particle or hybrid solvers for local volumes, dense active tiles for velocity/scalars, sparse activation. Evaluate requirements rather than assuming one solver handles all scales.
Experiment: bounded dam-break, volume conservation, solid-wall leak test, cross-tile flux, moving boundary and terrain excavation. Establish stability constraints and active-memory budgets before open-world coupling.

## R5. Lighting and visual detail
Start with secondary shadow rays, local AO, palette and optional normals; evaluate temporal sampling, denoising, emissive lighting and indirect-light caches. Compare hardware-independent compute traversal with hardware ray tracing only when portable support and dynamic update costs justify it.
Experiment: forest clearing, emissive cave, moving object, edited occluder. Measure image stability, noise, latency, ray cost and cache invalidation. Do not promise full path tracing at interactive rates before measurement.

## R6. Asset pipeline and foliage
Investigate surface/solid voxelization, thin geometry, palette/color transfer, optional shading normals, deterministic scatter, instancing and editable instance promotion. Separate visual foliage animation from authoritative geometry; decide how collision and edits interact.
Experiment: one tree crossing a terrain tile boundary, imported rock, many repeated plants, edited instance. Test reproducibility, thin leaves, visual quality and memory.

## R7. Streaming, persistence and precision
Compare full resident cache replacement (current Horizon II baseline) with incremental region allocations. Bound pending work, use revisions to discard stale results, test cancellation and prioritization. Investigate journal compaction, region snapshots and generator versioning.
Experiment: repeatable flight route, rapid reversal, edits at boundaries, unload/reload, save/restart, long-distance picking. Report integration hitch percentiles, resident vs allocated vs journal bytes and CPU/GPU queue costs.

## R8. Acoustic simulation
Investigate simplified acoustic occupancy, material absorption, occlusion queries, HRTF playback and dynamic reverb approximation. Audio thread must not block on terrain generation or GPU readback.
Experiment: source behind edited wall, open/closed room, moving source. Measure callback latency and stability before adding expensive propagation.

## Shared experimental protocol
Use common seeds, camera paths, dimensions, materials and quality settings. Include uniform solids, empty space, detailed foliage, high-entropy geometry, fragmentation and moving objects. Record build commit, hardware, driver, resolution, VSync, warmup and test duration. Distinguish logical address space, used payload, reserved capacity, total process memory and measured peak memory. Report median/p95/p99 frame times and edit/streaming latency where practical. Keep raw results in reproducible scripts or notes. No extrapolation presented as measured capacity.

## Open decisions
- Final terrain and asset format; wide-tree versus brick layout.
- Unified finer static grid versus separate local microvolume pitches.
- Physics backend and proxy generation strategy.
- Channel schema and extension stability.
- CPU/GPU state ownership for each simulation.
- Save format, bounded journal and long-distance precision.
- Rendering backend strategy and hardware-tier feature gates.

Resolve each when a concrete prototype provides evidence. Record rejected approaches as well as successful ones.

## Primary-source dossier
See [LIN_RESEARCH.md](LIN_RESEARCH.md) for documented engine disclosures, including the MLS-MPM fluid research lineage and sparse CPU implementation. Candidate algorithms are research directions, not commitments.

# GigaVox architecture

## Status and scope
This document describes the intended modular architecture as of 2026-12-02 and preserves the implementation history below. The reference engine is Rust, Cargo, wgpu/WGSL with a fragment-shader raycaster. Beyond the Horizon II is committed but awaits user validation. Proposed interfaces and systems below are not implemented unless explicitly marked. See ROADMAP.md for acceptance gates and DESIGN_PRINCIPLES.md for invariants.

## Architecture direction
The engine models worlds and volumes rather than committing all subsystems to one acceleration structure. Retain the current adaptive octree as the reference authoritative material/occupancy format and packed octree as the reference rendering cache. Introduce dense local working volumes first to prove that the interface supports a genuinely different representation. Add abstractions only as real consumers require them.

```mermaid
flowchart TD
    W[World: terrain regions, entities, transforms]
    V[Authoritative volumes and material registry]
    E[Editor and generation]
    C[Revisioned snapshots and conversion jobs]
    R[Render caches]
    P[Collision proxies]
    S[Simulation fields]
    A[Acoustic proxies]
    D[Persistence]
    E -->|validated edits| V
    W --> V
    V --> C
    C --> R
    C --> P
    C --> S
    C --> A
    C --> D
    S -->|explicit matter transfer| V
```

Arrows represent ownership or data flow, not necessarily direct crate dependencies. A simulation may own velocity or temperature independently; it does not own a duplicate writable copy of terrain geometry.

## Coordinate model
- SI metres, Y-up, right-handed; static terrain uses signed i64 finest-grid positions. Half-open integer bounds, Euclidean division for negative positions, checked arithmetic at API boundaries.
- Current terrain pitch: 1/16 m; 128^3 addressable finest cells per sparse root, 8 m physical edge. Uniform octree leaves cover larger aligned cells. Current horizontal tile edge: 128 m, resident 4x4 tiles. These are prototype settings, not public format guarantees.
- Local asset volume descriptors have an explicit physical pitch; proposed initial microvoxel pitches 1/16, 1/32 and 1/64 m. Do not silently change existing world coordinates.
- Objects have local geometry, stable identity, pose and bounds, with independent translation/rotation. World transforms and camera-relative calculations must retain precision at large distances. The current viewer uses bounded f32 camera coordinates; origin rebasing remains planned.
- Render LOD, physical simulation resolution, storage pitch and editor snap interval are distinct.

## Matter Framework I: concrete proposed contract
Names are illustrative; refine them when implementing Rust interfaces. Avoid a universal trait requiring every format to support arbitrary writes or every channel.

| Concept | Responsibilities |
|---|---|
| Volume descriptor | Bounds, sample pitch, coordinate frame, supported channels, defaults |
| Readable volume | Material/occupancy queries in explicit local integer coordinates; bounded access |
| Editable volume | Validated bounded fills and individual sample mutations; rejects unsupported operations |
| Dense working volume | Checked bounded allocation, explicit indexing and air initialization; CPU reference format |
| Adaptive terrain adapter | Exposes existing World semantics without exposing Node internals |
| Material registry | Stable material IDs; air reserved; visual/physical definitions and unknown-ID policy |
| Conversion request | Source and destination region, supported channels, sampling policy and losslessness contract |
| Change batch | Authoritative revision, affected bounds/roots, accepted edit operations |
| Derived cache | Source identity/revision, independent layout and budget, validity/invalidation state |

First conversions preserve material IDs and air exactly on identical sample lattices, with bounded destination allocation. A resampling operation is a separate API with explicit semantics. The first implementation need not contain a general job graph, reflection, arbitrary plugin schemas or GPU conversion.

Material and attribute separation: shared material definitions can describe albedo, roughness, density, friction, restitution and acoustic properties. Per-sample channels (e.g. color or shading normals) override only where supported. Simulation scalar/vector fields such as velocity or temperature have explicit units, defaults and resolution; storage is optional and may be independent of geometry. Channel semantics and extension IDs must be specified before versioned serialization.

## Ownership and editing
CPU remains authoritative for static terrain and initial local objects. Rendering uses derived data; collision and acoustics may use separately simplified representations. Simulation ownership is explicit and can evolve per field.

An edit validates bounds and constraints, identifies affected regions, then prepares a transaction. Either publish the complete accepted change and advance its revision, or leave authoritative state and journal unchanged. Derive caches from a committed revision; a stale asynchronous result cannot overwrite a newer edit. Current viewer performs rollback and GPU capacity preflight; formal revision tracking and a shared transaction API are proposed.

Static terrain brushes are axis-aligned volumes independent of root alignment. Independent objects may have arbitrary rigid transforms. Matter transfer (e.g. detached fragment) must account for both source and destination and preserve material/occupancy unless explicitly destroyed by game rules.

## Subsystem boundaries
| Subsystem | First useful slice | Future representation options |
|---|---|---|
| Rendering | Reference raycaster, local asset rays, shadows | Wide trees, masked bricks, instancing, hardware ray tracing |
| Collision | Terrain queries and conservative object proxies | Occupancy grids, compound shapes, BVHs |
| Physics | Fixed-step falling body, contact/stacking | Rigid bodies, fracture, joints, deformation |
| Fluids | Bounded active tiles, solid boundary | Grid/particle hybrid, sparse fields, heightfield distant water |
| Foliage | Deterministic local asset generator | Instanced geometry, editable promotion, animation |
| Lighting | Shadow rays, AO, materials | Temporal accumulation, radiance caches, GI |
| Audio | Events and spatial playback | Independent acoustic occupancy, HRTF, dynamic reverb |
| Persistence | Versioned region edits and local assets | Snapshots, compressed chunks, journal compaction |

Broad-phase physics and audio geometry queries must not depend on packed render pointers. Lighting sees scene geometry and material attributes through a renderer-specific interface; edits invalidate affected lighting data. Simulations run on fixed timesteps and separately configurable quality budgets, with explicit coupling and unloaded-boundary rules.

## Streaming and persistence
Current Horizon II requests a moving 4x4 tile window, generates incoming tiles on a worker, clones overlapping roots, replays clipped per-tile edit commands and rebuilds the packed GPU cache on the main thread. Outgoing geometry is discarded. Session journal is unbounded, in memory only. F4 controls streaming; startup and integration remain synchronous. Camera travel is provisionally bounded at +/-32768 m horizontally.

Future work: bounded worker lifecycle, generation epochs/revisions, priority and backpressure; incremental GPU residency and memory reclamation; versioned generator seed and region snapshots with durable saves; budgeted caches and origin rebasing. New representations must preserve edits across reloads. No disk format chosen yet.

## Performance and portability
Memory classes have independent budgets and metrics (CPU authoritative, temporary work, GPU geometry, simulation and persistence). Device limits constrain individual buffers; a single large arena is not a permanent architecture. Current dynamic arena grows on demand, ordinary edits upload touched roots, and transition rebuilds may hitch. Target representative workloads and measure tail latency, not just peak FPS. Use portable wgpu paths as a baseline; specialized hardware paths are opt-in and verified separately.

## Proposed module boundaries
Keep the existing crate and viewer intact initially. Introduce small modules for volume contracts and dense storage, material definitions, conversion, and change tracking. Extract world/region management and rendering code only as concrete dependencies warrant it. Later modules may include assets, scene objects, collision, physics, fluids, lighting, audio and persistence. These are responsibilities, not a mandated directory structure or a premature workspace split.

## Verification
Unit tests: signed coordinates, bounded allocations, conversion equivalence, air/default semantics, cross-root edits, stale revision rejection and rollback. Integration tests: streaming and return, independent transformed object, cache equivalence, edit/reload, physics and fluid conservation. Keep validated reference traversal as an oracle. Manual visual tests complement rather than replace automated tests. Record actual test hardware and build status in DEVLOG.md.

---

# Historical architecture decisions
The following is retained verbatim from earlier milestones. Historical descriptions may refer to limits or implementations that later milestones superseded.

# Architecture — initial decisions
Rust, Cargo; planned wgpu/WGSL compute renderer with Windows first, portable backend where feasible. Y-up right-handed SI world; signed 64-bit coordinates in configurable finest-grid units. GPU positions camera-relative. Power-of-two aligned cells and sparse bricks; separate authoritative geometry from render LOD and independent simulation grids. A coarser rendering setting must never erase fine edits. Empty regions unallocated; uniform regions compressed; split on local edits and merge only if all relevant state is equivalent. Start with a sparse fixed-resolution brick reference implementation, then benchmark hierarchical structures. CPU authoritative initially, GPU cache updated via dirty regions; ownership can evolve. Material IDs reference shared definitions; additional simulation state allocated on demand. Fixed timestep simulation, deterministic seeded generation, persistent edits and versioned saves. Dynamic objects need local coordinates and transforms. Audio uses independent coarse geometry and real-time-safe audio thread. GPU raycasting is implemented as a fragment-shader prototype; physics remains planned.

## Initial prototype choices
8^3 cells per brick, u16 material IDs (0 air), sparse HashMap; these are benchmarkable choices, not final format. Cell level 0 is finest; level n has edge 2^n finest units. Limit initial levels to 62 for signed arithmetic. Integer Euclidean division handles negative coordinates. No mixed-resolution storage yet. Separate CPU reference tests from GPU implementation.

## Gigascale prototype
256³ bounded reference volume; 8³ brick pages and 32³ coarse occupancy regions. Page value 0 is air, high bit marks uniform material (low 16 bits), other values are one-based mixed-slot indices. Uniform solid bricks have no GPU cell payload. A single edit may expand a uniform page to a mixed slot; restoring uniformity releases it. GPU cache uses fixed headroom of 2048 mixed slots and a dense page table with coarse counters. CPU world still stores fixed-size dense bricks. Coarse occupancy is updated on page allocation/reclamation. This is lossless compression, not yet arbitrary adaptive cell sizes. Mixed edits currently upload one full brick plus two page words. CPU picking remains reference cell traversal. Streaming and region-local addressing remain future work.

## Adaptive Matter I
Supersedes dense CPU brick storage: signed-coordinate sparse 8³ root map containing octrees with uniform material leaves at levels 0–3. Fine edits split and identical sibling leaves merge; coarse edits replace aligned subtrees. Existing GPU cache still uses uniform pages and dense mixed payloads, expanded from CPU roots at initialization. CPU node count is structural, not actual memory use; pointer-heavy octrees may cost more for highly fragmented data. Root size and supported finest resolution are temporary. Geometry edit scale is distinct from render LOD.

## Adaptive Matter II
Four finest-grid units per metre; 32³ finest cells per sparse root (8 m physical edge), levels 0–5. GPU root pages now reference packed octree children rather than dense mixed bricks. Child groups contain eight u32 words; zero air, high bit material leaf, otherwise one-based child group index. Coarse occupancy regions remain 32 m. GPU traversal can skip adaptive empty leaves. Full arena rebuilt after edits as a provisional correctness baseline; fixed reserve and rollback protect CPU/GPU agreement. CPU picking is fine-grid reference DDA. Physical world remains bounded at 256 m per axis.

## Adaptive Matter III
GPU child groups are now reusable allocations; edits re-encode only the affected 8 m root, reclaim old groups, remap local pointers and upload modified ranges plus two page words. Capacity preflight leaves the cache unchanged on rejection; CPU rollback remains in the viewer. Arena high-water size does not shrink when groups are freed. This supersedes the full-rebuild edit path. World bounds and shader format unchanged.

## Flexible construction
Editor brush volumes are independent of octree cell boundaries. Half-open finest-grid boxes decompose into aligned cells across roots. GPU cache preflights the entire affected root set before committing updates; the viewer restores CPU data if capacity is insufficient. Storage cells remain aligned, and static volumes remain axis-aligned. Flexible face attachment snaps tangent axes only, with normal coordinate determined by the hit surface.

## Beyond the Horizon I
Resident window spans sixteen independently generated 128 m horizontal terrain tiles, x/z [-128,384) m and y [0,256) m. CPU octree roots remain globally signed; GPU addresses are translated by (+512,0,+512) finest units and use rectangular page dimensions. Generation samples global coordinates and clips vegetation writes to its own tile, including a two-metre neighbor seed halo. This is a fixed resident window, not a streaming cache; future revisions must parameterize its origin and manage tile lifetime.

## Beyond the Horizon II
A 512×512 m resident window shifts in 128 m steps in free flight. Global signed CPU roots map into a movable rectangular GPU page table; offset passed in camera eye.w/forward.w. Worker generates incoming tiles only; main thread merges a snapshot of overlapping roots and replays clipped per-tile edit commands for incoming tiles. Packed GPU cache rebuilt at window transition; ordinary edits remain incremental. Session journal retains accepted edits including air, but no disk persistence or bounded journal yet. This is a correctness-first streaming baseline, not a fully asynchronous render cache.

### Material identity and voxel appearance

A material ID refers to a shared definition. A voxel's appearance may come from procedural generation or a color channel on the same lattice. Detachment samples appearance in the source coordinate frame and stores it on the moving voxel, while copying the material ID independently. The render cache derives from that color channel. Future acoustic absorption and reflection can belong to the shared material definition.

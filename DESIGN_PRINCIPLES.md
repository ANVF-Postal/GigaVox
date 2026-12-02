# GigaVox design principles

## 1. The world is not a rendering data structure
Model terrain, objects, volumes, materials and changes in engine terms. A subsystem may choose an octree, brick grid, wide tree, mesh proxy or other representation. No public gameplay API should expose packed GPU child pointers or depend on a particular subdivision depth.

## 2. One authoritative owner for each state
Initially CPU owns terrain and object geometry. Derived render/collision/acoustic caches are disposable and revisioned. Simulation may own its own fields; explicit operations transfer matter between owners. Do not let two writable copies silently diverge. GPU ownership is a future design decision, not an implicit consequence of uploading data.

## 3. Exactness before optimization
Material/occupancy conversions must preserve semantics when advertised as lossless. Lossy conversions explicitly declare purpose, resolution, error and unsupported attributes. Rendering LOD, collision simplification and simulation resolution never silently erase fine authoritative geometry. Keep a simple reference implementation and test optimized paths against it.

## 4. Physical scale and coordinate frames are explicit
Y-up, right-handed, SI units. Signed integer global lattice for static terrain; Euclidean division for negative positions. Local volumes have explicit pitch and transform. Use checked bounds, half-open integer boxes and explicit conversions. Current terrain pitch is 0.25 m; candidate local pitch is 1/64 m. Do not silently reinterpret existing coordinates. A future unified finer lattice requires migration and precision tests.

## 5. Storage alignment does not dictate editing
Brush dimensions and snapping are independent. Cross-root and cross-region edits are ordinary transactions. Static terrain stays lattice-aligned, while dynamic objects may freely translate/rotate in their own frames. Preserve placement collision rules and distinguish preview from actual edit.

## 6. Pay only for attributes that exist
Material IDs reference shared definitions. Optional channels are typed, explicitly described, defaulted and allocated on demand. Fields may be sparse, dense or uniform, with independent resolution where valid. Do not allocate velocity, temperature, damage and custom attributes to every inert voxel.

## 7. Conversion is a first-class operation
Describe source/target formats, requested channels, region, resolution, exactness and ownership. Initially implement concrete CPU conversions, then add GPU jobs and scheduling when needed. Test a second representation before stabilizing broad interfaces. Avoid speculative generic allocators and plugin ABIs.

## 8. Changes are bounded, revisioned and transactional
Dirty bounds and revisions accompany accepted edits. Validate capacity and constraints before publishing changes, or roll back. Derived caches consume snapshots/change batches and must reject stale asynchronous results. Cross-region changes preserve consistency; failed edits must not enter persistence journals. Empty space is a meaningful state.

## 9. Bound work and memory
Allocate sparse/active state on demand, use device limits, explicit memory budgets, backpressure and bounded worker queues. Keep generation off the render thread where useful; do not hide synchronous integration costs. Avoid unbounded journals in production. Prefer local work for local edits and avoid whole-world scans in hot paths.

## 10. Simulate the relevant detail
Physics uses fixed steps and conservative collision queries; separate collision and fluid fields from render voxels. Simulation can be coarser than geometry with explicit coupling rules. Track mass/material conservation where appropriate, define boundaries at unloaded regions and expose quality tradeoffs. Never assume a visually plausible simulation is physically correct.

## 11. Preserve reproducibility
Seed procedural generation from stable coordinates and generator versions. Make generation independent of load order and prevent seams. Save formats are versioned, validated and recoverable. Tests cover signed positions, boundary edits, allocation failure, conversion and reload.

## 12. Build vertically, compare empirically
Each new fundamental should enable a real feature. Keep reference paths until replacement candidates are verified. Test representative solid, sparse, fragmented, foliage and dynamic-object scenes. Report median and tail frame times, memory categories, edit latency and hardware/settings, not only peak FPS or theoretical voxel counts.

## 13. Make the sandbox usable and open
Provide sensible defaults, clear controls and independently adjustable rendering/simulation budgets. Preserve modding opportunities without freezing unstable interfaces. Document research provenance and licenses; do not copy proprietary implementation or assume a demonstration reveals its internals. No claims of completed features until implementation and validation are distinguished.

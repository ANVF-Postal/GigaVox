# GigaVox vision

## Mission
Build an open-source, general-purpose, multiresolution voxel engine and runnable sandbox/editor capable of the visual richness and interactive physical matter demonstrated in John Lin's voxel sandbox. Comparable capabilities are a long-term research goal, not a promise of performance parity or a reconstruction of proprietary code. The engine is not tied to a particular game.

Massive continuous worlds, extremely fine local geometry and intuitive construction/destruction must coexist. Visible cubic voxels and microvoxel detail are the primary aesthetic; optional smooth reconstruction may coexist without replacing the voxel identity. Attractive art direction matters more than photorealism.

## Founder priorities
Original priorities remain intact:
- 5/5: massive worlds/view distances, extremely small voxels, editing/construction.
- 4/5: destruction/rigid bodies, water/granular simulation, dynamic spatial audio.
- 3/5: global illumination, flexible/deformable objects, modding/scripting.
- 2/5: multiplayer.

Development order follows technical dependencies, not solely these ratings. Lighting and vegetation can deliver early visual progress while high-priority simulation systems mature.

## Experience
A first-person exploratory sandbox with free flight, eventually character movement, precise editing, bulk tools, model importing, independently movable voxel objects and physical interaction. Construction dimensions, snapping and underlying storage boundaries are independent. Static terrain is sampled on a finest-grid lattice; independently transformed objects have their own local frames.

Natural environments should feature intricate leaves, branches, grass, rocks, caves, varied colors, meaningful materials, soft shadows and eventually indirect illumination and moving matter. The goal is a coherent, beautiful, playable environment rather than a voxel-count demonstration.

## First integrated showcase: The Living Forest
A reproducible sandbox scene and exploration route demonstrating:
- Streaming editable terrain with local centimetre-scale assets.
- Detailed vegetation and imported or procedurally generated objects.
- Rich color, directional lighting, shadows and ambient occlusion; indirect illumination as a staged stretch goal.
- Construction and excavation that survive unloading and reloading.
- A small set of movable voxel objects with gravity, collision and simple fracture/detachment.
- Clear quality settings and honest measurements of rendering, editing and simulation.

This milestone is deliberately narrower than the complete engine. Production-quality water, granular physics, advanced acoustics and multiplayer are not prerequisites for its first release.

## Hardware and openness
Scale from modest compatible hardware to modern GPUs using independently adjustable rendering, streaming and simulation budgets. No promised support for legacy devices lacking required APIs. Physics should be satisfying and game-oriented with adjustable accuracy. HRTF, occlusion and dynamic reverb remain important longer-term goals.

Publish runnable releases, source, documented interfaces, reproducible experiments and honest benchmark methodology. Maintain a reference implementation while evaluating alternatives. Prefer useful working features to theoretical completeness, and never describe planned or untested capabilities as validated.

## Crystal Islands detail target
The May 2021 Crystal Islands experiment is the primary long-term visual reference. Support both a deliberately coarse voxel-art aesthetic and extremely fine geometry on capable hardware, including optional high-end ray tracing where supported. Detail must be selectable without destroying authoritative fine geometry or edits. The absolute voxel pitch in Lin's demonstration is not established; GigaVox's current local asset pitch is 1/64 m. Investigate 1/128, 1/256 and 1/512 m local asset pitches as research targets, not promised performance levels. Rendering detail, authored geometry, editing and simulation resolution remain separate. Avoid requiring RTX branding for baseline operation; choose advanced paths by actual device capabilities and measurements.

## Consistent world voxel aesthetic
The default sandbox should use a coherent, shared authored voxel pitch for naturally generated assets (trees, rocks, vegetation and other scenery), rather than visibly mixing arbitrary voxel sizes as in the resolution demonstration. This is a world/style policy, not a storage constraint: the engine retains support for multiple pitches, adaptive storage, local volumes and arbitrary rigid transforms for independently moving objects. Selectable rendering detail may derive coarser representations without permanently changing authoritative geometry or edits. The shared fine pitch is not yet fixed; choose it through visual and performance experiments. A consistent pitch does not by itself imply global grid alignment; static placement/orientation policy is a separate decision. Existing coarse prototype terrain is not yet the final visual target.

## Lighting ambition — optional path tracing
Crystal Islands is the visual reference for rich light transport. Develop a portable direct-lighting baseline and an optional physically motivated path-traced renderer, with emissive surfaces illuminating nearby geometry, diffuse indirect illumination, color bleeding, shadows, and eventually material-dependent reflections. Research software traversal and capability-gated hardware ray tracing independently; dedicated RT hardware is an acceleration option, not a prerequisite for path tracing in principle. Keep lighting mode independent of authoritative geometry, simulation, editing and geometric detail. Provide separate controls for bounce count, samples, resolution, ray distance, accumulation and denoising as implementations mature. Dynamic edits, moving objects and streaming must invalidate affected lighting history; evaluate ghosting, noise, energy behavior and frame-time budgets. No promised frame rate or bounce count until measured. Current luminous material is self-emissive only; Living Light I is direct shadows and local AO, not global illumination.

## Living, coherent voxel worlds
The reference garden is a test fixture, not the intended final world model. The sandbox should generate cohesive worlds with consistent authored terrain/asset pitch, fine detail near the player, progressively coarser derived voxel representations farther away, and a unified interaction model. Natural assets should support distinct species, deterministic shape and color variation (including seasonal palettes), wind-driven grass and tree motion, and eventual animated fire. Separate rigid pose, articulated branch motion, local deformation and volumetric effects; avoid baking animation into duplicated dense volumes. All relevant lighting, picking and collision queries must use an explicitly appropriate representation. Fire appearance is distinct from physical combustion/spread; prototype animation first. Preserve portable rendering and individual effect controls. Do not mistake matching the reference's aesthetic and behavior for knowledge of its proprietary algorithms.

# @khr3/core

Headless Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` kernel for Three.js. Zero React or Rapier runtime dependencies.

Owns:
- glTF 2.0 `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` JSON schema types and validation (`validateKhrGlb`, `validateDocument`, `parseGlbJson`, `patchGlbJsonChunk`)
- Single canonical scene-graph parser & GLB I/O (`compileKhrScene` for zero-serialization in-memory compilation, `loadKhrGlb` with automatic `MeshoptDecoder` & headless texture support, `readScene` preserving `AnimationClip[]` and hiding `khrColliderOnly` proxy meshes, `extractColliderBuffers`, `exportKhrGlb` supporting direct `Object3D` node/joint/collider targets, `exportSceneToRawGlb`, `disposeSceneResources`)
- Analytical solid-of-revolution inertia, `Ball + RoundCone` tapered-capsule decomposition, and swept OBB clearance baking (`decomposeTaperedCapsule`, `taperedCapsuleMassProperties`, `taperedCylinderMassProperties`, `roundHullMassProperties`, `roundHull`, `bakeKhrClearance`)

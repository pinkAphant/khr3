# @khr3/core

Headless Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` kernel for Three.js. Zero React or Rapier runtime dependencies.

Owns:
- glTF 2.0 `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` JSON schema types and validation (`validateKhrGlb`, `parseGlbJson`, `patchGlbJsonChunk`)
- Headless GLB loading and exporting (`loadKhrGlb`, `exportKhrGlb`, `extractKhrBundleFromGltf`, `cloneKhrBundle`, `disposeKhrBundle`)
- Scene-graph physics extraction (`readScene`, `extractColliderBuffers`, `extractMeshColliderShape`, `computeRelativePose`, `roundHull`)

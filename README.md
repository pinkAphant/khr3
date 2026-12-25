# khr3

Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` packages for Three.js, React Three Fiber, and Rapier, plus deterministic world-geometry modules:

- [`@khr3/cad`](./packages/cad) — headless `KHR_implicit_shapes` and `KHR_physics_rigid_bodies` authoring kernel (`profileSolid`, shared-seam `panelSolid`, parametric landmarks, diagnostics, and `createKhrAsset`)
- [`@khr3/core`](./packages/core) — headless `three`-only Khronos `KHR_physics_rigid_bodies` & `KHR_implicit_shapes` kernel (GLB validation, read/write, `loadKhrGlb` with default `MeshoptDecoder`, `readScene` with `AnimationClip[]` & `khrColliderOnly` handling, analytical tapered-capsule `Ball + RoundCone` decomposition, custom `extras` / `userData` preservation)
- [`@khr3/r3f`](./packages/r3f) — declarative `<KhrGlb />` and `<KhrScene />` mounts plus composable `<KhrCollider />`, `<KhrJoint />`, and `applyKhrBodyMass` primitives for `@react-three/fiber`, `@react-three/rapier`, and external physics controllers
- [`@khr3/c12`](./packages/c12) — zero-dependency exact `Z[1/2, √3]` cyclotomic lattice & modular socket placement
- [`@khr3/roads`](./packages/roads) — zero-dependency road splines, grade-clamped routing, banking, junctions, and barriers
- [`@khr3/world`](./packages/world) — zero-dependency deterministic heightfields, cut-and-fill grading, rivers, and grounded world population

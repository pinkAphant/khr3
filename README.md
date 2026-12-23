# khr3

Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` packages for Three.js, React Three Fiber, and Rapier, plus deterministic world-geometry modules:

- [`@khr3/cad`](./packages/cad) — headless shared panel geometry, parametric landmarks, mass properties and joint authoring
- [`@khr3/core`](./packages/core) — headless `three`-only Khronos `KHR_physics_rigid_bodies` & `KHR_implicit_shapes` kernel (GLB validation, read/write, `readScene`, analytical tapered-capsule `Ball + RoundCone` decomposition, custom `extras` / `userData` preservation)
- [`@khr3/r3f`](./packages/r3f) — thin declarative `<KhrGlb />` component for `@react-three/fiber` and `@react-three/rapier`
- [`@khr3/c12`](./packages/c12) — zero-dependency exact $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$ cyclotomic lattice & modular socket placement
- [`@khr3/roads`](./packages/roads) — zero-dependency road splines, grade-clamped routing, banking, junctions, and barriers
- [`@khr3/world`](./packages/world) — zero-dependency deterministic heightfields with exact Rapier cell-diagonal parity

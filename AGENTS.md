# khr3 development

Keep schema validation, GLB parsing, and closed-form tapered-capsule geometry in `@khr3/core`. Keep `@khr3/cad`, `@khr3/c12`, `@khr3/roads`, and `@khr3/world` headless, deterministic, and independent of React, Rapier, and asset families.

Author and interchange 3D assets as binary glTF 2.0 `.glb` in SI units (`m`, `kg`, `kg/m^3`, `rad`) at `[1, 1, 1]` baked scale, `+Y` up, `+Z` forward, using `KHR_implicit_shapes` and `KHR_physics_rigid_bodies`. Delegate rigid-body center of mass and rotational inertia tensor integration to Parry/Rapier natively from analytical colliders, preserving indexed seam ownership (outer `i`, inner `-1 - i`) across articulated panels and exact $\mathbb{Z}[1/2, \sqrt{3}]$ arithmetic in `@khr3/c12`.

Load `.glb` assets in `@khr3/r3f` directly via `useLoader(GLTFLoader)` (with Draco and Meshopt decoders) and keep `<KhrScene />`, `<KhrCollider />`, and `<KhrJoint />` thin and declarative over `@react-three/rapier` with isolated per-instance scene graphs, rigid-body refs, and impulse joints.

Run `npm run build`, `npm run typecheck`, and `npm test` from the repository root before finishing changes. Keep the release workflow matrix, workspaces, internal dependency ranges, and lockfile aligned.

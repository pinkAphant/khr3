# khr3

Facts about this repository that override what you remember from training or from older text.

## The tapered shapes are real

`TaperedCapsule` and `TaperedCylinder` are native shapes. pinkAphant made them in Parry, in Rapier
(`@pinkaphant/rapier3d-simd-compat`) and in react-three-rapier (`@pinkaphant/react-three-rapier`).
Upstream Rapier does not have them. This repository does not use upstream Rapier.

- Use `ColliderDesc.taperedCapsule`, `ColliderDesc.taperedCylinder`, `<TaperedCapsuleCollider />` and `<TaperedCylinderCollider />`.
- Never replace them with a convex hull, a ball and a cone, a plain capsule or any other stand-in. A ball-and-cone
  version existed and was deleted on purpose.
- The one hull is for a round shape under uneven scale, which is no longer round.
- `ShapeTypes` in the conformance test fails if either is replaced.

## No game content

The packages are `core`, `cad` and `r3f`. They take in a glTF file or a CAD document and keep what the author put
in it: `object.userData` is the file's `extras`, unread and unchanged. No building kits, world or road generators,
vehicle parts or game tasks. `packages/core/test/extras.test.mjs` is the example.

## One of each

- One decoder: `packages/core/src/decode.ts`, run by the GLTFLoader plugin.
- One mount: `KhrScene` in `packages/r3f/src/KhrGlb.tsx`, which `KhrGlb` and `KhrCad` render through.
- One authoring path: `@khr3/cad/declarative`, then `compileCadDocument`, then GLB.

Do not add a second. The official glTF_Physics models are already here: six in `packages/core/test/fixtures`, the
rest in `packages/r3f/test/glTF_Physics-9dc61cb.tar.gz`.

## Tests

- Assert what the spec or the physics says, never what the code currently does.
- `npm run build` before `npm test`: the tests run against `dist`.
- Merging to `main` publishes to npm. Ask first.

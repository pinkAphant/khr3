# @khr3/cad

Build jointed glTF `KHR_implicit_shapes` and `KHR_physics_rigid_bodies` assemblies in Three.js using SI units (`m`, `kg`, `kg/m^3`, `rad`). Runs in Node or the browser with zero React, DOM, or Rapier dependencies.

```sh
npm install three @khr3/core @khr3/c12 @khr3/cad
```

## 1. Author `KHR_implicit_shapes` and jointed assemblies (`createKhrAsset`)

Author `KhrImplicitShape` descriptors (`box`, `sphere`, `cylinder` including cones/frustums, `capsule` including tapered capsules, and `plane`) directly as the source of truth. `createKhrAsset` builds matching Three.js visual meshes and `KhrExportNodeSpec[]`, delegating uniform-density collider bodies to Parry/Rapier and baking exact divergence-theorem + Steiner `{ mass, centerOfMass, inertiaDiagonal, inertiaOrientation }` whenever mixed-density solids or decorative (`collider: false`) parts are authored.

```ts
import { createKhrAsset, drivenAxis, profileSolid } from '@khr3/cad';

const asset = createKhrAsset('DoorwayRig');

const frame = profileSolid({
  name: 'Frame',
  depthM: 0.12,
  densityKgM3: 700,
  profile: { kind: 'door', widthM: 1.1, heightM: 2.2, openingWidthM: 0.9, openingHeightM: 2.05 },
});
asset.addBody('Frame', { solid: frame, motion: 'fixed' });

asset.addBody('Door', {
  position: [-0.45, -0.075, 0],
  motion: 'dynamic',
  density: 600,
  parts: [
    { name: 'Leaf', shape: { type: 'box', size: [0.88, 2.03, 0.04] }, position: [0.44, 0, 0] },
    { name: 'Knob', shape: { type: 'sphere', radius: 0.03 }, position: [0.80, 0, 0.05] },
  ],
  joint: {
    connectedNodeName: 'Frame',
    ...drivenAxis({
      kind: 'revolute',
      axis: [0, 1, 0],
      limits: [0, Math.PI * 0.6],
      stiffness: 40,
      damping: 8,
    }),
  },
});

const glb = await asset.toGlb();
```

Implicit helpers (`implicit.ts`):
- `validateImplicitShape(shape)` — validates SI bounds and invariants for all `KhrImplicitShape` variants.
- `implicitGeometry(shape, options?)` — builds `BufferGeometry` (including tapered capsules, cones, and frustums) and calls `declarePrimitive(geometry, shape)`.
- `implicitMesh(name, shape, material?, options?)` — builds a named `THREE.Mesh` from a `KhrImplicitShape`.
- `implicitVolume(shape)` — exact analytical volume in `m^3` (`0` for `plane`), delegating round solids to `@khr3/core`.
- `declarePrimitive(geometry, shape, localPosition?, localQuaternion?)` — attaches validated analytic dimensions to a `BufferGeometry`.
- `primitiveCollider(mesh, body)` — extracts a `KhrColliderSpec` in `body` space from declared or unmutated Three.js primitives.
- `implicitCollider(spec)` — promotes `convexHull` colliders to `box`, `sphere`, `cylinder`, or `capsule` when vertices match full extrema or circular rings.

Assembly helpers (`assembly.ts`):
- `createKhrAsset(name?)` — builds a scene, `addBody`, `addTrigger`, `addSocket`, compiles synchronously in memory via `asset.compile()` (`compileKhrScene`), and exports GLB via `asset.toGlb()` (`'fixed'` bodies omit `motion` so KHR and Rapier mount genuine static `RigidBodyType.Fixed` colliders).
- `attachColliders(bodyNode, colliders, options?)` — mounts inline implicit or `khrColliderOnly` child mesh colliders onto `bodyNode` with direct `Object3D` references.

## 2. Solids with polygons, open bores, arches, doorways, and cutouts (`profileSolid`)

`profileSolid` decomposes 2D profiles into minimal Hertel-Mehlhorn convex polygon `cells`, returning one indexed 2-manifold `BufferGeometry` (omitting `NORMAL` per glTF 2.0 §3.7.2.1 so flat faces never pillow across shared vertices) plus paired `convexHull` cell colliders (or an analytic `cylinder` when `boreM === 0`) sharing the exact `Float32` surface vertices.

```ts
const collar = profileSolid({
  name: 'Collar',
  depthM: 0.08,
  densityKgM3: 950,
  profile: { kind: 'annulus', diameterM: 0.48, boreM: 0.2, segments: 12 },
});
```

Supported `SolidProfile` kinds:
- `'polygon'` (convex 2D outline extruded as a single convex cell, or concave simple polygon merged into minimal convex cells)
- `'annulus'` (XZ plane, Y axis; exact 30-degree directions from `@khr3/c12` `COS12`/`SIN12` at multiples of 30 degrees)
- `'arch'` (half-turn XY sweep)
- `'door'` (open-bottom mitered 3-cell doorway frame)
- `'perforated'` (CCW XY `outline` with disjoint `holes` loops, unclosed)

## 3. Shared-seam multi-part shells (`computeSurfaceOffsets`, `panelSolid`, `panelCells`, `panelPayload`)

Compute triangulation-invariant inward unit-thickness miter vectors across creases with `computeSurfaceOffsets(positions, triangles)` and pass the shared indexed `ControlSurface` (`positions`, `offsets`, `triangles`, `faceTags`) to `panelSolid(surface, tag, thicknessM)` so independent articulated panels share identical mitered outer (`i`) and inner (`-1 - i`) seam coordinates, while `panelCells` decomposes concave coplanar shells into convex prism cells leaving notches and cutouts open. Pass the resulting solid to `panelPayload(solid, { pivot, densityKgM3, group })` to emit a pivot-local `{ geometry, colliders, volume, centerOfMass, mass, inertiaDiagonal, inertiaOrientation }` payload ready for `createKhrAsset`.

## 4. Parametric authoring, geometry utilities, and diagnostics

- Landmarks, recipes & joints (`authoring.ts`): `dragLandmark`, `drivenAxis` (bounded `[lo, hi]` or unbounded `limits?: null` continuous motors), `cadValue`, `dragCadParam`, `CadParamUnit` (`'m' | 'rad' | 'ratio' | 'count' | 'kg' | 'W' | 'N' | 'kg/m3'`), `CadParamDescriptor`, `CadRecipeSchema`.
- Types (`types.ts`): `Vec2`, `Vec3`, `ShellFace`, `faceNormal`.
- Diagnostics (`diagnostics.ts`): `analyzeGeometry`, `ensureOutwardWinding`.

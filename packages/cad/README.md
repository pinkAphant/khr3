# @khr3/cad

Headless `KHR_implicit_shapes` and `KHR_physics_rigid_bodies` authoring kernel for Three.js. Runs in Node or the browser with zero React, DOM, or Rapier dependencies. All dimensions use SI units (`m`, `kg`, `kg/m^3`, `rad`).

```sh
npm install three @khr3/core @khr3/c12 @khr3/cad
```

## 1. Author `KHR_implicit_shapes` and jointed assemblies (`createKhrAsset`)

Author `KhrImplicitShape` descriptors (`box`, `sphere`, `cylinder` including cones/frustums, `capsule` including tapered capsules, and `plane`) directly as the source of truth. `createKhrAsset` builds matching Three.js visual meshes and `KhrExportNodeSpec[]`, leaving compound center of mass and inertia tensor derivation to Parry/Rapier from the exported colliders.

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
- `createKhrAsset(name?)` — builds a scene, `addBody`, `addTrigger`, `addSocket`, and exports GLB via `@khr3/core` (multi-collider `'fixed'` bodies emit `{ isKinematic: true }` with zero velocity so KHR groups all child colliders under the named parent body and mounts `kinematicPosition` in Rapier).
- `attachColliders(bodyNode, colliders, options?)` — mounts inline implicit or `khrColliderOnly` child mesh colliders onto `bodyNode`.

## 2. Solids with polygons, open bores, arches, doorways, and cutouts (`profileSolid`)

`profileSolid` decomposes 2D profiles into convex polygon `cells`, returning one indexed 2-manifold `BufferGeometry` plus paired `convexHull` cell colliders (or an analytic `cylinder` when `boreM === 0`) sharing the exact `Float32` surface vertices so interior openings stay open on dynamic rigid bodies.

```ts
const collar = profileSolid({
  name: 'Collar',
  depthM: 0.08,
  densityKgM3: 950,
  profile: { kind: 'annulus', diameterM: 0.48, boreM: 0.2, segments: 12 },
});
```

Supported `SolidProfile` kinds:
- `'polygon'` (convex 2D outline extruded as a single convex cell, or concave simple polygon decomposed into convex cells)
- `'annulus'` (XZ plane, Y axis; exact 30-degree directions from `@khr3/c12` `COS12`/`SIN12` at multiples of 30 degrees)
- `'arch'` (half-turn XY sweep)
- `'door'` (open-bottom mitered 3-cell doorway frame)
- `'perforated'` (CCW XY `outline` with disjoint `holes` loops, unclosed)

## 3. Shared-seam multi-part shells (`computeSurfaceOffsets`, `panelSolid`, `panelGeometry`, `panelVolume`, `panelCells`, `panelColliders`, `panelPayload`)

Compute angle-weighted inward unit-thickness miter vectors across creases with `computeSurfaceOffsets(positions, triangles)` and pass the shared indexed `ControlSurface` (`positions`, `offsets`, `triangles`, `faceTags`) to `panelSolid(surface, tag, thicknessM)` so independent articulated panels share identical mitered outer (`i`) and inner (`-1 - i`) seam coordinates. Use `panelPayload(solid, { pivot, densityKgM3, group })` (or `panelGeometry` + `panelVolume` + `panelColliders`) to emit a pivot-local `{ geometry, colliders, volume, centerOfMass, mass }` payload ready for `createKhrAsset`.

## 4. Parametric authoring, geometry utilities, diagnostics, and teardown

- Landmarks, recipes & joints (`authoring.ts`): `dragLandmark`, `boxMassProperties`, `drivenAxis` (bounded `[lo, hi]` or unbounded `limits?: null` continuous motors), `workstationSchema`, `cadValue`, `dragCadParam`, `CadParamUnit` (`'m' | 'rad' | 'ratio' | 'count' | 'kg' | 'W' | 'N' | 'kg/m3'`), `CadParamDescriptor`, `CadRecipeSchema`.
- Types (`types.ts`): `Vec2`, `Vec3`, `ShellFace`, `faceNormal`.
- Diagnostics (`diagnostics.ts`): `analyzeGeometry`, `ensureOutwardWinding`, `countObjectRawTris`.
- Teardown & counts (`dispose.ts`): `disposeMaterialResources`, `disposeObjectTree`, `countMeshTriangles`, `countObjectTriangles`.

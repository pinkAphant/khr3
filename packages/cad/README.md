# @khr3/cad

Compile JSON CAD documents into Three.js scenes and glTF 2.0 `.glb` files carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`, and mount them interactively in React Three Fiber and Rapier.

```sh
npm install @khr3/cad three
```

- `@khr3/cad` runs in Node or the browser on `three`, `@khr3/core`, and `@khr3/c12` without React or a DOM. Pass an initialized Rapier module for native mass properties.
- `@khr3/r3f` exports `<KhrCad />` for `@react-three/fiber` and `@pinkaphant/react-three-rapier` with live joint simulation, landmark drag handles, two-stage `maxForce` latches, and `forceImpulse()` / `torqueImpulse()` breakaway thresholds.

## Native collider mass

Pass `{ rapier }` to `createKhrAsset(name, { rapier })` or `compileCadDocument(document, overrides, { rapier })` after `await rapier.init()`. This lets Rapier compute rounded volumes, indexed mesh mass and mixed-density inertia. The same module can be passed to `implicitVolume(shape, rapier)` and `implicitShapeMetrics(shape, rapier)`.

Boxes, cylinders and cones use outer dimensions. For example, a box of size `[2, 1, 1]` with `borderRadius: 0.1` uses core half-extents `[0.9, 0.4, 0.4]`. At density 1 it weighs approximately 1.967003 kg. Rounding affects the collider and mass properties. The visual primitive keeps its original geometry.

For a closed convex mesh, supply `{ type: "convexMesh", vertices, indices }` as the collider shape. Use a `Float32Array` of XYZ coordinates and a `Uint32Array` of triangle indices. A positive `borderRadius` expands the mesh outward. For a concave indexed mesh, use `type: "convexDecomposition"` to request native VHACD.

## Compile a hinged chest to `.glb`

```ts
import { compileCadDocument, type KhrCadDocument } from "@khr3/cad";

export const hingedChest: KhrCadDocument = {
  name: "HingedChest",
  params: [
    { id: "width", label: "Width", unit: "m", default: 0.6, min: 0.2, max: 1.6 },
    { id: "height", label: "Height", unit: "m", default: 0.4, min: 0.15, max: 1.2 },
    { id: "depth", label: "Depth", unit: "m", default: 0.4, min: 0.2, max: 1.2 },
    { id: "wall", label: "Wall Thickness", unit: "m", default: 0.02, min: 0.008, max: 0.05 },
  ],
  bodies: [
    {
      id: "Base",
      motion: "fixed",
      solids: [
        {
          kind: "hollowBox",
          name: "Tub",
          size: ["$width", { param: "height", Sub: "$wall" }, "$depth"],
          thickness: "$wall",
          open: "+y",
          at: [0, { expr: "(height - wall) * 0.5" }, 0],
        },
      ],
    },
    {
      id: "Lid",
      motion: { mass: 1.2 },
      solids: [
        {
          kind: "box",
          name: "LidSlab",
          size: ["$width", "$wall", "$depth"],
          at: [0, { expr: "height - wall * 0.5" }, 0],
        },
      ],
      joint: {
        parent: "Base",
        kind: "revolute",
        anchor: { on: { body: "Lid", part: "LidSlab", edge: ["-z", "-y"] }, towards: "+y" },
        rangeDeg: [0, 110],
        latchTorqueNm: 4.0,
        damping: 0.5,
      },
    },
  ],
};

const compiled = compileCadDocument(hingedChest);
const glbBytes = await compiled.toGlb();
```

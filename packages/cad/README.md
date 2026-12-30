# @khr3/cad

Compile JSON CAD documents into Three.js scenes and glTF 2.0 `.glb` files carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`, and mount them interactively in React Three Fiber and Rapier.

```sh
npm install @khr3/cad three
```

- `@khr3/cad` runs in Node or the browser on `three`, `@khr3/core`, and `@khr3/c12` with no React, DOM, or Rapier dependency.
- `@khr3/cad/react` exports `<KhrCad />` for `@react-three/fiber`, `@khr3/r3f`, and `@pinkaphant/react-three-rapier` with live joint simulation, landmark drag handles, two-stage `maxForce` latches, and `forceImpulse()` / `torqueImpulse()` breakaway thresholds.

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

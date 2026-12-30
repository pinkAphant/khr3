# @khr3/cad

Declarative JSON-serializable CAD schema compiler (`@khr3/cad`) and domain-agnostic React Three Fiber + Rapier Workshop component (`@khr3/cad/react`) for glTF 2.0 `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`.

- **`@khr3/cad` (Headless):** Pure `three` + `@khr3/core` + `@khr3/c12`. Zero React, zero DOM, and zero Rapier dependencies.
- **`@khr3/cad/react` (`<KhrCad />`):** Interactive R3F 10 + `@khr3/r3f` + `@pinkaphant/react-three-rapier` component supporting live simulation, 3D landmark handle dragging, two-stage `maxForce` latches, and `forceImpulse()` / `torqueImpulse()` breakaway joints.

## Quick start: *"Can you make a box that opens?"*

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

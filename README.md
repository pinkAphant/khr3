# khr3

Author, export, load, and simulate standard glTF `.glb` files with Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in Three.js, React Three Fiber, and Rapier—alongside modular 30° building grids, road networks, and editable terrain.

## glTF `KHR_physics_rigid_bodies` & `KHR_implicit_shapes`

- [`@khr3/core`](./packages/core) — read, validate, and write `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` `.glb` files in Three.js, compute exact solid and mesh inertia tensors, and bake swept joint clearance boxes.
- [`@khr3/cad`](./packages/cad) — build jointed rigid-body `.glb` assets in SI units from implicit primitives, extruded 2D profiles with holes/cutouts, and mitered multi-panel shells.
- [`@khr3/r3f`](./packages/r3f) — `<KhrGlb />`, `<KhrScene />`, `<KhrCollider />`, and `<KhrJoint />` components for `@react-three/fiber` and `@react-three/rapier`.

## World, road, and building geometry

- [`@khr3/c12`](./packages/c12) — snap modular building pieces on an exact 30° (`Z[1/2, √3]`) grid, verify structural support, and emit instance matrices.
- [`@khr3/roads`](./packages/roads) — connect road edges, cut junctions and overpasses, bank curves, and place barriers in meters.
- [`@khr3/world`](./packages/world) — generate seeded terrain tiles, grade roadbeds and building pads, carve downhill rivers, and populate world props.

## Quick start: author a hinged `.glb` and simulate it in Rapier

Build a physics `.glb` in Node or the browser with `@khr3/cad`:

```ts
import { createKhrAsset, drivenAxis, profileSolid } from "@khr3/cad";

const asset = createKhrAsset("Doorway");
asset.addBody("Frame", {
  motion: "fixed",
  solid: profileSolid({
    name: "Frame",
    depthM: 0.12,
    densityKgM3: 700,
    profile: { kind: "door", widthM: 1.1, heightM: 2.2, openingWidthM: 0.9, openingHeightM: 2.05 },
  }),
});
asset.addBody("Door", {
  position: [-0.45, -0.075, 0],
  motion: "dynamic",
  density: 600,
  parts: [{ name: "Leaf", shape: { type: "box", size: [0.88, 2.03, 0.04] }, position: [0.44, 0, 0] }],
  joint: {
    connectedNodeName: "Frame",
    ...drivenAxis({ kind: "revolute", axis: [0, 1, 0], limits: [0, Math.PI * 0.6], stiffness: 40, damping: 8 }),
  },
});

const glbBytes = await asset.toGlb(); // or asset.compile() for direct in-memory mounting
```

Drop any `.glb` carrying `KHR_physics_rigid_bodies` straight into React Three Fiber and Rapier with `@khr3/r3f`:

```tsx
import { Suspense } from "react";
import { Canvas } from "@react-three/fiber";
import { Physics } from "@react-three/rapier";
import { KhrGlb } from "@khr3/r3f";

export function App() {
  return (
    <Canvas>
      <Suspense fallback={null}>
        <Physics timeStep="vary">
          <KhrGlb src="/models/doorway.glb" />
        </Physics>
      </Suspense>
    </Canvas>
  );
}
```

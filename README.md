# khr3

Author, export, load, and simulate standard glTF `.glb` files with Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in Three.js, React Three Fiber, and Rapier—alongside modular 30° building grids, road networks, and editable terrain.

## glTF `KHR_physics_rigid_bodies` & `KHR_implicit_shapes`

- [`@khr3/core`](./packages/core) — read and write `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` `.glb` files in Three.js.
- [`@khr3/r3f`](./packages/r3f) — `<KhrGlb />`, `<KhrScene />`, `<KhrCollider />`, `<KhrJoint />`, and `<KhrCad />` components for `@react-three/fiber` and `@pinkaphant/react-three-rapier`.
- [`@khr3/cad`](./packages/cad) — headless parametric landmark/socket/joint CAD schema compiler emitting `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`.
- [`khr3` for Python](./packages/python) — write CAD dictionaries, read embedded documents and export editable GLBs using the same compiler.

## World, road, and building geometry

- [`@khr3/c12`](./packages/c12) — snap modular building pieces on an exact 30° (`Z[1/2, √3]`) grid, verify structural support, and emit instance matrices.
- [`@khr3/spline`](./packages/spline) — evaluate centripetal Catmull–Rom curves by distance, with continuous 3D frames.
- [`@khr3/roads`](./packages/roads) — connect road edges, cut junctions and overpasses, bank curves, and place barriers in meters.
- [`@khr3/rails`](./packages/rails) — sweep two solid rails along a 3D spline with configurable gauge and cant.
- [`@khr3/world`](./packages/world) — generate seeded terrain tiles, grade roadbeds and building pads, carve downhill rivers, and populate world props.

## Quick start: author a hinged `.glb` and simulate it in Rapier

Tag and export a Three.js scene as a physics `.glb` with `@khr3/core`:

```ts
import * as THREE from "three";
import { exportKhrGlb } from "@khr3/core";

const scene = new THREE.Scene();
const crate = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.6, 0.8));
crate.name = "Crate";
crate.position.set(0, 1.5, 0);
scene.add(crate);

const glbBytes = await exportKhrGlb(scene, [
  {
    node: crate,
    motion: { mass: 24 },
    collider: { shape: { type: "box", size: [0.8, 0.6, 0.8] } },
  },
]);
```

Drop any `.glb` carrying `KHR_physics_rigid_bodies` straight into React Three Fiber and Rapier with `@khr3/r3f`:

```tsx
import { Suspense } from "react";
import { Canvas } from "@react-three/fiber";
import { Physics } from "@pinkaphant/react-three-rapier";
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

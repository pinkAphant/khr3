# khr3

Author, export, load, and simulate standard glTF `.glb` files with Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in Three.js, React Three Fiber, and Rapier. A file's `extras` arrive as `object.userData` and are saved back unchanged.

## glTF `KHR_physics_rigid_bodies` & `KHR_implicit_shapes`

- [`@khr3/core`](./packages/core) — read and write `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` `.glb` files in Three.js.
- [`@khr3/r3f`](./packages/r3f) — `<KhrGlb />`, `<KhrScene />` and `<KhrCad />` components for `@react-three/fiber` and `@pinkaphant/react-three-rapier`.
- [`@khr3/cad`](./packages/cad) — headless parametric landmark/socket/joint CAD schema compiler emitting `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`.
- [`khr3` for Python](./packages/python) — write CAD dictionaries, read embedded documents and export editable GLBs using the same compiler.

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

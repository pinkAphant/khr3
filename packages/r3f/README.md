# @khr3/r3f

Thin declarative `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` components (`<KhrGlb />`, `<KhrScene />`, `<KhrCollider />`, `<KhrJoint />`) for React Three Fiber and `@react-three/rapier`, powered by `@khr3/core`.

## Install

```sh
npm install @khr3/r3f @khr3/core @react-three/fiber @react-three/rapier @dimforge/rapier3d-compat react react-dom three
```

## Usage

```tsx
import { Suspense } from "react";
import { Canvas } from "@react-three/fiber";
import { Physics } from "@react-three/rapier";
import { KhrGlb } from "@khr3/r3f";

export function Scene() {
  return (
    <Canvas>
      <Suspense fallback={null}>
        <Physics timeStep="vary">
          <KhrGlb src="/models/scene.glb" />
        </Physics>
      </Suspense>
    </Canvas>
  );
}
```

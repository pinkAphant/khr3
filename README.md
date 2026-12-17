# @khr3/r3f

React Three Fiber integration for glTF physics assets using React Three Rapier. Load a GLB with `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` through `KhrGlb`.

## Install

```sh
npm install @khr3/r3f @react-three/fiber @react-three/rapier @dimforge/rapier3d-compat react react-dom three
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
        <Physics>
          <KhrGlb src="/models/scene.glb" />
        </Physics>
      </Suspense>
    </Canvas>
  );
}
```

`KhrGlb` accepts `src`, group transforms and visibility, a group ref, and `onIntersectionEnter` / `onIntersectionExit` handlers. The asset supplies the physics definitions. Put the component inside a React Three Rapier `Physics` provider.

## Packages

- [@khr3/c12](./src/c12/README.md) — exact cyclotomic transforms and modular placement
- [@khr3/roads](./src/roads/README.md) — seeded road splines and routing
- [@khr3/world](./src/world/README.md) — deterministic editable terrain

## Development

Use Node 24 and run `npm ci`, `npm run typecheck`, and `npm run build` from the repository root.

MIT licensed.

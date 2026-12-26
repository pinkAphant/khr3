# @khr3/r3f

Mount glTF `.glb` assets carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in React Three Fiber and `@react-three/rapier`.

```sh
npm install @khr3/r3f @khr3/core @react-three/fiber @react-three/rapier @dimforge/rapier3d-compat react react-dom three
```

## Load a `.glb` from a URL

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
          <KhrGlb src="/models/pickup.glb" />
        </Physics>
      </Suspense>
    </Canvas>
  );
}
```

## Mount an in-memory asset (`<KhrScene />`)

Pass a pre-parsed `KhrParsedAsset` from `loadKhrGlb`, `readScene`, `compileKhrScene`, or `@khr3/cad`'s `asset.compile()` straight into `<KhrScene />`:

```tsx
import { useMemo } from "react";
import { createKhrAsset } from "@khr3/cad";
import { KhrScene } from "@khr3/r3f";

export function Prop({ fixed = false }: { fixed?: boolean }) {
  const asset = useMemo(() => {
    const cad = createKhrAsset("Crate");
    cad.addBody("Box", {
      motion: "dynamic",
      density: 500,
      parts: [{ shape: { type: "box", size: [1, 1, 1] } }],
    });
    return cad.compile();
  }, []);

  return <KhrScene asset={asset} fixed={fixed} />;
}
```

## Components

- `<KhrGlb src={...} />` — loads a `.glb` via `GLTFLoader` and mounts its visual nodes, rigid bodies, colliders, trigger sensors, and impulse joints.
- `<KhrScene asset={...} fixed? density? onAsset? />` — mounts an already-parsed `KhrParsedAsset`, supporting `fixed` and `density` overrides plus Rapier collision and sensor callbacks.
- `<KhrCollider />` and `<KhrJoint />` — mount individual parsed KHR colliders (including two-radius tapered capsules via `Ball + RoundCone`) or joints onto your own `<RigidBody />` refs. In Rapier 0.19, `JointData.revolute` and `JointData.prismatic` share a single local axis/frame across both bodies, so bounded revolute, prismatic, and position-targeted joints require co-aligned body rest orientations (unbounded revolute bodies may differ only by rotation around the hinge axis).

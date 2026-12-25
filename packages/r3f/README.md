# @khr3/r3f

Declarative `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` primitives for React Three Fiber and `@react-three/rapier`, powered by `@khr3/core`.

## Install

```sh
npm install @khr3/r3f @khr3/core @react-three/fiber @react-three/rapier @dimforge/rapier3d-compat react react-dom three
```

## Usage

### URL / Loader Mount (`<KhrGlb />`)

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

### Pre-Parsed Asset Mount (`<KhrScene />`)

Mount an already-parsed `KhrParsedAsset` from `loadKhrGlb` or `readScene` directly without re-encoding bytes or running `GLTFLoader` twice:

```tsx
import { KhrScene, type KhrParsedAsset } from "@khr3/r3f";

export function PropMount({ asset }: { asset: KhrParsedAsset }) {
  return <KhrScene asset={asset} />;
}
```

### Composable Controller Integration (`<KhrCollider />`, `<KhrJoint />`, `applyKhrBodyMass`)

When an external character or vehicle controller (such as `@pinkaphant/ecctrl`'s `<EcctrlVehicle>`) owns the root `<RigidBody>`, compose parsed colliders, joints, and SI mass properties directly onto that controller's `RapierRigidBody` ref without duplicating collider or joint math:

- `<KhrCollider item={collider} asset={asset} density={...} onCollider={...} />` — mounts all `KHR_implicit_shapes` (including analytical `Ball + RoundCone` tapered capsules, triaxial ellipsoid hulls, `FIX_INTERNAL_EDGES` trimeshes, and infinite `RAPIER.HalfSpace` planes) and triggers.
- `<KhrJoint link={joint} firstRef={chassisRef} />` — binds revolute, prismatic, spherical, and fixed impulse joints + limits/motors, overriding either endpoint ref when attached to an external controller body.
- `applyKhrBodyMass(body, motion, { scale, density, nodeToBody })` — idempotently applies authored `KHR_physics_rigid_bodies` mass, `centerOfMass`, `inertiaDiagonal`, and `inertiaOrientation` (or uniform `density` overrides) without stacking collider densities or resetting live velocities.
- `applyKhrBodyVelocities(body, motion)` & `isLiveRapierBody(world, body)` — spawn-time local-to-world velocity helper and stale-handle guard.

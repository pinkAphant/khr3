# `@khr3/core`

Khronos `KHR_physics_rigid_bodies` + `KHR_implicit_shapes` + `OMI_vehicle_wheel` + `OMI_vehicle_thruster` loader, binary `.glb` exporter, exact solid/surface inertia solver, column-major Rapier WASM heightfields, articulated multi-body assemblies, flap aerodynamics, and `@pinkaphant/ecctrl` vehicle/flight rigs for React Three Fiber.

- **SI Right-Handed Frame**: `1.0 unit === 1.0 metre`, `+Y` up, `+Z` forward. Every node must have baked unit scale `[1, 1, 1]`.
- **Zero Silent Fallbacks**: Malformed `.glb` schemas, non-unit scales, or degenerate zero-area colliders throw `KhrValidationError`.
- **Full API Reference**: [`docs/api-reference.md`](./docs/api-reference.md)

## Quick Start

```tsx
import { Suspense } from "react";
import { Canvas } from "@react-three/fiber";
import {
  PhysicsWorld,
  KhrAssembly,
  KhrHeightfield,
  createHeightfieldGeometry,
  sampleRapierHeightfield,
  useKhrGlb,
} from "@khr3/core";
import { KhrVehicle } from "@khr3/core/vehicle";

const VAULT = "https://khr3.optimuspi.workers.dev/assets";
const heights = sampleRapierHeightfield((x, z) => 2 * Math.sin(x * 0.04) * Math.cos(z * 0.04), -100, -100, 200, 200, 128);
const terrainGeo = createHeightfieldGeometry(heights, 200, 200, 128);

function Scene() {
  const car = useKhrGlb(`${VAULT}/cars/nissan_skyline_r34.glb`);
  const door = useKhrGlb(`${VAULT}/city/door_hinged_single_900x2100.glb`);

  return (
    <PhysicsWorld gravity={[0, -9.81, 0]}>
      <KhrHeightfield heights={heights} segments={128} size={[200, 200]}>
        <mesh geometry={terrainGeo} receiveShadow>
          <meshStandardMaterial color="#3c4a3e" roughness={0.92} />
        </mesh>
      </KhrHeightfield>
      <KhrVehicle bundle={car} position={[0, 2.5, 0]} />
      <KhrAssembly bundle={door} position={[4, 0, 4]} fixedRoot />
    </PhysicsWorld>
  );
}

export default function App() {
  return (
    <Canvas shadows camera={{ position: [0, 6, -12], fov: 55 }}>
      <Suspense fallback={null}>
        <Scene />
      </Suspense>
    </Canvas>
  );
}
```

## Entrypoints & Source Modules

- `@khr3/core` ([`./src/index.ts`](./src/index.ts)):
  - World & Assemblies: `PhysicsWorld` ([`./src/PhysicsWorld.tsx`](./src/PhysicsWorld.tsx)), `KhrAssembly`, `planAssembly` ([`./src/KhrAssembly.tsx`](./src/KhrAssembly.tsx), with `enableCustomGravity`), `KhrCollider`, `KHR_TRIMESH_FLAGS` ([`./src/KhrCollider.tsx`](./src/KhrCollider.tsx)).
  - Loader, Exporter & Mount Lifecycle: `loadKhrGlb`, `createKhrGltfPlugin` ([`./src/loader.ts`](./src/loader.ts)), `useKhrGlb`, `KhrGLTFLoader`, `createScopedGltfLoaderClass` ([`./src/useKhrGlb.ts`](./src/useKhrGlb.ts)), `exportKhrGlb`, `patchGlbJsonChunk` ([`./src/exporter.ts`](./src/exporter.ts)), `ensureHeadlessFileReader` ([`./src/glb.ts`](./src/glb.ts)), `cloneKhrBundle`, `disposeKhrBundle`, `claimBundleMount`, `releaseBundleMount`, `snapshotSceneWithMountedSubtrees` ([`./src/clone.ts`](./src/clone.ts)), `assignRef`, `KhrValidationError` ([`./src/types.ts`](./src/types.ts)).
  - Heightfields: `KhrHeightfield`, `KHR_HEIGHTFIELD_FLAGS`, `sampleRapierHeightfield`, `transposeHeightfieldForRapier`, `createHeightfieldGeometry` ([`./src/heightfield.tsx`](./src/heightfield.tsx)).
  - Mass, Scale & Live-Handle Guards: `computeShapeInertia`, `resolveBodyMassFromColliders`, `jacobiPrincipalInertia`, `computeLumpedMassProps`, `applyRapierBodyMass`, `assertUnitScale`, `assertIdentityWorldScale`, `assertSceneIdentityWorldScale`, `isLiveRapierBody`, `isLiveRapierCollider` ([`./src/inertia.ts`](./src/inertia.ts)).
  - Joints & Flap Aerodynamics: `JointRegistryContext`, `ATTACHED_PANEL_INTERACTION_GROUPS`, `DETACHED_PANEL_INTERACTION_GROUPS`, `buildJointRuntime`, `createRapierImpulseJoint`, `configureJointDrive`, `measureJointCoordinate`, `toggleDrivenJoint`, `isJointOpen`, `openTargetForLimits`, `closedTargetForLimits` ([`./src/joints.ts`](./src/joints.ts)), `applyFlapAerodynamics`, `applyFlapSurfaceAerodynamics`, `evaluateFlapAerodynamics`, `evaluateFlapSurfaceAerodynamics` ([`./src/flapAerodynamics.ts`](./src/flapAerodynamics.ts)).
- `@khr3/core/vehicle` ([`./src/vehicle.tsx`](./src/vehicle.tsx)): `KhrVehicle` (with `enableCustomGravity`, `propellerOverrides`, and internal `<KhrFlapAerodynamics>` from [`./src/KhrFlapAerodynamics.tsx`](./src/KhrFlapAerodynamics.tsx)), `solveWheelLoads` ([`./src/wheelLoads.ts`](./src/wheelLoads.ts)), `mergeVehiclePanelUserData` ([`./src/vehicleJoints.tsx`](./src/vehicleJoints.tsx)).

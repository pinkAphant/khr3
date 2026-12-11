# `@khr3/core` (`0.3.5`)

Khronos `KHR_physics_rigid_bodies` + `KHR_implicit_shapes` + `OMI_vehicle_wheel` + `OMI_vehicle_thruster` loader, binary `.glb` exporter, exact solid/surface inertia solver, 3-stage `CLICK-CLACK` door detents + striker slam torque, 20-byte dyadic $2^{-7}\mathbb{Z}^3$ Yoshimura vehicle crumple kernel, articulated multi-body assemblies, flap aerodynamics, and `@pinkaphant/ecctrl` vehicle/flight rigs for React Three Fiber.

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
  useKhrGlb,
} from "@khr3/core/react";
import { KhrVehicle } from "@khr3/core/ecctrl";

const VAULT = "https://khr3.optimuspi.workers.dev/assets";

function Scene() {
  const car = useKhrGlb(`${VAULT}/cars/nissan_skyline_r34.glb`);
  const door = useKhrGlb(`${VAULT}/city/door_hinged_single_900x2100.glb`);

  return (
    <PhysicsWorld gravity={[0, -9.81, 0]}>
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

- `@khr3/core` ([`./src/index.ts`](./src/index.ts)) — Pure Three.js / Node-safe kernel (zero React / Rapier WASM top-level imports):
  - Loader, Exporter & Mount Lifecycle: `loadKhrGlb`, `createKhrGltfPlugin`, `exportKhrGlb`, `exportSceneToRawGlb`, `patchGlbJsonChunk`, `validateKhrGlb`, `cloneKhrBundle`, `disposeKhrBundle`, `claimBundleMount`, `releaseBundleMount`, `snapshotSceneWithMountedSubtrees`, `KhrValidationError`.
  - Mass, Scale & SI Asset Gate (`@khr3/core` & `@khr3/core/gate`): `computeShapeInertia`, `resolveBodyMassFromColliders`, `jacobiPrincipalInertia`, `computeLumpedMassProps`, `applyRapierBodyMass`, `assertUnitScale`, `assertIdentityWorldScale`, `assertSceneIdentityWorldScale`, `inspectAndNormalizeSiAsset`, `bakeExplicitSiTransform`, `validateSiScene`.
  - Assembly Planning & 3-Stage `CLICK-CLACK` Door Detents: `planAssembly`, `allocateVehiclePanelSlot`, `attachedPanelInteractionGroupsForSlot`, `DOOR_DETENT_STATE` (`0` latched, `1` ajar `-0.14 rad`, `2` open `-1.05 rad`), `applyDoorDetentState`, `applyClosedLatch`, `computeDoorSlamTorqueImpulse`, `buildJointRuntime`, `createRapierImpulseJoint`, `configureJointDrive`.
  - 20-Byte Dyadic $2^{-7}\mathbb{Z}^3$ Vehicle Damage Kernel ([`./src/core/vehicleDamage.ts`](./src/core/vehicleDamage.ts)): `VehicleDamageWords` (`w0..w4`, `20` bytes), `packVehicleDamageBytes`, `unpackVehicleDamageBytes`, `ratchetVehicleImpact`, `repairVehicleZoneStep`, `ratchetGlassHit`, `deformMeshPositionsDyadic` (`1/128 m = 7.8125 mm` snap + Yoshimura triangle-wave folds + cabin survival-cell clamp), `refitBarycentricDecals`, `rollDeterministicJunkWreck`.
- `@khr3/core/react` ([`./src/react.ts`](./src/react.ts)) — React Three Fiber + Rapier WASM components:
  - `PhysicsWorld` (`<Physics timeStep="vary">`), `KhrAssembly`, `KhrCollider`, `useKhrGlb`, `JointRegistryContext`.
  - Triggers (`KHR_physics_rigid_bodies` `trigger.geometry`): loaded into `bundle.triggers` and mounted by `<KhrAssembly onTriggerEnter={(nodeName, payload) => …} onTriggerExit={…}>` as plain Rapier sensors (no mass, never fixed-vs-fixed, never the assembly's own bodies). `<KhrCollider sensor onIntersectionEnter onIntersectionExit>` for a single volume. No collision bitmasks are read from or written to the `.glb`. `KhrVehicle` does not mount triggers yet.
  - Heightfields are not part of `@khr3/core`. Use `@khr3/world/terrain` (`KhrHeightfield`, `sampleRapierHeightfield`, `transposeHeightfieldForRapier`, `createHeightfieldGeometry`).
- `@khr3/core/ecctrl` & `@khr3/core/vehicle` ([`./src/ecctrl.ts`](./src/ecctrl.ts)):
  - `KhrVehicle`, `KhrVehicleJoints`, `solveWheelLoads`, `planVehicleJointParts`, `mergeVehiclePanelUserData`, `KhrFlapAerodynamics`, `applyFlapAerodynamics`, `evaluateFlapSurfaceAerodynamics`.

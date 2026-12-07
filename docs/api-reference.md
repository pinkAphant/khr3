# `@khr3/core` API Reference

`@khr3/core` (`0.3.0`) loads, validates, clones, exports, and simulates `.glb` assets authored with Khronos `KHR_physics_rigid_bodies`, `KHR_implicit_shapes`, `OMI_vehicle_wheel`, and `OMI_vehicle_thruster` across headless Three.js, React Three Fiber (`@react-three/fiber` + `@react-three/rapier`), and `@pinkaphant/ecctrl`.

---

## Coordinate System & Scale Invariants

- **Right-Handed SI Units**: `1.0` scene unit = `1.0 m`, `+Y` up, `+Z` forward, masses in `kg`, inertia in `kg·m²`, stiffness in `N/m` or `N·m/rad` (or `rad/s²` in acceleration mode), impulses in `N·s`.
- **Unit Scale (`[1, 1, 1]`)**: Every node in `bundle.scene` and every `<KhrAssembly>` / `<KhrVehicle>` wrapper must have scale `1`. Non-unit scales throw `KhrValidationError`.
- **Single Physics Clock**: `<PhysicsWorld>` renders `<Physics paused timeStep="vary">`, publishes `world.timestep` in `<TimestepPresync>` before `{children}`, and invokes `useRapier().step(dt)` once in `<TimeStepper>` after `{children}` (`dt = resolvePhysicsStep(paused, delta, timeScale, maxDelta)`).

---

## Modular Entrypoints

### `@khr3/core` ([`../src/index.ts`](../src/index.ts))

Pure headless core (`three` only; zero runtime imports of `react`, `@react-three/fiber`, `@react-three/rapier`, `@dimforge/rapier3d-compat`, or `@pinkaphant/ecctrl`):

```ts
import {
  // Specs, constants & validation error (../src/core/types.ts)
  KhrValidationError,
  KHR_TRIMESH_FLAGS,
  PINNED_KHR_SPECS,
  type KhrAssetBundle,
  type KhrColliderGeometry,
  type KhrImplicitShape,
  type KhrMeshColliderGeometry,
  type KhrSocketPose,

  // GLB loading, decoding, cloning & export (../src/core/loader.ts, ../src/core/decoders.ts, ../src/core/clone.ts, ../src/core/exporter.ts, ../src/core/glb.ts)
  loadKhrGlb,
  createKhrGltfPlugin,
  attachStandardGltfDecoders,
  getSharedDracoLoader,
  DEFAULT_DRACO_DECODER_PATH,
  cloneKhrBundle,
  disposeKhrBundle,
  claimBundleMount,
  releaseBundleMount,
  snapshotSceneWithMountedSubtrees,
  exportKhrGlb,
  encodeRgba8ToPng,
  patchGlbJsonChunk,
  validateKhrGlb,
  ensureHeadlessFileReader,

  // Inertia, mass math & scale assertions (../src/core/inertia.ts)
  computeShapeInertia,
  resolveBodyMassFromColliders,
  jacobiPrincipalInertia,
  computeLumpedMassProps,
  applyRapierBodyMass,
  assertUnitScale,
  assertIdentityWorldScale,
  assertSceneIdentityWorldScale,
  isLiveRapierBody,
  isLiveRapierCollider,

  // Headless assembly planning, joints & step math (../src/core/assemblyPlan.ts)
  planAssembly,
  resolvePhysicsStep,
  resolveHitJoint,
  buildJointRuntime,
  createRapierImpulseJoint,
  configureJointDrive,
  measureJointCoordinate,
  isJointOpen,
  openTargetForLimits,
  closedTargetForLimits,
  ATTACHED_PANEL_INTERACTION_GROUPS,
  DETACHED_PANEL_INTERACTION_GROUPS,

  // SI Gate (../src/core/gate.ts)
  inspectAndNormalizeSiAsset,
  bakeExplicitSiTransform,
  validateSiScene,
} from "@khr3/core";
```

### `@khr3/core/gate` ([`../src/gate.ts`](../src/gate.ts))

Standalone numeric SI gate entrypoint:

```ts
import {
  inspectAndNormalizeSiAsset,
  bakeExplicitSiTransform,
  validateSiScene,
  type SiExtentRange,
  type SiGateOptions,
  type SiGateResult,
  type SiSourceUnit,
  type SiUnitConfidence,
} from "@khr3/core/gate";
```

### `@khr3/core/react` ([`../src/react.ts`](../src/react.ts))

React Three Fiber + Rapier runtime (`@pinkaphant/ecctrl`-free):

```ts
import {
  PhysicsWorld,
  KhrAssembly,
  KhrCollider,
  useKhrGlb,
  KhrGLTFLoader,
  createScopedGltfLoaderClass,
  JointRegistryContext,
  assignRef,
  BundleSceneHost,
  MountSubtreeSlot,
  planAssembly,
  resolvePhysicsStep,
  KHR_TRIMESH_FLAGS,
  type PhysicsWorldProps,
  type KhrAssemblyHandle,
  type KhrAssemblyProps,
  type KhrColliderProps,
} from "@khr3/core/react";
```

### `@khr3/core/ecctrl` ([`../src/ecctrl.ts`](../src/ecctrl.ts)) & `@khr3/core/vehicle` ([`../src/vehicle.ts`](../src/vehicle.ts))

`@pinkaphant/ecctrl` vehicle rig (`@khr3/core/vehicle` re-exports `@khr3/core/ecctrl` for compatibility):

```ts
import {
  KhrVehicle,
  KhrVehicleJoints,
  solveWheelLoads,
  createComChassisFrame,
  mergeVehiclePanelUserData,
  planVehicleJointParts,
  STANDARD_GRAVITY,
  type KhrVehicleProps,
  type KhrVehicleJointsHandle,
  type SolvedWheel,
  type ComChassisFrame,
} from "@khr3/core/ecctrl";
```

---

## Pinned Specification Status (`PINNED_KHR_SPECS`)

| Extension | Status | Reference |
| --- | --- | --- |
| `KHR_implicit_shapes` | Release Candidate | `https://github.com/KhronosGroup/glTF/tree/main/extensions/2.0/Khronos/KHR_implicit_shapes` |
| `KHR_physics_rigid_bodies` | Draft | `https://github.com/eoineoineoin/glTF_Physics/tree/master/extensions/2.0/Khronos/KHR_physics_rigid_bodies` |
| `OMI_vehicle_wheel` | OMI Draft | `https://github.com/omigroup/gltf-extensions/tree/main/extensions/2.0/OMI_vehicle_wheel` |
| `OMI_vehicle_thruster` | OMI Draft | `https://github.com/omigroup/gltf-extensions/tree/main/extensions/2.0/OMI_vehicle_thruster` |

---

## Decoded `KhrAssetBundle` Schema

`loadKhrGlb(buffer, options?)` and `useKhrGlb(url, options?)` return a `KhrAssetBundle`:

| Field | Type | Description |
| --- | --- | --- |
| `scene` | `THREE.Group` | Parsed Three.js scene graph (unit scale verified). |
| `bodies` | `KhrBodySpec[]` | Kinematic & dynamic rigid bodies with colliders, exact `centerOfMass`, `inertiaDiagonal`, `inertiaOrientation`, optional `joint`, `breakaway`, and `role`. |
| `wheels` | `EcctrlWheelTag[]` | Decoded `OMI_vehicle_wheel` and/or `extras.ecctrlWheel` wheel tags with exact hub pivots. |
| `propellers` | `EcctrlPropellerTag[]` | Decoded `OMI_vehicle_thruster` and/or `extras.ecctrlPropeller` rotor & thruster tags. |
| `sockets` | `Record<string, [number, number, number]>` | Named scene-space attachment points. |
| `socketPoses` | `Record<string, KhrSocketPose>` | Full socket poses (`{ name, position, quaternion, parentPartName }`). |
| `totalDynamicMass` | `number` | Sum of `mass` across all non-kinematic bodies (`kg`). |
| `centerOfMass` | `[number, number, number]` | Mass-weighted assembly center of mass in scene space (`m`). |
| `tune` | `Partial<KhrCarConfig>` | Optional car powertrain/steering tune from `scene.extras.tune` or `scene.extras.ecctrl`. |
| `droneTune` | `Partial<KhrDroneConfig>` | Optional drone controller tune from `scene.extras.droneTune`. |
| `flightTune` | `Partial<KhrFlightConfig>` | Optional fixed-wing / 6DOF flight tune from `scene.extras.flightTune`. |

---

## `<KhrAssembly>` & Explicit Joint Primitives

`<KhrAssembly bundle={bundle} position={[x, y, z]} fixedRoot />` mounts single-body props, multi-body articulated mechanisms, and static multi-root compound assemblies:

- **Explicit Joint Controls**: Drive joints via `ref.current.setJointTarget(nodeName, radOrMeters)`, `setRoleTarget(role, target)`, `getJointCoordinate(nodeName)`, or `resolveHitJoint(raycastHit.object)`.
- **Optional Custom Gravity (`applyGravityField`)**: Passing `applyGravityField={(body, dt) => ...}` on `<KhrAssembly>` invokes the callback for each live dynamic body inside `useFrame` when `world.timestep > 0`.
- **Static Multi-Root Compounding**: When `fixedRoot` is `true` and every body in `bundle` is kinematic with zero joints, `<KhrAssembly>` merges all colliders into a single `type="fixed"` Rapier `RigidBody`.

---

## Numeric SI Gate (`@khr3/core/gate`)

- `inspectAndNormalizeSiAsset(root, expectedExtentM, options?)` validates world `Box3` dimensions in SI metres and optionally normalizes `root` and bakes descendant scales into geometry vertices and child positions while preserving pivots, sockets, and `SkinnedMesh` bind matrices / `boneInverses`.
- `validateSiScene(root, expectedExtentM?)` checks SI bounds and unit scales without mutating `root`.
- `bakeExplicitSiTransform(root, sourceUnitOrScale, options?)` bakes an explicit `SiSourceUnit` or positive scale multiplier directly.

---

## Vite Bundler Configuration (`resolve.dedupe`)

When bundling R3F + Rapier + `@pinkaphant/ecctrl` + `@khr3/core` in Vite, dedupe singleton packages:

```ts
export default defineConfig({
  resolve: {
    dedupe: ["react", "react-dom", "three", "@react-three/fiber", "@react-three/rapier", "@dimforge/rapier3d-compat"],
  },
});
```

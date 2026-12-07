# `@khr3/core`

Frame is SI metres (`1.0 unit === 1.0 m`), `+Y` up, `+Z` forward. Every node must have unit scale `[1, 1, 1]` or validation throws `KhrValidationError`.

## Package Entrypoints (`0.3.0`)

- **`@khr3/core`** ([`./src/index.ts`](./src/index.ts), [`./src/core/`](./src/core/)): Pure headless TypeScript (`three` only). Exports GLB loader/exporter/validator, decoders, `encodeRgba8ToPng`, `validateKhrGlb`, `PINNED_KHR_SPECS`, `KHR_TRIMESH_FLAGS`, inertia/mass math, bundle cloning/disposal, SI gate helpers, and headless assembly planning (`planAssembly`, `buildJointRuntime`, `resolveHitJoint`, `resolvePhysicsStep`). Zero runtime imports of `react`, `react/jsx-runtime`, `@react-three/fiber`, `@react-three/rapier`, `@dimforge/rapier3d-compat`, or `@pinkaphant/ecctrl`.
- **`@khr3/core/gate`** ([`./src/gate.ts`](./src/gate.ts), [`./src/core/gate.ts`](./src/core/gate.ts)): Numeric SI gate (`inspectAndNormalizeSiAsset`, `bakeExplicitSiTransform`, `validateSiScene`).
- **`@khr3/core/react`** ([`./src/react.ts`](./src/react.ts), [`./src/react/`](./src/react/)): React Three Fiber + Rapier runtime (`PhysicsWorld`, `KhrAssembly`, `KhrCollider`, `useKhrGlb`, `JointRegistryContext`, `assignRef`, `BundleSceneHost`, `MountSubtreeSlot`, `planAssembly`). Zero imports of `@pinkaphant/ecctrl`.
- **`@khr3/core/ecctrl`** ([`./src/ecctrl.ts`](./src/ecctrl.ts), [`./src/ecctrl/`](./src/ecctrl/)) and compat **`@khr3/core/vehicle`** ([`./src/vehicle.ts`](./src/vehicle.ts)): `@pinkaphant/ecctrl` vehicle rig (`KhrVehicle`, `KhrVehicleJoints`, `solveWheelLoads`, `createComChassisFrame`, `mergeVehiclePanelUserData`).

## Clock & Imperative `useFrame` Contract

`<PhysicsWorld>` ([`./src/react/PhysicsWorld.tsx`](./src/react/PhysicsWorld.tsx)) wraps `<Physics paused timeStep="vary">` in strict step order:

1. **`<TimestepPresync>` (first child):** Runs before scene `useFrame` callbacks and writes `world.timestep = resolvePhysicsStep(paused, delta, timeScale, maxDelta)` (`0` when paused).
2. **`{children}` (middle):** Imperative `useFrame` callbacks read `world.timestep`, mutate refs, and queue impulses for the current frame.
3. **`<TimeStepper>` (last child):** Calls `useRapier().step(dt)` after `{children}` so all vehicle, wheel, thruster, and custom-gravity impulses integrate in the same frame.

## Articulation & Lifecycle Rules

- **Explicit Joint Primitives**: Joint handles expose `getJointCoordinate`, `resolveHitJoint`, `setJointTarget`, and `setRoleTarget`.
- **Custom Gravity on Assemblies**: `<KhrAssembly>` accepts an optional `applyGravityField?: (body: RapierRigidBody, dt: number) => void` prop instead of coupling to external stores.
- **Load & Clone**: Load `.glb` bytes with `loadKhrGlb` or `useKhrGlb` into a `KhrAssetBundle`, clone per concurrent instance via `cloneKhrBundle`, and dispose GPU resources with `disposeKhrBundle`.
- **Loop Discipline**: Keep `THREE.Vector*`, `.clone()`, and `Raycaster` instances module- or ref-scoped inside `useFrame`.
- **Bundler Deduplication**: Configure Vite `resolve.dedupe` for `react`, `react-dom`, `three`, `@react-three/fiber`, `@react-three/rapier`, and `@dimforge/rapier3d-compat`.

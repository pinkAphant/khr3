# `@khr3/core`

Frame is SI metres, `+Y` up, `+Z` forward. Node scale is `[1, 1, 1]` or `KhrValidationError`. Do not edit `ecctrl/src`. The installed vehicle controller is `@pinkaphant/ecctrl`.

## Clock & Imperative `useFrame` Contract

`<PhysicsWorld>` ([`./src/PhysicsWorld.tsx`](./src/PhysicsWorld.tsx)) wraps `<Physics paused timeStep="vary">` in strict `ecctrl` order:

1. **`<TimestepPresync>` (first child):** Runs before scene `useFrame` callbacks and writes `world.timestep = resolvePhysicsStep(paused, delta, timeScale, maxDelta)` (`0` when paused).
2. **`{children}` (middle):** Imperative `useFrame` callbacks (`EcctrlVehicle`, `ShapeCastWheel`, `ThrustPropeller`, `KhrFlapAerodynamics`, pilot/camera refs) read `world.timestep`, mutate refs, and queue impulses for the current frame.
3. **`<TimeControl>` from `@pinkaphant/ecctrl/time` (last child):** Calls `step(dt * timeScale)` after `{children}` so all vehicle, wheel, thruster, flap, and `useBeforePhysicsStep` custom-gravity impulses (`KhrAssembly`, `KhrVehicleJoints`) integrate in the same frame.

## Load path

A driveable file is a `KhrAssetBundle` ([`./src/types.ts`](./src/types.ts)) from `loadKhrGlb` / `useKhrGlb`: `scene`, `bodies`, `wheels`, `propellers`, `sockets`, `totalDynamicMass`, `centerOfMass`, `tune`, `droneTune`, `flightTune`. Mount it with `<KhrVehicle bundle={...}>` ([`./src/vehicle.tsx`](./src/vehicle.tsx)). A second instance is `cloneKhrBundle`. Teardown is `disposeKhrBundle`. `<KhrVehicle>` throws if `colliders` is passed or scale is not unit. Chassis colliders come from the `.glb`.

Raw bytes go through `@khr3/assets/gate` (`inspectGlbBuffer` / `normalizeGlbBuffer`) to scale, seat `Y = 0`, and bake unit node transforms. Maker silos (`garage`, `house`, `flight`, `armory`, `marina`, `body`) author `KHR_physics_rigid_bodies` and emit `.glb` via `exportKhrGlb`.

## Loop rules

`useFrame` mutates refs with zero heap allocations (`THREE.Vector*`, `.clone()`, `Raycaster` stay module- or ref-scoped). JSX gets arrays, `args`, and color strings. One mesh object has one parent. Dispose geometries, materials, and textures explicitly (`disposeKhrBundle`). URL assets go through `useLoader` / `useKhrGlb`. Pointer raycasts on dense meshes use mesh `onClick` or drei `<Bvh>`.

Vite `resolve.dedupe` is `react`, `react-dom`, `three`, `@react-three/fiber`, `@react-three/rapier`, `@dimforge/rapier3d-compat`.

## Koota

Kolmo's world is one `koota` `World`. Traits used by the pilot are `ActorTrait`, `VehicleTrait`, `AssemblyTrait`, `TransformTrait`, `VelocityTrait`, `VehicleTelemetryTrait`, `WorldSessionTrait`, `PilotedTag`, `ToolgunTrait`, and `PilotLink`. Per-frame reads and writes go through trait stores inside `useFrame`. `usePilotSession` handles discrete subscriptions.

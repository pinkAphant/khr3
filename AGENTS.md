# `@khr3/core`

Frame is SI metres, `+Y` up, `+Z` forward. Node scale is `[1, 1, 1]` or `KhrValidationError`. Do not edit `ecctrl/src`. The installed vehicle controller is `@pinkaphant/ecctrl`.

## Clock & Imperative `useFrame` Contract

`<PhysicsWorld>` ([`./src/PhysicsWorld.tsx`](./src/PhysicsWorld.tsx)) wraps `<Physics paused timeStep="vary">` in strict `ecctrl` order:

1. **`<TimestepPresync>` (first child):** Runs before scene `useFrame` callbacks and writes `world.timestep = resolvePhysicsStep(paused, delta, timeScale, maxDelta)` (`0` when paused).
2. **`{children}` (middle):** Imperative `useFrame` callbacks (`EcctrlVehicle`, `ShapeCastWheel`, `ThrustPropeller`, `KhrFlapAerodynamics`, pilot/camera refs) read `world.timestep`, mutate refs, and queue impulses for **this** frame.
3. **`<TimeControl>` from `@pinkaphant/ecctrl/time` (last child):** Calls `step(dt * timeScale)` **after** `{children}` so all vehicle, wheel, thruster, flap, and `useBeforePhysicsStep` custom-gravity impulses (`KhrAssembly`, `KhrVehicleJoints`) integrate in the **same** frame with zero 1-frame phase delay.

**Do NOT fight Rapier or `@pinkaphant/ecctrl`:**
- **Always** keep `<TimeControl>` at the end of `<PhysicsWorld>` and mutate `ref`s imperatively inside `useFrame`.
- **Never** step Rapier before `{children}` (causes a 1-frame phase lag and suspension/tire rest wiggle).
- **Never** inject `parkHold` / fake `brake: true` overrides, external `wheelContactVelocity` mutations, or `setState` inside `useFrame`.

## Load path

A driveable file is a `KhrAssetBundle` ([`./src/types.ts`](./src/types.ts)) from `loadKhrGlb` / `useKhrGlb`: `scene`, `bodies`, `wheels`, `propellers`, `sockets`, `totalDynamicMass`, `centerOfMass`, `tune`, `droneTune`, `flightTune`. Mount it with `<KhrVehicle bundle={...}>` ([`./src/vehicle.tsx`](./src/vehicle.tsx)). A second instance is `cloneKhrBundle`. Teardown is `disposeKhrBundle`. `<KhrVehicle>` throws if `colliders` is passed or scale is not unit. Chassis colliders come from the glb.

Raw bytes are not that bundle. `@khr3/assets/gate` `inspectGlbBuffer` / `normalizeGlbBuffer` scales, seats `Y = 0`, and bakes unit node transforms. The garage, house, flight, and armory import screens are the makers that turn a normalized mesh into `KHR_physics_rigid_bodies` and then `exportKhrGlb`.

## Loop rules

`useFrame` mutates refs. Do not call `setState` from it. Do not allocate `THREE.Vector*`, `.clone()`, or a `Raycaster` inside it. JSX gets arrays, `args`, and color strings, not `new THREE.*`. One mesh object has one parent. `geometry.dispose()` does not free materials or textures. URL assets go through `useLoader` / `useKhrGlb`. Pointer hits on a heavy mesh use mesh `onClick` or drei `<Bvh>`. Drei's README is a catalog. Do not add a package from it because the page names it.

Vite `resolve.dedupe` is `react`, `react-dom`, `three`, `@react-three/fiber`, `@react-three/rapier`, `@dimforge/rapier3d-compat`.

## Koota

Kolmo's world is one `koota` `World`. Traits used by the pilot are `ActorTrait`, `VehicleTrait`, `AssemblyTrait`, `TransformTrait`, `VelocityTrait`, `VehicleTelemetryTrait`, `WorldSessionTrait`, `PilotedTag`, `ToolgunTrait`, and `PilotLink`. Per-frame reads and writes go through the trait stores inside `useFrame`. `usePilotSession` is the discrete subscription. The room does not run a second Rapier world.

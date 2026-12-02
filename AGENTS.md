# `@khr3/core`

Frame is SI metres, `+Y` up, `+Z` forward. Node scale is `[1, 1, 1]` or `KhrValidationError`. Do not edit `ecctrl/src`. The installed vehicle controller is `@pinkaphant/ecctrl`.

## Clock

`<PhysicsWorld>` ([`./src/PhysicsWorld.tsx`](./src/PhysicsWorld.tsx)) is the only stepper. `<Physics>` stays `paused` with `timeStep="vary"`. The first child, `WorldClock`, runs before scene `useFrame` callbacks:

1. `resolvePhysicsStep` ([`./src/physicsStep.ts`](./src/physicsStep.ts)) returns `min(delta, maxDelta) * timeScale`, or `0` when paused or any input is not a positive finite number.
2. That value is written to `world.timestep`.
3. If it is greater than zero, `step(dt)` runs once.

`@react-three/rapier` writes `world.timestep` after `beforeStep`. Publishing it first makes `beforeStep` and `world.step` use one interval. Do not add a second `TimeControl`, a timestep presync, or another `world.step`. Custom gravity in `<KhrAssembly>` ([`./src/KhrAssembly.tsx`](./src/KhrAssembly.tsx)) and `<KhrVehicleJoints>` ([`./src/vehicleJoints.tsx`](./src/vehicleJoints.tsx)) runs in `useBeforePhysicsStep` against that published `timestep`. Wheel, flap, and joint forces that read `world.timestep` in `useFrame` run after this clock and are integrated on the next step. `npm test` covers pause, one falling step, resume, and bounded Keplerian central-gravity orbits in [`./tests/physicsStep.test.ts`](./tests/physicsStep.test.ts).

## Load path

A driveable file is a `KhrAssetBundle` ([`./src/types.ts`](./src/types.ts)) from `loadKhrGlb` / `useKhrGlb`: `scene`, `bodies`, `wheels`, `propellers`, `sockets`, `totalDynamicMass`, `centerOfMass`, `tune`, `droneTune`, `flightTune`. Mount it with `<KhrVehicle bundle={...}>` ([`./src/vehicle.tsx`](./src/vehicle.tsx)). A second instance is `cloneKhrBundle`. Teardown is `disposeKhrBundle`. `<KhrVehicle>` throws if `colliders` is passed or scale is not unit. Chassis colliders come from the glb.

Raw bytes are not that bundle. `@khr3/assets/gate` `inspectGlbBuffer` / `normalizeGlbBuffer` scales, seats `Y = 0`, and bakes unit node transforms. The garage, house, flight, and armory import screens are the makers that turn a normalized mesh into `KHR_physics_rigid_bodies` and then `exportKhrGlb`.

## Loop rules

`useFrame` mutates refs. Do not call `setState` from it. Do not allocate `THREE.Vector*`, `.clone()`, or a `Raycaster` inside it. JSX gets arrays, `args`, and color strings, not `new THREE.*`. One mesh object has one parent. `geometry.dispose()` does not free materials or textures. URL assets go through `useLoader` / `useKhrGlb`. Pointer hits on a heavy mesh use mesh `onClick` or drei `<Bvh>`. Drei's README is a catalog. Do not add a package from it because the page names it.

Vite `resolve.dedupe` is `react`, `react-dom`, `three`, `@react-three/fiber`, `@react-three/rapier`, `@dimforge/rapier3d-compat`.

## Koota

Kolmo's world is one `koota` `World`. Traits used by the pilot are `ActorTrait`, `VehicleTrait`, `AssemblyTrait`, `TransformTrait`, `VelocityTrait`, `VehicleTelemetryTrait`, `WorldSessionTrait`, `PilotedTag`, `ToolgunTrait`, and `PilotLink`. Per-frame reads and writes go through the trait stores inside `useFrame`. `usePilotSession` is the discrete subscription. The room does not run a second Rapier world.

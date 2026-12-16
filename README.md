# KHR3

Load and export glTF physics data with Three.js. The optional React Three Fiber adapter mounts the resulting bodies, joints, and sensors in a Rapier world.

## Load a GLB

```sh
npm install @khr3/core three
```

```ts
import { loadKhrGlb } from "@khr3/core";

const bytes = await (await fetch("/scene.glb")).arrayBuffer();
const bundle = await loadKhrGlb(bytes);
console.log(bundle.scene, bundle.bodies, bundle.triggers);
```

`loadKhrGlb` checks binary framing, then validates Three's parsed JSON before scene construction. Use `validateKhrGlb` separately when you need the issues without loading the scene. Mesh references include the specified mesh's primitives. A child node with its own mesh needs its own collider to participate.

## Run with Rapier

Inside an existing React Three Fiber canvas and React Three Rapier physics provider, set density on the root and part colliders. Rapier calculates the mass properties of each body.

```tsx
import { KhrAssembly, useKhrGlb } from "@khr3/core/react";

function Model() {
  const bundle = useKhrGlb("/scene.glb");
  return <KhrAssembly bundle={bundle} rigidBodyProps={{ density: 3 }}
    partRigidBodyProps={{ density: 2 }} />;
}
```

## Packages

| Package | Use |
| --- | --- |
| `@khr3/core` | KHR physics extensions, GLB I/O, React and Rapier adapters |
| [@khr3/roads](https://github.com/pinkAphant/khr3/blob/main/roads/README.md) | Road splines, T and four-way junctions, banking and clearance |
| [@khr3/world](https://github.com/pinkAphant/khr3/blob/main/world/README.md) | Editable terrain meshes, normals, footprint tests and Rapier heightfields |
| [@khr3/c12](https://github.com/pinkAphant/khr3/blob/main/c12/docs/api-reference.md) | Exact lattice transforms, Street pads, sockets and construction |

Applications compose the four packages. A snapped `Street` tile exposes four exact edge sockets. Pass `edgeSpan(start)` and `edgeSpan(end, true)` from `@khr3/c12` to `connectRoad` from `@khr3/roads`. See the [terminal example](https://github.com/pinkAphant/khr3/blob/main/c12/README.md).

## Upgrading from 0.7

- Move construction imports from `@khr3/core/building` to `@khr3/c12`. Settlement and frontage generation now belong to the host application.
- Replace `@khr3/core/rapier` and internal mounting helpers with `KhrAssembly` from `@khr3/core/react`. Use its ref to access live bodies and joints.
- Pass whole lattice steps and socket indices to C12. Fractional steps now throw instead of rounding toward zero.
- Terrain heights follow Rapier's triangle split. Samples inside nonplanar cells can differ from the previous bilinear interpolation.

## Local build

Use Node.js 22.12 or later and npm from the repository root.

```sh
npm ci
npm run typecheck
npm run build
npm test
npm pack --dry-run --ignore-scripts --workspaces --include-workspace-root
```

`npm test` packs all four builds, installs the archives in a temporary project,
and compiles and runs a TypeScript consumer against the public entry points.
It checks package contents and basic API behavior. It does not run a browser,
simulate physics, or load external fixtures.

## Publishing

All four packages use [publish.yml](.github/workflows/publish.yml). Configure
npm Trusted Publishing separately for each package to allow direct publishing
from this workflow in `pinkAphant/khr3`.

Push a matching version tag or run the workflow on main with the exact
manifest version. It checks all four manifests, builds once, and publishes
only missing versions from the archives installed by the consumer tests.
A failed upload fails the run. Rerunning skips versions already on npm.

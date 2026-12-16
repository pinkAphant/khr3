# KHR3

Load and export glTF physics data with Three.js. The optional React Three Fiber adapter mounts the resulting bodies, joints, and sensors in a Rapier world.

## Load a GLB

```sh
npm install @khr3/core three
```

```ts
import { loadKhrGlb, validateKhrGlb } from "@khr3/core";

const bytes = await (await fetch("/scene.glb")).arrayBuffer();
const report = validateKhrGlb(bytes);
if (!report.valid) throw new Error(report.issues.join("\n"));
const bundle = await loadKhrGlb(bytes);
console.log(bundle.scene, bundle.bodies, bundle.triggers);
```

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
| [@khr3/core](docs/api-reference.md) | KHR physics extensions, GLB I/O, React and Rapier adapters |
| [@khr3/roads](https://github.com/pinkAphant/khr3/blob/main/roads/README.md) | Road splines, routing, branching, banks and clearance |
| [@khr3/world](https://github.com/pinkAphant/khr3/blob/main/world/README.md) | Editable terrain tiles and heightfield sampling |
| [@khr3/c12](https://github.com/pinkAphant/khr3/blob/main/c12/docs/api-reference.md) | Exact lattice transforms, modular construction and settlements |

Roads and terrain are independent. Applications compose them. See the [construction guide](docs/building.md) for placement and settlement examples.

## Local build

Use Node.js 22.12 or later and npm from the repository root.

```sh
npm ci
npm run typecheck
npm run build
npm test
npm pack --dry-run --ignore-scripts --workspaces --include-workspace-root
```

## Publishing

Core publishes from a matching version tag or a manual workflow dispatch on main.
C12, roads and world use their respective manual publishing workflows on
main. Supply the exact manifest version for all manual releases. Configure
npm Trusted Publishing for each package and its workflow before running it.
All workflows run the build and tests before publishing the exact tarball installed by the consumer tests. No release is
created by the local build commands.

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
| [@khr3/core](docs/api-reference.md) | KHR physics extensions, GLB I/O, React and Rapier adapters |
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

## Run the examples

After building, run `npm run demo`. Open the printed URL to switch between the elevator, construction, road and terrain examples. Choose **Source** to see the code for the current example. Use `?size=6x6` for the larger elevator or `/roads.html` for the six pavement cases. The default fixture directory is `../Kolmo/site/public/house`. Set `KHR3_ASSETS` to override it. The two input files are `c12_elevator_3x3.glb` and `c12_elevator_6x6.glb`.

`npm run test:browser` exercises the local build. `KHR3_BROWSER_TEST=1 npm test` also runs Chromium against the installed tarballs. Set `KHR3_CHROME` to a Chromium executable if needed. The default CI test command skips Chromium.

Both GLBs declare 0–6 m limits, a force drive targeting zero, and eight doors with 0.6 m or 1.2 m travel. The original-file physics tests displace each car in zero gravity and check that its authored drive returns it to zero without any demo commands.

The playground supplies destinations. It ramps the target at 2 m/s² up to 2 m/s and requests 44 additional Rapier solver iterations on connected lift parts. The world keeps its default settings. The browser bench checks contact with a 0.0128 kg cube at every 60 Hz step and requires stops within 2 cm. This tolerance is specific to the fixed-step bench. The playground uses variable steps.

### Tested runtime

The playground uses React and React DOM 19.2.7, Fiber 9.6.1, Drei 10.7.7, Three 0.184.0, React Three Rapier 2.2.0 and Rapier compat 0.19.2. The demo uses the host physics world. The cube contact test does not exercise an ecctrl character.

Two diagnostics remain visible with these versions. Fiber constructs the deprecated Three Clock. Rapier compat's zero-argument initializer passes a positional buffer to its generated WASM initializer. Changing the application's call to `init({})` cannot change that internal call.

## Publishing

All four packages use [publish.yml](.github/workflows/publish.yml). Configure
npm Trusted Publishing separately for each package to allow direct publishing
from this workflow in `pinkAphant/khr3`.

Set the repository variable `KHR3_ASSETS_URL` to an HTTPS directory containing both original GLBs to enable release browser checks. The workflow verifies both SHA-256 digests before testing. An unset variable produces an explicit skip warning. The default push and PR jobs remain fixture-independent.

Push a matching version tag or run the workflow on main with the exact
manifest version. It checks all four manifests, builds once, and publishes
only missing versions from the archives installed by the consumer tests.
A failed upload fails the run. Rerunning skips versions already on npm.

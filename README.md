# KHR3

Read and write glTF physics with Three.js. A GLB can carry a mesh, its collision shapes, and the joints that let its parts move. Use `@khr3/core` to inspect or export the file. Add `@khr3/core/react` when you want to simulate it in a React Three Fiber scene.

## Choose a package

| Package | Start here | Reference |
| --- | --- | --- |
| [@khr3/core](https://www.npmjs.com/package/@khr3/core) | Load a GLB, inspect bodies, export colliders or mount a Rapier assembly | [GLB and React APIs](https://github.com/pinkAphant/khr3/blob/main/docs/api-reference.md) |
| [@khr3/c12](https://www.npmjs.com/package/@khr3/c12) | Snap modular pieces together at 30° intervals | [Placement and support](https://github.com/pinkAphant/khr3/blob/main/c12/docs/api-reference.md) |
| [@khr3/roads](https://www.npmjs.com/package/@khr3/roads) | Join road sections and generate pavement for rendering and collision | [Roads and junctions](https://github.com/pinkAphant/khr3/blob/main/roads/docs/api-reference.md) |
| [@khr3/world](https://www.npmjs.com/package/@khr3/world) | Generate terrain, edit heights and check a building footprint | [Terrain and heightfields](https://github.com/pinkAphant/khr3/blob/main/world/docs/api-reference.md) |

Each package installs independently and includes TypeScript declarations. Open `node_modules/@khr3/<package>/docs/api-reference.md` to read the guide for your installed version.

## Inspect a GLB

```sh
npm install @khr3/core three
```

Pass the bytes from a fetch response or a local file. This function returns a list you can use in a scene inspector.

```ts
import { disposeKhrBundle, loadKhrGlb } from "@khr3/core";

export async function inspect(bytes: Uint8Array) {
  const bundle = await loadKhrGlb(bytes);
  try {
    return bundle.bodies.map(body => ({
      node: body.nodeName,
      shapes: body.colliders.map(c => c.shape.type),
      joint: body.joint?.kind
    }));
  } finally {
    disposeKhrBundle(bundle);
  }
}
```

For a visual preview, add `bundle.scene` to your Three.js scene and keep the bundle alive until you remove it. To validate bytes without creating a scene, use `validateKhrGlb(bytes)`.

## Mount a model in React Three Fiber

```sh
npm install @khr3/core three react@19 react-dom@19 @react-three/fiber@9 @react-three/rapier@2 @dimforge/rapier3d-compat@0.19
```

Place this component inside your existing `Canvas` and `Physics` providers. Wrap the loading boundary in `Suspense`. The host owns physics stepping and the camera.

```tsx
import { KhrAssembly, useKhrGlb } from "@khr3/core/react";

export function Assembly({ url }: { url: string }) {
  const bundle = useKhrGlb(url);
  return <KhrAssembly bundle={bundle} />;
}
```

The [core guide](https://github.com/pinkAphant/khr3/blob/main/docs/api-reference.md) covers exporting a dynamic body, looking up a joint by name, trigger callbacks and cache lifetime.

## Moving from 0.7

- Import construction and placement from `@khr3/c12`. The host application owns settlements and frontage.
- Import `KhrAssembly` from `@khr3/core/react` and use its ref for bodies and joints.
- Use integral C12 steps and socket indices. Fractional inputs now throw.
- Import terrain functions from `@khr3/world`. Height queries follow Rapier's triangle split, which can change the result inside a nonplanar cell.

## Moving from 0.9

The 0.10 React adapter lets Rapier calculate mass, center of mass and inertia from geometry and density. Authored `motion.mass`, `centerOfMass` and inertia remain asset metadata. Set `rigidBodyProps.density` and `partRigidBodyProps.density` when the simulation needs a different density. Existing 2.0 GLBs remain readable. Unsupported glTF versions are now rejected consistently through the production plugin and hook.

Read [release verification and limitations](https://github.com/pinkAphant/khr3/blob/main/docs/release-readiness.md) before adopting the adapter for a new simulation.

## Build from source

Use Node.js 24 or 26 at the repository root. `.nvmrc` selects 24, the version used for publishing.

```sh
npm ci
npm run typecheck
npm run build
npm test
npm run test:browser
```

The release check first installs Core with Three.js alone. It then installs all four archives and the React peers, compiles and loads the guide examples, mounts a Rapier assembly, and checks collision filtering, structural support, road crossings and terrain raycasts. Strict TypeScript consumers need no path mappings or skipped library checks. The React entry supplies the missing React Three Rapier 2.2 math aliases through Rapier's public types.

After building, run `npx playwright install chromium` and `npm run test:browser`. Chromium checks ETC1S and UASTC compressed KTX2 fixtures through the production GLB loader, GPU upload/readback, preload and mounted hook. Both CI and publishing require this check. To inspect it interactively, run `npm run serve:test` and open [the local WebGL test](http://127.0.0.1:5197/scripts/preload.html).

A matching `vX.Y.Z` tag starts [publish.yml](https://github.com/pinkAphant/khr3/blob/main/.github/workflows/publish.yml). Each npm package must authorize that workflow in `pinkAphant/khr3` for direct publishing. Reruns skip versions already on npm.

`npm run test:published` downloads the exact manifest version of all four packages from npm and repeats the installed-consumer checks against those registry archives.

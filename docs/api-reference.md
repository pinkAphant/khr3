# @khr3/core API reference

Use `npm install @khr3/core three` for reading and writing GLBs. The optional React adapter lives at `@khr3/core/react`. The root entry works in a Three.js app or a Node script.

## Export a dynamic box and read it back

This example creates the model in memory. The mesh and collider both measure 1 × 0.5 × 1 metres. Give each physics node a unique name so the exporter can match it to a Three.js object.

```ts
import { BoxGeometry, Mesh, MeshStandardMaterial, Scene } from "three";
import { disposeKhrBundle, exportKhrGlb, loadKhrGlb, validateKhrGlb } from "@khr3/core";

const scene = new Scene();
const crate = new Mesh(new BoxGeometry(1, 0.5, 1), new MeshStandardMaterial());
crate.name = "Crate";
crate.position.y = 3;
scene.add(crate);

const bytes = await exportKhrGlb(scene, [{
  nodeName: crate.name,
  motion: { mass: 2 },
  collider: { shape: { type: "box", size: [1, 0.5, 1] }, friction: 0.6 }
}]);
crate.geometry.dispose();
crate.material.dispose();

const report = validateKhrGlb(bytes);
if (!report.valid) throw new Error(report.issues.join("\n"));
const bundle = await loadKhrGlb(bytes);
try {
  const body = bundle.bodies.find(b => b.nodeName === "Crate");
  if (body?.mass !== 2 || body.colliders[0]?.shape.type !== "box")
    throw new Error("Crate mass or shape changed in transit");
} finally {
  disposeKhrBundle(bundle);
}
```

`exportKhrGlb(root, specs, sceneExtras?)` resolves to an `ArrayBuffer`. Save it as a .glb file or pass it directly to the loader. The third argument stores application metadata on the scene. Use `exportSceneToRawGlb(root, options?)` for binary output from the Three.js exporter without the physics authoring step.

## Choose the node data

A `KhrExportNodeSpec` names an exported node and supplies the data you want attached to it. Use XYZ vectors and XYZW quaternions. Keep dimensions in metres, masses in kilograms and angles in radians.

| Field | What to supply |
| --- | --- |
| `motion` | Give a moving body its mass and optional initial velocities. Use `isKinematic: true` for a body driven by the host. Omit motion for a static collider with no moving ancestor. |
| `collider` | Supply a primitive `shape` or a `meshNodeName` with `convexHull`. Material settings include friction, restitution and their combine modes. |
| `trigger` | Supply one geometry source as for a collider. A trigger reports overlap without contact response. |
| `joint` | Supply `connectedNodeName` and a kind of `fixed`, `spherical`, `revolute` or `prismatic`. Set the axis in the child attachment frame. Limits are a lower and upper pair. |
| `extras`, `extensions` | Store node metadata and additional extension data. |

Box `size` holds the three full lengths. A sphere takes `radius`. Capsules and cylinders take `height`, `radiusTop` and `radiusBottom`. A plane takes `sizeX`, `sizeZ` and `doubleSided`. Mesh colliders refer to an exported mesh by name. On load, a convex hull supplies vertex positions and a triangle mesh supplies positions and indices.

A joint's optional `frame` is local to the child and defaults to its origin. The matching `connectedFrame` is local to the connected node. For a door, put the pivot at the hinge and use a vertical axis. The following spec assumes the scene contains named Door and Frame nodes.

```ts
import type { KhrExportNodeSpec } from "@khr3/core";

export const door: KhrExportNodeSpec = {
  nodeName: "Door",
  motion: { mass: 12 },
  collider: { shape: { type: "box", size: [1, 2, 0.05] } },
  joint: {
    kind: "revolute", connectedNodeName: "Frame", axis: [0, 1, 0],
    frame: { translation: [-0.5, 0, 0] }, limits: [0, Math.PI / 2]
  }
};
```

## Inspect bytes or load a scene

`validateKhrGlb(bytes)` accepts an ArrayBuffer or Uint8Array. Check `valid` and `issues` before using the parsed `gltf` document. A bad header or unreadable JSON can throw `KhrValidationError`. Catch exceptions as well as checking the report when accepting files.

`loadKhrGlb(bytes, options?)` resolves to a `KhrAssetBundle`. For a URL, check the fetch response and pass its `arrayBuffer()` result. In Node, a buffer from `readFile` works directly.

| Bundle field | Use |
| --- | --- |
| `scene` | Add this Three.js group to your scene for a visual preview. |
| `bodies` | Inspect each node's object, pose, motion and colliders. |
| `joints` | Inspect connections, anchors, limits, drives and any `unsupported` reason. `definition` retains the source joint data. |
| `triggers` | Find the owner by `ownerBodyNodeName`. A null owner means a stationary volume. |
| `json`, `diagnostics`, `collisionFilters` | Read original metadata, loader messages and filter definitions when present. |

To make two independent scene instances, call `cloneKhrBundle(template)` for each. Remove each instance from its parent before calling `disposeKhrBundle(instance)`. Dispose the template when you finish cloning. The bundle tracks shared resources. Avoid disposing individual shared textures or geometries while another instance uses them.

### Decoders and existing loaders

Use `dracoDecoderPath` and `ktx2TranscoderPath` to point at decoder directories. Pass `false` to disable automatic attachment. For KTX2 in a browser, call `configureSharedKtx2Renderer(renderer, path)` with the matching path, or pass a configured `ktx2Loader`. When you provide your own `loader` without decoder options, its existing decoder setup stays in effect.

For an existing Three.js loading pipeline, register `createKhrGltfPlugin()` with a GLTFLoader. Read the result at `gltf.userData[KHR_BUNDLE_USERDATA_KEY]`. To inspect a parsed GLTF directly, use `extractKhrBundleFromGltf(gltf)`.

## React Three Fiber and Rapier

Install the adapter peers alongside core and Three.js.

```sh
npm install react@19 react-dom@19 @react-three/fiber@9 @react-three/rapier@2 @dimforge/rapier3d-compat@0.19
```

Mount this component inside Canvas, Suspense and Physics. Pass the URL of a GLB with a trigger. The callback looks up live objects at the time of the event.

```tsx
import { useRef } from "react";
import { KhrAssembly, useKhrGlb, type KhrAssemblyHandle } from "@khr3/core/react";

export function Doorway({ url }: { url: string }) {
  const bundle = useKhrGlb(url);
  const assembly = useRef<KhrAssemblyHandle>(null);
  return <KhrAssembly
    ref={assembly} bundle={bundle} fixedRoot
    onTriggerEnter={(name, event) => {
      const handle = assembly.current;
      if (!handle) return;
      console.log(name, event.other.rigidBody?.handle, handle.getBody("Door"));
      for (const key of handle.jointNames) console.log(key, handle.getJoint(key));
    }}
    onTriggerExit={name => console.log("Left", name)}
  />;
}
```

- `KhrAssembly` accepts a position and a rotation or quaternion. Use unit scale. Bake size changes into geometry and physics data before export. `fixedRoot` anchors the root. The host steps the simulation.
- `getBody(name)` and `getJoint(name)` return null when the object is unavailable. Use `jointNames` to discover live joint keys. Tree connections use the child body name. Additional connections use the first attachment name, with a numeric suffix such as `#2` on collisions.
- For a single collider under a Rapier rigid body, pass a loaded collider spec as the `c` prop to `KhrCollider`. Disable automatic colliders on that body if you supply the whole collision shape yourself.
- `useKhrGlb(url, options?)` suspends while loading and manages its mounted clone. For browser preloads pass `useKhrGlb.preload(url, { renderer: gl })` for KTX2 support, or set `ktx2TranscoderPath: false` on both calls for assets without KTX2. Without a renderer, browser preloading with KTX2 enabled waits for the mounted hook. Use matching loader options for `useKhrGlb.clear(url, options)`.

An imported joint keeps the two attachment frames in the GLB, independent of the collider geometry. `KhrAssembly` calls React Three Rapier’s `useFixedJoint`, `useSphericalJoint`, `useRevoluteJoint` and `usePrismaticJoint`. Generic constraints use `useImpulseJoint` with a Rapier descriptor. The scene hierarchy positions bodies once. The full joint list includes closed loops. Check `bundle.diagnostics` for soft limits and force-capped motors that Rapier 0.19 cannot represent. Those limits and motors stay inactive.

Rapier calculates mass, center of mass and inertia from collider geometry and density. Set `rigidBodyProps.density` for roots or `partRigidBodyProps.density` for articulated parts in kg/m³. Otherwise the collider density or Rapier default applies. Authored GLB mass properties remain available as metadata and do not override simulation. Collision system names share 16 bits per Rapier world, including the default system. Rapier uses one friction coefficient, so the adapter prefers dynamic friction and falls back to static friction. The GLB retains both.

KHR3 validates and writes glTF 2.0 with the legacy shapes extension. The [physics specification](https://github.com/KhronosGroup/glTF/pull/2424) is a review draft. The validator, byte loader, production plugin and React hook reject unsupported document versions and minimum versions. `PINNED_KHR_SPECS` links the exact legacy definitions used for compatibility. The [glTF 2.1 draft](https://github.com/KhronosGroup/glTF/tree/draft-2.1/specification/2.1) introduces core shapes, unified file references, external assets and GLB version 3. These are not implemented. Keep existing assets in 2.0 format; changing a version string is not a migration.

See [release verification and limitations](./release-readiness.md) for tested behavior and adapter approximations, including material combine precedence.

## Edit metadata without rebuilding meshes

```ts
import { packJsonToGlb, parseGlbJson, patchGlbJsonChunk } from "@khr3/core";

const original = packJsonToGlb({ asset: { version: "2.0" } });
const edited = patchGlbJsonChunk(original, doc => {
  doc.extras = { ...doc.extras, revision: 2 };
});
console.log(parseGlbJson(edited).extras?.revision); // 2
```

`patchGlbJsonChunk` writes a new buffer and keeps trailing chunks. Revalidate after changing references. `parseGlbJson` reads the document alone. `packJsonToGlb` creates a JSON-only GLB, useful for small test fixtures.

# @khr3/core

Read and write glTF 2.0 `.glb` files carrying Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` natively on Three.js `GLTFLoader` and `GLTFExporter` (`includeCustomExtensions: true`). Runs with no React or Rapier dependency (`exportKhrGlb` in Node requires a `FileReader` polyfill due to Three's `GLTFExporter`).

```sh
npm install @khr3/core three
```

## Tag and export a Three.js scene as a physics `.glb`

```ts
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { createKhrLoaderPlugin, exportKhrGlb } from "@khr3/core";

const scene = new THREE.Scene();
const crate = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.6, 0.8));
crate.name = "Crate";
crate.position.set(0, 1.5, 0);
scene.add(crate);

const glb = await exportKhrGlb(scene, [
  {
    node: crate,
    motion: { mass: 24 },
    collider: {
      shape: { type: "box", size: [0.8, 0.6, 0.8] },
      dynamicFriction: 0.7,
      restitution: 0.1,
    },
  },
]);

const loader = new GLTFLoader();
loader.register(createKhrLoaderPlugin());
const gltf = await loader.parseAsync(glb, "");
const parsed = gltf.userData.khr;
console.log(parsed.bodies.length, parsed.shapes?.length); // 1, 1
```

Use `compileKhrScene(scene, specs, sceneExtras)` when you want the same `KhrParsedAsset` structure directly in memory without serializing to `.glb` bytes.

## Main entry points

| Call | Purpose |
| --- | --- |
| `createKhrLoaderPlugin(options?)` | Register on Three.js `GLTFLoader` to attach the parsed `KhrParsedAsset` to `gltf.userData.khr`. |
| `createKhrExporterPlugin(root, specs?, sceneExtras?)` | Register on Three.js `GLTFExporter` (`includeCustomExtensions: true`) to emit `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`. |
| `exportKhrGlb(root, specs?, sceneExtras?, options?)` | Serialize a `THREE.Object3D` tree with `GLTFExporter` + `createKhrExporterPlugin` into a `.glb`, preserving `userData`, `gltfExtensions`, and `AnimationClip[]`. |
| `readScene(gltf, src?)` | Extract bodies, colliders, triggers, 6-DOF joints (`lockedAxes`, `axisBounds`, `drives`, independent local `SE(3)` frames `a` and `b`), and animations from a loaded `GLTF`. |
| `compileKhrScene(root, specs?, sceneExtras?)` | Build a `KhrParsedAsset` in memory matching export + reload (clones the source scene once up front and once inside `readScene` to keep node/mesh snapshots immutable). |
| `compileKhrJointLimits(limits)` | Compile `KHR_physics_rigid_bodies` `limits[]` into a 6-bit `lockedAxes` mask and 6-slot per-axis `axisBounds` tuple. |

### GLB inspection

Use `@khr3/core/glb` for binary inspection without mounting a Three.js scene.
`validateKhrGlb(bytes)` returns a report with `valid`, `issues` and `gltf`.
Malformed headers throw `KhrValidationError`. `parseGlbJson(bytes)` reads the JSON
chunk and `patchGlbJsonChunk(bytes, edit)` returns a fresh GLB while preserving
subsequent chunks. These functions accept array buffers and typed array views.

### Editable assemblies

Use `loadKhrGlb(bytes)` from `@khr3/core/bundle` to validate GLB bytes and
resolve the body hierarchy, triggers, joint drives, collision filters and mesh
references. A custom GLTFLoader can register `createKhrGltfPlugin()` to
obtain the same assembly in `gltf.userData.khrBundle`. The compact scene
projection remains available as `gltf.userData.khr`.

Keep a template for reuse. Mount each `cloneKhrBundle(template)` once and
call `disposeKhrBundle(instance)` on release. Geometry, skeleton and texture
resources stay alive until their last registered owner is released. Dispose
the template when evicting it. The root `exportKhrGlb` function also works
headlessly with RGBA DataTextures and temporarily mounted subtrees.

Use `compileKhrBundle(root, specs, extras)` from `@khr3/core/bundle` to
construct an editable assembly directly from the authored scene and export
specifications. It shares the scene graph compiler and GLB joint decoder
with the compact and binary paths. `collectCanonicalSockets` resolves
named anchors relative to the asset and identifies their owning rigid bodies.

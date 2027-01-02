# @khr3/core

Read and write glTF 2.0 `.glb` files carrying Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` natively on Three.js `GLTFLoader` and `GLTFExporter` (`includeCustomExtensions: true`). Runs with no React or Rapier dependency.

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

## Breakaway joints

Add `breakaway: { maxForceN: 50, maxTorqueNm: 25 }` to a joint specification to set a force limit in newtons and a torque limit in newton-metres. Each threshold is optional and must be positive and finite when present.

`exportKhrGlb` writes the limits to `extras.khr3.breakaway` on the physics joint. The loader restores them on `asset.joints[i].breakaway`. The React Three Fiber integration applies them to the native Rapier joint and reports breaks through `onBreakaway`.

## Main entry points

| Call | Purpose |
| --- | --- |
| `createKhrLoaderPlugin(options?)` | Register on Three.js `GLTFLoader` to attach the parsed `KhrParsedAsset` to `gltf.userData.khr`. |
| `createKhrExporterPlugin(root, specs?, sceneExtras?)` | Register on Three.js `GLTFExporter` (`includeCustomExtensions: true`) to emit `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`. |
| `exportKhrGlb(root, specs?, sceneExtras?, options?)` | Serialize a `THREE.Object3D` tree with `GLTFExporter` + `createKhrExporterPlugin` into a `.glb`, preserving `userData`, `gltfExtensions`, and `AnimationClip[]`. |
| `readScene(gltf, src?)` | Extract bodies, colliders, triggers, 6-DOF joints (`lockedAxes`, `axisBounds`, `drives`, independent local `SE(3)` frames `a` and `b`), and animations from a loaded `GLTF`. |
| `compileKhrScene(root, specs?, sceneExtras?)` | Build a `KhrParsedAsset` in memory matching export + reload (clones the source scene once up front and once inside `readScene` to keep node/mesh snapshots immutable). |
| `compileKhrJointLimits(limits)` | Compile `KHR_physics_rigid_bodies` `limits[]` into a 6-bit `lockedAxes` mask and 6-slot per-axis `axisBounds` tuple. |
| `loadKhrGlb(bytes, loader?)` | Load GLB bytes through the plugin, in a browser or Node. Pass a `GLTFLoader` to add decoders. |
| `registerKhrPlugins(loader, options?)` | Register the decoder on your own `GLTFLoader` and claim both extension names. |

The plugin is the only decoder. It fills in schema defaults, loads meshes that only physics uses, and
throws `KhrValidationError` on a value or reference that cannot be mounted. For full schema validation use the
[glTF validator](https://github.com/eoineoineoin/glTF-Validator).

### GLB containers

`@khr3/core/glb` reads and writes the container without Three.js. `parseGlbJson(bytes)` returns the JSON,
`patchGlbJsonChunk(bytes, edit)` returns a fresh GLB with the binary chunks unchanged, and
`packJsonToGlb(json, rest?)` builds one. A damaged container throws `KhrValidationError`.

## Saving a loaded asset

`exportKhrAsset(asset)` writes a loaded asset back to GLB: its scene and `userData` as they are in memory, with the
bodies, colliders, joints, shapes and materials it was loaded with.

```ts
const asset = await loadKhrGlb(bytes);
asset.scene.userData.checkpoint = 2;
const saved = await exportKhrAsset(asset);
```

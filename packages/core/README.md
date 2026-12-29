# @khr3/core

Read and write glTF 2.0 `.glb` files carrying Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` natively on Three.js `GLTFLoader` and `GLTFExporter` (`includeCustomExtensions: true`). Runs in Node or the browser with no React or Rapier dependency.

```sh
npm install @khr3/core three
```

## Tag and export a Three.js scene as a physics `.glb`

```ts
import * as THREE from "three";
import { exportKhrGlb, loadKhrGlb } from "@khr3/core";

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

const parsed = await loadKhrGlb(glb);
console.log(parsed.bodies.length, parsed.shapes?.length); // 1, 1
```

Use `compileKhrScene(scene, specs, sceneExtras)` when you want the same `KhrParsedAsset` structure directly in memory without serializing to `.glb` bytes.

## Main entry points

| Call | Purpose |
| --- | --- |
| `exportKhrGlb(root, specs?, sceneExtras?, options?)` | Serialize a `THREE.Object3D` tree (via `GLTFExporter` with `includeCustomExtensions: true` + optional body/collider/trigger/6-DOF joint specs) into a `.glb`, preserving `userData`, `gltfExtensions`, and `AnimationClip[]`. |
| `loadKhrGlb(bytes, options?)` | Parse `.glb` bytes via `GLTFLoader` (`MeshoptDecoder` + headless Node texture stubs) into a `KhrParsedAsset`. |
| `readScene(gltf, src?)` | Extract bodies, colliders, triggers, 6-DOF joints (`lockedAxes`, `axisBounds`, `drives`, independent local `SE(3)` frames `a` and `b`), and animations from a loaded `GLTF`. |
| `compileKhrScene(root, specs?, sceneExtras?)` | Build a `KhrParsedAsset` in memory matching `loadKhrGlb(await exportKhrGlb(...))` in a single clone pass. |
| `compileKhrJointLimits(limits)` | Compile `KHR_physics_rigid_bodies` `limits[]` into a 6-bit `lockedAxes` mask and 6-slot per-axis `axisBounds` tuple. |

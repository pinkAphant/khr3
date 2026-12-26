# @khr3/core

Read, validate, and write glTF 2.0 `.glb` files carrying Khronos `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in Three.js. Runs in Node or the browser with no React or Rapier dependency.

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
| `exportKhrGlb(root, specs, sceneExtras?)` | Serialize a `THREE.Object3D` tree + body/collider/trigger/joint specs into a validated `.glb`, preserving `userData` and `AnimationClip[]`. |
| `loadKhrGlb(bytes, options?)` | Validate and parse `.glb` bytes (with `MeshoptDecoder` and headless texture stubs in Node) into a `KhrParsedAsset`. |
| `readScene(gltf, src?)` | Extract bodies, colliders, triggers, joints, animations, and `khrColliderOnly` visibility state from a loaded `GLTF`. |
| `compileKhrScene(root, specs, sceneExtras?)` | Build a `KhrParsedAsset` in memory matching `loadKhrGlb(await exportKhrGlb(...))`. |
| `validateKhrGlb(bytes)` | Validate GLB chunk layout and `KHR_physics_rigid_bodies` / `KHR_implicit_shapes` references without Three.js loading. |
| `decomposeTaperedCapsule(height, rBottom, rTop)` | Decompose a two-radius `KHR_implicit_shapes` capsule into an exact `Ball + RoundCone` pair and closed-form mass properties. |
| `polyhedronMassProperties(positions, indices, density?)` | Exact divergence-theorem volume, center of mass, and principal inertia `(inertiaDiagonal, inertiaOrientation)` for a closed triangle mesh. |
| `combineRigidMassProperties(parts)` | Parallel-axis (Steiner) composition and 3×3 Jacobi diagonalization across rigid parts. |
| `bakeKhrClearance(asset, options?)` | Compute resting and joint-swept OBB clearance envelopes across revolute and prismatic limits on a `KhrParsedAsset`. |

## Joint rest-frame contract

In Rapier 0.19, `JointData.revolute` and `JointData.prismatic` share one local axis/frame across both connected bodies. Accordingly, `readScene` requires bounded revolute, prismatic, and position-targeted motor joints to share co-aligned body rest orientations (unbounded revolute joints may differ strictly by rotation around the hinge axis itself).

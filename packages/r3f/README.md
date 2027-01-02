# @khr3/r3f

Mount glTF `.glb` assets carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in React Three Fiber and `@pinkaphant/react-three-rapier`.

```sh
npm install @khr3/r3f @khr3/core @react-three/fiber @pinkaphant/react-three-rapier @pinkaphant/rapier3d-simd-compat react react-dom three
```

## Scaling and collider metadata

Use `@pinkaphant/rapier3d-simd-compat` 0.21.7 or newer with `@pinkaphant/react-three-rapier` 2.2.7 or newer. Nonuniformly scaled spheres, capsules and cylinders use native curved shapes. For explicit, unlocked principal inertia, Rapier applies Parry’s fixed-mass scaling through `scaleMassProperties`. Uniform scale multiplies the principal moments by the squared size. Zero moments lock rotation in the authored principal frame. For a locked body under non-uniform scale the loader warns and retains each free moment that cannot be derived exactly.

A box or cylinder shape may carry `extras.khr3.borderRadius`, which rounds its edges and needs a uniform scale. Otherwise the edges stay sharp, with a warning.

Each authored joint mounts as one Rapier joint. Distance and cone limits couple their axes while drives keep their individual axes. Soft limits use stiffness and damping on the same joint.

Each collider carries its own static and dynamic friction. Omitted combine modes use `Unset`, so an explicit mode on the other collider takes precedence.

## Breakaway joints

Set `joint.breakaway` when exporting a joint with `@khr3/core`. For example, `{ maxForceN: 50, maxTorqueNm: 25 }` lets the joint break when the force exceeds 50 N or the torque exceeds 25 N·m. Omit either threshold to leave that limit open.

Pass `onBreakaway` to `KhrGlb` or `KhrScene` to receive the parsed joint and the force and torque measured on the breaking step. Rapier disables the joint and emits one event. The bodies can make contact again if their collision filters allow it.

```tsx
<KhrGlb
  src="/models/arm.glb"
  onBreakaway={(joint, forceN, torqueNm) => {
    console.log("Joint broke", joint, forceN, torqueNm);
  }}
/>
```

## Load a `.glb` from a URL

```tsx
import { Suspense } from "react";
import { Canvas } from "@react-three/fiber";
import { Physics } from "@pinkaphant/react-three-rapier";
import { KhrGlb } from "@khr3/r3f";

export function Scene() {
  return (
    <Canvas>
      <Suspense fallback={null}>
        <Physics timeStep="vary">
          <KhrGlb src="/models/pickup.glb" />
        </Physics>
      </Suspense>
    </Canvas>
  );
}
```

## Mount an in-memory asset (`<KhrScene />`)

Pass a pre-parsed `KhrParsedAsset` from `GLTFLoader` (`createKhrLoaderPlugin`), `readScene`, or `compileKhrScene` straight into `<KhrScene />`:

```tsx
import { useMemo } from "react";
import * as THREE from "three";
import { compileKhrScene } from "@khr3/core";
import { KhrScene } from "@khr3/r3f";

export function Prop() {
  const asset = useMemo(() => {
    const scene = new THREE.Scene();
    const box = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
    box.name = "Box";
    scene.add(box);
    return compileKhrScene(scene, [
      { node: box, motion: { mass: 500 }, collider: { shape: { type: "box", size: [1, 1, 1] } } },
    ]);
  }, []);

  return <KhrScene asset={asset} />;
}
```

## Compressed `.glb` assets, preloading & WebGPU best practices

`<KhrGlb />` enables Draco (`KHR_draco_mesh_compression`) and Meshopt (`EXT_meshopt_compression`) out of the box, and supports KTX2 GPU textures (`KHR_texture_basisu`) across both **R3F v10 WebGPU (`state.renderer`)** and **R3F v9 WebGL (`state.gl`)** without triggering `state.gl` deprecation warnings:

```tsx
// Self-host WASM decoders in production to avoid external CDN latency / CSP issues:
KhrGlb.setDecoderPath("/wasm/draco/");
KhrGlb.setKTX2TranscoderPath("/wasm/basis/");

// Preload with the modern options object:
KhrGlb.preload("/models/pickup.glb", { draco: true, meshopt: true, ktx2: true });

// Mount with KTX2 transcoding and custom GLTFLoader plugins:
<KhrGlb
  src="/models/pickup.glb"
  ktx2
  extendLoader={(loader) => {
    // Register additional Three.js GLTFLoaderPlugin hooks if needed
  }}
/>;

// Evict Suspense cache entries or tear down decoder Web Worker pools on shutdown:
KhrGlb.clear("/models/pickup.glb");
KhrGlb.disposeDecoders();
```

- **Why `@khr3/r3f` wraps `GLTFLoader` directly instead of `@react-three/drei`:** Drei 11's package barrels re-export CommonJS browser modules (`detect-gpu`) and `three/webgpu` globals that break unbundled Node ESM test harnesses. Wrapping `three/addons/loaders/*` directly keeps `@khr3/r3f` tree-shakeable and 100% runnable in headless Node + Rapier WASM tests while matching Drei 11's `{ draco, meshopt, ktx2, extendLoader }` API.

## Components

- `<KhrGlb src={...} draco? meshopt? ktx2? extendLoader? />` — loads a `.glb` via `three/addons` `GLTFLoader` (registering `createKhrLoaderPlugin` plus Draco, Meshopt, and WebGPU/WebGL KTX2 decoders) and mounts its visual nodes, rigid bodies, colliders, trigger sensors, and impulse joints.
- `<KhrScene asset={...} onAsset? />` — the mount `<KhrGlb />` and `<KhrCad />` render through, for an asset already in memory.

Both take `onCollisionEnter`, `onCollisionExit`, `onIntersectionEnter`, `onIntersectionExit` and `onContactForce`.

## Tapered shapes

Tapered cylinders and capsules mount as exact `TaperedCylinder` and `TaperedCapsule` colliders, not hulls or a ball-and-cone stand-in. pinkAphant made both shapes at every layer khr3 uses:

- the shapes in Parry
- `ColliderDesc.taperedCylinder` and `ColliderDesc.taperedCapsule` in Rapier, shipped as [`@pinkaphant/rapier3d-simd-compat`](https://github.com/OptimusPi/rapier)
- `<TaperedCylinderCollider />` and `<TaperedCapsuleCollider />` in [`@pinkaphant/react-three-rapier`](https://github.com/OptimusPi/react-three-rapier)

## Conformance

`npm test` mounts every official [glTF_Physics](https://github.com/eoineoineoin/glTF_Physics) model in Rapier and checks its behaviour.

# @khr3/r3f

Mount glTF `.glb` assets carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` in React Three Fiber and `@pinkaphant/react-three-rapier`.

```sh
npm install @khr3/r3f @khr3/core @react-three/fiber @pinkaphant/react-three-rapier @pinkaphant/rapier3d-simd-compat react react-dom three
```

## Scaling and collider metadata

For non-uniform scale with explicit, unlocked principal inertia, use a Rapier build that exports `scaleMassProperties` (tested with 0.21.5). The 0.21.4 package lacks this API and the loader raises an error for that operation. Uniform scale multiplies the principal moments by the squared size. Zero moments lock rotation in the authored principal frame. For a locked body under non-uniform scale the loader warns and retains each free moment that cannot be derived exactly.

A box or cylinder shape may carry `extras.khr3.borderRadius`, which rounds its edges and needs a uniform scale. Otherwise the edges stay sharp, with a warning.

Every joint limit in the spec holds: on one, two or three axes, hard or soft. A limit one Rapier joint cannot hold gets a helper joint of its own, so `link.ref` does not report the force that limit carries.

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

# @khr3/core

KHR3 loads `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` from glTF into Three.js. It maps authored motion, shapes, materials, collision filters, triggers and joints. The host provides the physics world and advances time.


## Load a GLB

```ts
import { loadKhrGlb, disposeKhrBundle } from "@khr3/core";

const bytes = await (await fetch('/scene.glb')).arrayBuffer();
const asset = await loadKhrGlb(bytes);
console.log(asset.bodies, asset.triggers);
disposeKhrBundle(asset);
```

`loadKhrGlb` accepts an ArrayBuffer or Uint8Array. The result contains the Three.js scene, bodies and triggers. Unrelated extensions and extras remain available through Three.js. To use an existing GLTFLoader, register `createKhrGltfPlugin()` and read the bundle from `gltf.userData[KHR_BUNDLE_USERDATA_KEY]`.

For KTX2 textures, call `configureSharedKtx2Renderer(renderer)` before `loadKhrGlb` or `useKhrGlb.preload`. If you specify a custom transcoder path, pass it as the second argument and use the same path when loading. The React hook detects support with the canvas renderer when it mounts.

Use metres and +Y up. Keep the assembly mount at unit scale. The loader scales collision geometry using the glTF node’s world scale. It uses native primitives for boxes, spheres, cylinders and capsules when possible. Tapers and nonuniformly scaled round shapes use a sampled convex hull. Bake sheared transforms before loading. Use `cloneKhrBundle` for independently mounted instances of a headless bundle.

## Mount in React Three Fiber

```tsx
import { KhrAssembly, useKhrGlb } from "@khr3/core/react";

function Model({ url }: { url: string }) {
    const bundle = useKhrGlb(url);
    return <KhrAssembly bundle={bundle} />;
}
```

Mount the model inside the application’s `<Physics>` provider. The hook manages the instance lifetime. Each body has its own Rapier handle.

| Authored motion | Rapier behavior |
| --- | --- |
| No motion on this node or its ancestors | Fixed collider |
| Collider under a motion node | Attached to the nearest motion body |
| `motion: {}` | Dynamic body with collider-derived mass properties |
| `motion.isKinematic: true` | Velocity-based kinematic body. Use `fixedRoot` to freeze a kinematic root |

Initial velocities are rotated from node space into world space. A child with its own motion is independent of its parent’s velocity and gravity factor.

An assembly ref exposes `getBody(nodeName)`, `getJoint(nodeName)` and `jointNames`. The first two return native Rapier handles or `null`. Revolute and prismatic joints retain their authored limits independently of any motor position target. Fixed joints retain the relative pose. The loader preserves `maxForce` on the drive. The Rapier 0.19 adapter rejects capped drives because the JavaScript motor API cannot enforce the cap.

Set `rigidBodyProps={{ density: 3 }}` for roots and `partRigidBodyProps={{ density: 2 }}` for articulated parts, in kg/m³. Standalone `KhrCollider` accepts `density` directly. Rapier computes mass, center of mass and inertia from the solid colliders. Omit density for Rapier's default. GLB loading and exporting preserve KHR motion data. The React assembly ignores authored mass and inertia at runtime.

Triggers mount as zero-density sensors. Triggers and solid colliders use the same collision group mapping. Triggers may report other bodies in the same assembly. `onTriggerEnter` and `onTriggerExit` receive the trigger node name and intersection payload.

## Read live bodies without rerendering

```tsx
import { useRef } from "react";
import { useFrame } from "@react-three/fiber";
import { KhrAssembly, useKhrGlb, type KhrAssemblyHandle } from "@khr3/core/react";

function Elevator({ onHeight }: { onHeight: (y: number) => void }) {
    const bundle = useKhrGlb("/c12_elevator_3x3.glb");
    const assembly = useRef<KhrAssemblyHandle>(null);
    useFrame(() => {
        const car = assembly.current?.getBody("elevator_lift");
        if (car) onHeight(car.translation().y);
    });
    return <KhrAssembly bundle={bundle} ref={assembly} />;
}
```

This reads the body's world Y, including its starting offset. Resolve handles from the mounted ref each frame, since unmounting invalidates them. Use React Three Rapier’s `useBeforePhysicsStep` for commands that must run once per physics step. The host owns time stepping.

`useKhrGlb.preload(url)` primes the loader cache. Each hook receives its own scene instance. `useKhrGlb.clear(url)` evicts the cached template while mounted instances keep their shared resources. Pass the same loader options to clear a specific custom cache entry.

## KHR asset I/O

`validateKhrGlb(bytes)` throws `KhrValidationError` for unreadable framing or JSON. For a readable document, inspect `valid` and `issues` for chunk ordering, reference and KHR field errors. It checks a subset of glTF. Successful validation does not guarantee a supported Rapier assembly. Inspect `bundle.diagnostics` after loading. `exportKhrGlb(scene, specs, sceneExtras?)` writes KHR data for named nodes. Mesh colliders and triggers reference the exported glTF mesh index. Use `exportSceneToRawGlb` for a Three.js scene without authored physics.

## Compatibility

Use `@khr3/core` with Three.js for GLB I/O. For `@khr3/core/react`, add React 19, React DOM 19, React Three Fiber 9, React Three Rapier 2.2 and Rapier 3D Compat 0.19.2. The old building and native Rapier subpaths have been removed. Use `@khr3/c12` for construction.

The adapter supports trees of fixed, revolute and prismatic joints. The exporter accepts local `frame` and `connectedFrame` translations and rotations. It writes two attachment nodes. The loader resolves each to the nearest motion body or a fixed reference. Older assets using `geometry.node` with direct body links use their starting pose as zero travel. Check `bundle.diagnostics` for compatibility details. Generic constraints, cycles, multiple drives, soft limits and capped drives cannot be mounted. The original tables remain available in `bundle.json`.

Collision filters preserve their authored names. At mount, one bit is reserved for the default group and 15 more are available per asset. Different assets may map the same name to different bits or different names to the same bit. Coordinate cross-asset filtering in the application.

A force motor can settle short of its target under gravity. The host controls solver iterations. The adapter leaves authored targets unchanged and lets collider density determine runtime mass properties, which can differ from authored motion values.

The implementation follows the [KHR rigid bodies draft](https://github.com/eoineoineoin/glTF_Physics/tree/master/extensions/2.0/Khronos/KHR_physics_rigid_bodies) and Rapier’s [mass property](https://rapier.rs/docs/user_guides/javascript/rigid_body_mass_properties/) and [body type](https://rapier.rs/docs/user_guides/javascript/rigid_body_type/) conventions.

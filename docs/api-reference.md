# @khr3/core

KHR3 loads `KHR_physics_rigid_bodies` and `KHR_implicit_shapes` from glTF into Three.js. It maps authored motion, shapes, materials, collision filters, triggers and joints. The host provides the physics world and advances time.

The [construction guide](./building.md) covers exact C12 placement, atomic blueprints, removal, roads and the read-only MCP tool.

## Load a GLB

```ts
import { loadKhrGlb, disposeKhrBundle } from "@khr3/core";

const asset = await loadKhrGlb(bytes);
console.log(asset.bodies, asset.triggers);
disposeKhrBundle(asset);
```

`loadKhrGlb` accepts an ArrayBuffer or Uint8Array. The result contains the Three.js scene, bodies and triggers. Unrelated extensions and extras remain available through Three.js. To use an existing GLTFLoader, register `createKhrGltfPlugin()` and read the bundle from `gltf.userData[KHR_BUNDLE_USERDATA_KEY]`.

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

An assembly ref exposes `getBody(nodeName)`, `getJoint(nodeName)` and `jointNames`. The first two return native Rapier handles or `null`. Revolute and prismatic joints retain their authored limits independently of any motor position target. Fixed joints retain the relative pose. The loader preserves `maxForce` on the drive. The Rapier 0.19 adapter does not enforce it.

Set `rigidBodyProps={{ density: 3 }}` for roots and `partRigidBodyProps={{ density: 2 }}` for articulated parts, in kg/m³. Standalone `KhrCollider` accepts `density` directly. Rapier computes mass, center of mass and inertia from the solid colliders. Omit density for Rapier's default. GLB loading and exporting preserve KHR motion data. The React assembly ignores authored mass and inertia at runtime.

Triggers mount as zero-density sensors. Triggers and solid colliders use the same collision group mapping. Triggers may report other bodies in the same assembly. `onTriggerEnter` and `onTriggerExit` receive the trigger node name and intersection payload.

## KHR asset I/O

`validateKhrGlb(bytes)` reports GLB framing and KHR schema errors. `exportKhrGlb(scene, specs, sceneExtras?)` writes KHR data for named nodes. Mesh colliders and triggers reference the exported glTF mesh index. Use `exportSceneToRawGlb` for a Three.js scene without authored physics.

## Compatibility

Use `@khr3/core` for GLB I/O, `@khr3/core/rapier` for native plans and joints, `@khr3/core/react` for components and `@khr3/core/building` for construction. Applications supply their own world, stepping and controllers. The assembly adapter supports fixed, revolute and prismatic joints in a tree of bodies. Separate joint-frame nodes and general multi-axis constraints remain unsupported.

The implementation follows the [KHR rigid bodies draft](https://github.com/eoineoineoin/glTF_Physics/tree/master/extensions/2.0/Khronos/KHR_physics_rigid_bodies) and Rapier’s [mass property](https://rapier.rs/docs/user_guides/javascript/rigid_body_mass_properties/) and [body type](https://rapier.rs/docs/user_guides/javascript/rigid_body_type/) conventions.

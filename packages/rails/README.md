# @khr3/rails

Build a pair of solid rails from one 3D centerline. The only runtime dependency is `@khr3/spline`.

```sh
npm install @khr3/spline @khr3/rails
```

```ts
import { splineFromPoints } from "@khr3/spline";
import { railTrack, railMesh } from "@khr3/rails";

const path = splineFromPoints([[0, 0, 0], [8, 1, 20], [-8, 4, 55], [0, 5, 80]], { step: 0.3 });
const track = railTrack(path, {
  gauge: 1.435,
  cant: s => 0.08 * Math.sin(2 * Math.PI * s / path.length),
});
const { positions, indices } = railMesh(track, { width: 0.07, height: 0.15 });
const { pos, tangent, left, up, edges } = track.at(12);
```

`gauge` is the clear gap between the inner faces, measured in the track frame. The default is 1.435 m. `edges` is the pair of inner top corners in right-to-left order. The spline runs midway between them. Each rectangular rail extends outward by `width` and down by `height` (defaults above).

`cant` is a constant angle or a pure function of 3D station in meters. Positive radians raise the left rail relative to the transported spline frame. The default is zero. Use a continuous angle through full turns. On a loop the end angles must agree modulo 2π. Choose a spline step that resolves the roll. The mesh rejects jumps of half a turn or more between samples.

`railMesh` emits indexed XYZ `Float32Array` positions and `Uint32Array` triangles. Open ends are capped. Closed rings share seam vertices. Use local coordinates to preserve centimeter-scale detail. A collapsed profile or a corner moving backward between samples raises a `RangeError`. Distant parts of a route can still intersect.

## Export a static KHR physics GLB

Use the same geometry for rendering and the collider. With `three` and `@khr3/core` installed, continue the example above.

```ts
import * as THREE from "three";
import { exportKhrGlb } from "@khr3/core";

const geometry = new THREE.BufferGeometry();
geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
geometry.setIndex(new THREE.BufferAttribute(indices, 1));
const rails = new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ flatShading: true }));
const scene = new THREE.Scene();
scene.add(rails);
const glb = await exportKhrGlb(scene, [
  { node: rails, collider: { meshNode: rails, convexHull: false } },
]);
```

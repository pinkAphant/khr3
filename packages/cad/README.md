# @khr3/cad

Build parametric parts in Node or the browser. The package uses Three.js and @khr3/core. It has no editor, DOM, physics engine or React dependency.

Install with `npm install three @khr3/cad`. Use meters, kilograms and radians.

```ts
import { dragLandmark, drivenAxis, boxMassProperties } from '@khr3/cad'

const height = dragLandmark({
  id: 'height', label: 'Height', value: 1.2, min: 1, max: 2,
  position: [0, 1.2, 0], tangent: [0, 1, 0]
}, [0, 0.1, 0])
const pane = boxMassProperties([0.004, 0.4, 0.8], 2500)
const slide = drivenAxis({
  kind: 'prismatic', axis: [0, -1, 0], limits: [0, 0.35],
  positionTarget: 0.175, stiffness: 120, damping: 22
})
```

Supply the full displacement since pointer down in local coordinates. The tangent describes meters per parameter unit. The result is clamped to the declared range. Rebuild from the resulting value for identical pointer and headless edits.

For adjacent solids, pass a shared indexed surface to `panelSolid(surface, tag, thicknessM)`. Provide one face tag per triangle and a common inward unit-thickness offset per vertex. Preserve the same quantizer and thickness across a seam. Outer source index i maps to inner index -1-i. Missing tags return null. Use the loft, shell, profile, material and mass helpers to build the rest of the assembly.

`boxMassProperties` assumes a uniform box centered in its principal frame. `drivenAxis` provides normalized axis, limits and one motor. Supply body references and local anchors when assembling a joint. Export via @khr3/core. Save editable parameters separately from the GLB.

Use `implicitCollider(spec)` to promote convex boxes and sampled circular primitives to KHR implicit shapes. It preserves the collider's local pose and material and returns uncertain cases unchanged. Circular fits require full rings at intervals no wider than 30 degrees. Keep low-sided prisms and irregular bodies as hulls.

Pass a domain, registered archetype keys and optional JSON extras to `workstationSchema(schema, keys)`. It validates membership and copies the input so edits do not mutate menu defaults.

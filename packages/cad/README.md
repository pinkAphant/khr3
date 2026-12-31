# @khr3/cad

Compile JSON CAD documents into Three.js scenes and glTF 2.0 `.glb` files carrying `KHR_physics_rigid_bodies` and `KHR_implicit_shapes`, and mount them interactively in React Three Fiber and Rapier.

```sh
npm install @khr3/cad three
```

- `@khr3/cad` runs in Node or the browser on `three`, `@khr3/core`, and `@khr3/c12` without React or a DOM. Pass an initialized Rapier module for native mass properties.
- `@khr3/r3f` exports `<KhrCad />` for `@react-three/fiber` and `@pinkaphant/react-three-rapier` with live joint simulation, landmark drag handles, two-stage `maxForce` latches, and `forceImpulse()` / `torqueImpulse()` breakaway thresholds.

## Authoring units

Set `document.units` to `m` (default), `mm`, `cm`, `in` or `ft`. This supplies the length of bare coordinates, profile dimensions, joint travel and handle displacement. Bare linear velocity uses that length per second and inertia uses kg times that length squared. Density stays kg/m³, mass kg, time seconds, angular velocity rad/s and angles radians except fields ending in `Deg`.

A parameter's own unit governs its default, bounds, step and numeric overrides. You can also pass a tagged override such as `{ width: { value: 12, unit: "in" } }`. Use `compiled.values` for editors and `compiled.siValues` for physics. Handle tangents are authored as document lengths per displayed parameter unit. World tangents are meters per displayed unit.

In a millimeter document with a 20 cm parameter named `width`, `width + 10` yields 0.21 m and `width * 0.5` yields 0.1 m. Use `width + in(1)` for a one-inch addition or `{ value: 1, unit: "in" }` for a standalone measurement. Adding mass to length or using an angle as a radius throws. Use `evalCadMeasurement(document, expr, "m")` for document expressions. The two-argument `evalCadExpr` calculator has no parameter unit metadata.

To bind custom socket, trigger, body or scene metadata to a measurement, use an explicit leaf such as `{ radius: { $cad: "diameter / 2", unit: "m" } }` inside `extras`. The compiler checks the dimension and writes the SI value. Other JSON values, including strings beginning with `$`, remain data.

When migrating pre-0.33 documents, remove manual conversions on parameter references. Numeric multipliers remain ordinary arithmetic. The optional GLB scene extras retain the source document and display values for editing. Physics and geometry use SI regardless of whether those extras are included.

## Native collider mass

Pass `{ rapier }` to `createKhrAsset(name, { rapier })` or `compileCadDocument(document, overrides, { rapier })` after `await rapier.init()`. This lets Rapier compute rounded volumes, indexed mesh mass and mixed-density inertia. The same module can be passed to `implicitVolume(shape, rapier)` and `implicitShapeMetrics(shape, rapier)`.

Boxes, cylinders and cones use outer dimensions. For example, a box of size `[2, 1, 1]` with `borderRadius: 0.1` uses core half-extents `[0.9, 0.4, 0.4]`. At density 1 it weighs approximately 1.967003 kg. Rounding affects the collider and mass properties. The visual primitive keeps its original geometry.

For a closed convex mesh, supply `{ type: "convexMesh", vertices, indices }` as the collider shape. Use a `Float32Array` of XYZ coordinates and a `Uint32Array` of triangle indices. A positive `borderRadius` expands the mesh outward. For a concave indexed mesh, use `type: "convexDecomposition"` to request native VHACD.

## Compile a hinged chest to `.glb`

```ts
import { compileCadDocument, type KhrCadDocument } from "@khr3/cad";

export const hingedChest: KhrCadDocument = {
  name: "HingedChest",
  params: [
    { id: "width", label: "Width", unit: "m", default: 0.6, min: 0.2, max: 1.6 },
    { id: "height", label: "Height", unit: "m", default: 0.4, min: 0.15, max: 1.2 },
    { id: "depth", label: "Depth", unit: "m", default: 0.4, min: 0.2, max: 1.2 },
    { id: "wall", label: "Wall Thickness", unit: "m", default: 0.02, min: 0.008, max: 0.05 },
  ],
  bodies: [
    {
      id: "Base",
      motion: "fixed",
      solids: [
        {
          kind: "hollowBox",
          name: "Tub",
          size: ["$width", { param: "height", Sub: "$wall" }, "$depth"],
          thickness: "$wall",
          open: "+y",
          at: [0, { expr: "(height - wall) * 0.5" }, 0],
        },
      ],
    },
    {
      id: "Lid",
      motion: { mass: 1.2 },
      solids: [
        {
          kind: "box",
          name: "LidSlab",
          size: ["$width", "$wall", "$depth"],
          at: [0, { expr: "height - wall * 0.5" }, 0],
        },
      ],
      joint: {
        parent: "Base",
        kind: "revolute",
        anchor: { on: { body: "Lid", part: "LidSlab", edge: ["-z", "-y"] }, towards: "+y" },
        rangeDeg: [0, 110],
        latchTorqueNm: 4.0,
        damping: 0.5,
      },
    },
  ],
};

const compiled = compileCadDocument(hingedChest);
const glbBytes = await compiled.toGlb();
```

### Lofting cross-sections

A solid with `kind: "loft"` joins corresponding vertices of successive rings.
Use consistently wound, equally sampled sections with convex caps and omit
the repeated closing point. Each coordinate accepts a length expression.
Use `colliderMode: "trimesh"` for concave surfaces or the default
`"convexHull"` for convex solids. As with sweeps, a hull spans recesses.

```js
const section = z => [[0, 0, z], ["width", 0, z], ["width", 1, z], [0, 1, z]]
const solid = { kind: "loft", rings: [section(0), section("length")], density: 650 }
```

For direct geometry work, `@khr3/cad/mesh` exposes Three.js mesh operations
including section lofts, profile extrusion, mitered shells and swept tubes.
These accept metres. Pass `snapToLattice: false` to keep unsnapped coordinates
when using grid-based builders. Document lofts disable snapping automatically.

### Measured overrides

Parameter overrides can use expressions referencing other parameters, including
forward references. For example, `{ diameter: { value: 800, unit: "mm" }, radius: "diameter / 2" }`
sets two length parameters. Cyclic references, unknown names and incompatible
dimensions throw. For independent authoring tools, `resolveCadMeasurements`
takes a record of `{ unit, input }` entries and returns values in the declared
units. Bare numbers inherit the field unit.

Use `@khr3/cad/mass` for analytical box, sphere, tapered cylinder and capsule
moments, and mesh integration. Round hull moments assume unit density.
`integrateObjectMassProperties(object, root, options)` integrates visible solids by
volume and open surfaces by area times shell thickness, in the frame of root.
Supply `densityKgPerM3` and `shellThicknessM` for the material being measured.

### Fabrication and export

`taggedPanel(surface, tag, thicknessM, quantize)` preserves outer seams,
snaps inner coordinates to millimetres by default and returns null for absent
tags. Use `panelSolid` for exact coordinates and required tags. For known
convex partitions, `panelCells` accepts a face classifier returning the cell
name or null to omit the face. Otherwise it merges adjacent convex prisms.

`@khr3/cad/fabrication` provides machining profiles, lathe, spring and strut
builders, joint-local bounds, mesh clipping and triangle counts.
`@khr3/cad/finish` provides flat-normal baking and material preparation for GLB.

### Declarative recipes

`@khr3/cad/declarative` accepts schema and recipe objects, JSON or the
browser-safe YAML subset. Use `compileDeclarative(schema, recipe)` for
a canonical editable document and its compiled instance. Use
`lowerDeclarative(schema, recipe, archetype, library)` for document-only
authoring. A library may supply a material palette, resolve base archetypes
and instantiate external recipes.

Numeric parameters use their declared unit. Overrides accept a number,
a measurement such as `{value: 85, unit: "cm"}`, or a formula such as
`"length / 2"`. A parameter's optional `expression` follows edits to its
dependencies. Its optional `displayUnit` affects presentation only.
Use the embedded `khrCad.document` and `khrCad.overrides` to recompile
a GLB with dependencies intact. The resolved `values` field is a snapshot.

`@khr3/cad/mechanics` provides collider volume, assembly centre of mass,
wheel mass and suspension load calculations. The chassis design budget
reports minimum-mass clamps. Use physical collider mass properties for
the simulation itself.

### Drawings and displacement

Use `@khr3/cad/ascii` to compile a text drawing into an editable CAD document.
Pass a glyph dictionary to `createDrawingCompiler`. Each entry supplies its
ASCII expansion and a function that constructs solids at the drawing pitch.
`@khr3/cad/drawing` records the shared vertex table behind separate moving
panels. `@khr3/cad/parts` constructs vertex-colored solids and C12 sections.

`@khr3/cad/hull` lofts station sections in meters and computes closed convex
displacement cells. Station widths are half-beams. Use the returned cell
vertices with the convex shape input of `@khr3/cad/hydro` for buoyancy.
The solver integrates clipped volume and first moments against local water
planes. Apply forces before each rigid body step. Fluid density is in kg/m³.

### Assembly editing

`compileCadDocument(document, overrides).toBundle()` creates an independent
runtime hierarchy with the same resolved extras, sockets, constraints and
editable inputs as a GLB export. Geometry and material resources are shared.
Call `applyAssemblyEdits` from `@khr3/cad/mechanics` on a fresh build to
change density, friction, restitution or drive targets. Travel is a fraction
of the original stop range. Use `placeAssemblySockets` for assembly-space
socket positions under translated or rotated mounts.

`@khr3/cad/aero` includes section-based airfoils, articulated rotors and
landing gear. `@khr3/cad/fittings` builds seats, helm controls, propellers
and deck fittings. For garment conforming and bind-pose weight transfer use
`@khr3/cad/skinning` with the optional `three-mesh-bvh` peer installed.

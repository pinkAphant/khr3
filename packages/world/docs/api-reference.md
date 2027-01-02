# @khr3/world terrain reference

Use `npm install @khr3/world` and import from `@khr3/world`. Coordinates are in meters, with Y up. The package returns arrays that work without a renderer or physics engine.

## Generate a tile and sample a point

```ts
import { makeTerrain, terrainSurface, height, terrainNormal } from "@khr3/world";

const tile = makeTerrain(42, {
  originX: 100, originZ: -20, columns: 5, rows: 3, spacing: 2,
  amplitude: 0
});
tile.heights[1 * tile.columns + 2] = 4;
const hit = terrainSurface(tile, 104, -18);
console.log(hit.height);                    // 4
console.log(height(tile, 103, -18));        // 2
console.log(terrainNormal(tile, 103, -18)); // upward unit vector
```

`makeTerrain(seed, options)` returns a `Heightfield`. The five required options form a `Grid`. The origin is the first vertex. Columns run along +X and rows along +Z. Both counts must be safe integers of at least two. Spacing must be positive. The optional noise amplitude defaults to 10 m and wavelength to 64 m. A wavelength must be positive. All numeric inputs must be finite.

The example spans X = 100…108 and Z = −20…−16. Five vertices make four cells. To load your own elevations, provide a `Heightfield` with the five grid fields and a row-major `Float32Array` named `heights` of length `columns * rows`.

## How a point hits a triangle

`terrainSurface(tile, x, z)` returns `{ height, normal }`. The two shorter queries above return the corresponding field. All three include the far boundary and throw `RangeError` outside it.

Each cell splits from its +X corner to its +Z corner. For local cell fractions u and v, the first triangle contains the origin corner and includes u + v = 1. The second contains the opposite corner. This matters on a ridge. If only the opposite corner is raised, the center still lies on the flat diagonal. Normals can change abruptly across it.

## Check the entire footprint

```ts
import { canPlaceOnTerrain, makeTerrain } from "@khr3/world";

const ground = makeTerrain(1, {
  originX: 0, originZ: 0, columns: 5, rows: 5, spacing: 1, amplitude: 0
});
const fits = () => canPlaceOnTerrain(ground, [[0, 0], [4, 0], [4, 4], [0, 4]], {
  maxSlope: Math.PI / 12, maxElevationDifference: 0.25
});
console.log(fits()); // true
ground.heights[2 * ground.columns + 2] = -1;
console.log(fits()); // false, even though all four corners are level
```

Use a simple polygon of at least three XZ pairs. Concave outlines work. Leave off the repeated closing vertex. The check clips the footprint against terrain triangles and tests both limits in `TerrainConstraints` across the covered area.

- `maxSlope` ranges from 0 to π/2 radians from horizontal.
- `maxElevationDifference` is the nonnegative difference allowed between the lowest and highest covered points, in meters.

A site outside the grid or above either limit returns `false`. Invalid limits, self-intersections and zero-area outlines can raise `RangeError`.

## Build matching Three.js and Rapier surfaces

Install `three` and `@pinkaphant/rapier3d-simd-compat` for this integration. Call the function after initializing Rapier. It returns geometry and a descriptor for a stationary collider.

```ts
import { BufferAttribute, BufferGeometry } from "three";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { terrainMesh, sampleRapierHeightfield, type Heightfield } from "@khr3/world";

export function surfaces(tile: Heightfield) {
  const { positions, indices } = terrainMesh(tile);
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(new BufferAttribute(indices, 1));
  geometry.computeVertexNormals();

  const { rows, columns, spacing, originX, originZ } = tile;
  const width = (columns - 1) * spacing;
  const depth = (rows - 1) * spacing;
  const collider = RAPIER.ColliderDesc.heightfield(
    rows - 1, columns - 1, sampleRapierHeightfield(tile),
    { x: width, y: 1, z: depth }
  ).setTranslation(originX + width / 2, 0, originZ + depth / 2);
  return { geometry, collider };
}
```

Mesh vertices already use world coordinates. Keep the mesh at the origin. Rapier centers its grid, so the translation belongs on the collider. `sampleRapierHeightfield` copies elevations into column-major order at `column * rows + row`. Pass cell counts to Rapier, with rows first.

`terrainMesh` returns Float32 XYZ positions, Uint32 triangle indices and Float32 `faceNormals`. Triangle i uses three indices and one XYZ normal, both starting at offset 3i. Use the face normal for contact and the computed vertex normals above for smooth shading. If adjacent positions collapse at Float32 precision, move the grid closer to the origin or increase spacing.

## Keep edits across a seam

Place the east tile at `originX + (columns - 1) * spacing`, with the same seed, spacing and noise settings. The west tile’s final column coincides with the east tile’s first column. Write a changed height to both copies. At a shared corner update all tiles that own the vertex. Save edits separately if you regenerate tiles from a seed.

Point queries read the grid immediately. Mesh buffers and Rapier samples are snapshots. Rebuild affected surfaces after editing and release the old geometry and collider through the host application.

## Cut-and-fill grading for roads and building footprints

`gradeTerrainAlongRoad` and `gradeTerrainUnderFootprint` edit `tile.heights` in place and return the count of modified vertices. Both functions pad their flat core by one grid-cell diagonal (`spacing * Math.SQRT2`) so straddling cell triangles never tilt up into the pavement or slab, and feather outer embankments with a C² quintic smoothstep (`6t^5 - 15t^4 + 10t^3`) whose run scales dynamically by angle of repose (`maxEmbankmentSlope`, default `0.5` rise/run ≈ 26.6°) so hillsides avoid sheer vertical cuts.

```ts
import {
  canPlaceOnTerrain, gradeTerrainAlongRoad, gradeTerrainUnderFootprint, makeTerrain
} from "@khr3/world";

const terrain = makeTerrain(7, {
  originX: -60, originZ: -60, columns: 61, rows: 61, spacing: 2, amplitude: 8
});

// 1. Seal terrain beneath any road exposing closestPoint(x, z) (such as @khr3/roads)
gradeTerrainAlongRoad(terrain, road, {
  shoulderWidth: 6,
  clearance: 0.05,
  maxEmbankmentSlope: 0.5,
});

// 2. Grade a level pad under an arbitrary simple XZ polygon (including rotated @khr3/c12 footprints)
const pad: [number, number][] = [[0, 0], [5.196, 3], [2.196, 8.196], [-3, 5.196]];
gradeTerrainUnderFootprint(terrain, pad, 4.0, {
  shoulderWidth: 6,
  maxEmbankmentSlope: 0.5,
});
console.log(canPlaceOnTerrain(terrain, pad, { maxSlope: 1e-6, maxElevationDifference: 1e-5 })); // true
```

## Hydrological rivers and channel carving

`traceRiver`, `riverFromPoints`, `carveRiverBed`, and `carveRiver` route downhill water ribbons and carve parabolic channel beds into `tile.heights` in place:

- **Monotonic downhill flow:** `waterY(s)` is recessed below natural bank terrain (`freeboard`, default `0.35 m`) and guaranteed non-increasing downstream (`d(waterY)/ds <= 0`).
- **No dry triangle poke-through:** `carveRiverBed` pads the submerged shoreline across one grid-cell diagonal (`spacing * Math.SQRT2`) and feathers dry riverbanks with C² quintic smoothstep + angle-of-repose run (`maxBankSlope`) without raising artificial floodplain levees.
- **Water mesh & queries:** Each `River` exposes `{ positions, indices, uvs, flow }` (`+Y` counter-clockwise water ribbon), `waterAt(x, z)` (`{ waterY, bedY, depth, flow, s, lateral }`), `submersionAt(x, y, z)`, and corridor methods (`at`, `closestPoint`, `contains`, `distanceToEdge`, `intersects`).
- **Road-over-river bridges & underpasses:** Pass `roadHeightOverWater(tile, [river], x, z, bridgeClearance)` as `sampleHeight` to `@khr3/roads` `connectRoad` so road splines arch over rivers, and pass `{ rivers: [river] }` to `gradeTerrainAlongRoad` so road embankment fill never dams the wet river channel. Conversely, if roads are routed first, pass `{ overpasses: [road], underpassClearance }` to `traceRiver` / `riverFromPoints` / `carveRiver` so `waterY` and the carved riverbed pass cleanly underneath the road deck.

```ts
import { carveRiver, makeTerrain } from "@khr3/world";

const valley = makeTerrain(12, { originX: -120, originZ: -120, columns: 121, rows: 121, spacing: 2, amplitude: 18, wavelength: 96 });
const river = carveRiver(valley, { seed: 12, initialHalfWidth: 2.5, wideningRate: 0.015, initialDepth: 1.4 });
console.log(river.waterAt(river.samples[5].pos[0], river.samples[5].pos[2])?.depth);
```

## Corridor zoning, grounded spawns, and respawn queries

`populateWorld(terrain, schema)` uses one ordered classifier for lots, anchors, reserve slots and satellites. This changes the 0.45 API. Replace `sampleBiome` with `channels` and `biomeRules`. A constant biome needs just `biomeRules: [{ id: "A" }]`. Existing zone weights and archetype densities still reference your IDs.

```js
const population = populateWorld(tile, {
  seed: 7,
  channels: { moisture: moistureSamples, grade: "slopeRad" },
  biomeRules: [
    { id: "A", when: { moisture: [0.6, null], grade: [0, 0.25] } },
    { id: "B" }
  ],
  archetypes
})
```

Channel names belong to the document. A source can be `"x"`, `"z"`, `"elevation"` (meters), `"slopeRad"`, or a finite scalar array aligned to the terrain vertices in row-major order. Use ordinary arrays for JSON and Float32Array for live grids. Values interpolate over the terrain triangles. For a procedural field, supply samples at each vertex. Interpolation can move discontinuous boundaries, so use coordinate ranges for exact axis-aligned divisions.

The first rule satisfying every inclusive range wins. Use null for an open-ended bound. End with exactly one unconditional rule. Reclassify after terrain edits by calling populateWorld again. Satellites outside their anchor biome are retried. Named corridors accept a road network, road, river or custom segments. `groundTerrainPose` only evaluates physical placement.

1. **Corridor parcel zoning (`zones` → `lots`):** Subdivides parcels along any named corridor (`"road"`, `"river"`, etc.), snaps `buildPad` dimensions to `moduleSnap` (e.g. `3` for `@khr3/c12`), solves `buildPad.origin = [x, deckY, z]` and road-facing `yawRad` ready for `C12Site.plantBuilding`, and blocks Stage 2 spawns inside `lotPolygon`.
2. **Grounded spawns (`archetypes` → `slots`):** Supports `mode: "wilderness"` (hectare density) and `mode: "corridor"` (`100 m` corridor density, including negative `edgeBand` offsets for shallow-water riverside spawns). `GroundingSpec` (`baseRadius`, `skirtDepth`, `alignToNormal`, scalar-uniform `scaleRange`) enforces `yPlace >= minY` and `yPlace - skirtDepth * scale <= minY` across perimeter and interior grid vertices so `KHR_physics_rigid_bodies` rocks, ore nodes, and trees sit flush on slopes.
3. **Pre-grounded reserve pool & dynamic respawn (`canRespawnSlot`, `selectRespawns`):** Pre-validates reserve slots (`reserveMultiplier`, default `2.5`) and checks live `activeSlotIds` plus `DynamicExclusions` (`polygons` from `C12Site` player bases and `circles` for build-privilege / player anti-pop-in radii) so mined nodes rotate cleanly to clear reserve slots when a base is built over an old node.

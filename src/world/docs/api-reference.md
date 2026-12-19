# @khr3/world terrain reference

Use `npm install @khr3/world` and import from `@khr3/world`. Coordinates are in metres, with Y up. The package returns arrays that work without a renderer or physics engine.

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

Each cell splits from its +X corner to its +Z corner. For local cell fractions u and v, the first triangle contains the origin corner and includes u + v = 1. The second contains the opposite corner. This matters on a ridge. If only the opposite corner is raised, the centre still lies on the flat diagonal. Normals can change abruptly across it.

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
- `maxElevationDifference` is the nonnegative difference allowed between the lowest and highest covered points, in metres.

A site outside the grid or above either limit returns `false`. Invalid limits, self-intersections and zero-area outlines can raise `RangeError`.

## Build matching Three.js and Rapier surfaces

Install `three` and `@dimforge/rapier3d-compat` for this integration. Call the function after initializing Rapier. It returns geometry and a descriptor for a stationary collider.

```ts
import { BufferAttribute, BufferGeometry } from "three";
import RAPIER from "@dimforge/rapier3d-compat";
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

Mesh vertices already use world coordinates. Keep the mesh at the origin. Rapier centres its grid, so the translation belongs on the collider. `sampleRapierHeightfield` copies elevations into column-major order at `column * rows + row`. Pass cell counts to Rapier, with rows first.

`terrainMesh` returns Float32 XYZ positions, Uint32 triangle indices and Float32 `faceNormals`. Triangle i uses three indices and one XYZ normal, both starting at offset 3i. Use the face normal for contact and the computed vertex normals above for smooth shading. If adjacent positions collapse at Float32 precision, move the grid closer to the origin or increase spacing.

## Keep edits across a seam

Place the east tile at `originX + (columns - 1) * spacing`, with the same seed, spacing and noise settings. The west tile’s final column coincides with the east tile’s first column. Write a changed height to both copies. At a shared corner update all tiles that own the vertex. Save edits separately if you regenerate tiles from a seed.

Point queries read the grid immediately. Mesh buffers and Rapier samples are snapshots. Rebuild affected surfaces after editing and release the old geometry and collider through the host application.

## World map geology

The map evaluators are pure functions over `(x, z)` in SI metres (`WATER_LEVEL = 0`).

- `getSeedBank(seedInt)` caches the child seeds and is passed to the fast evaluators.
- `evaluateIslandGeologyFast(bank, x, z, out)` fills `{ h, desert, oasis, lake, snow }`. The island is 4,500 m across (`ISLAND_DIAMETER`), coast radius ~2,235 m, with the tectonic massif, alpine river, desert erg, oasis, glacial lake and snow line.
- `evaluateHighwayWildLandFast(bank, x, z)` / `evaluateForeverMacroHorizonFast` evaluate the endless Forever Road basin and cordillera; `evaluateForeverSectorGate` and `evaluateForeverCorridor` expose the deterministic sector graph (`FOREVER_SECTOR_LEN = 960`).
- `evaluateRacetrackWildLandFast` and `evaluateC12WildLandFast` cover the small circuit and C12 island.
- `evaluateWildLand(seedInt, mode, x, z)` dispatches by mode: `"island" | "highway" | "racetrack" | "c12"`.

Chunk constants: `ISLAND_CHUNK_SIZE = 1400`, `ISLAND_CHUNK_SEGMENTS = 96`, `CHUNK_SIZE = 320`, `CHUNK_SEGMENTS = 64` (5 m grid). `TerrainChunkBuilt` describes a built chunk.

Roads: `createPeriodicSplineRoad` builds a closed C2 centripetal Catmull-Rom road (bit-identical to Three's closed loop), `createHermiteChainRoad` builds tangent-matched open branches, `generateIslandRingNodes2D` / `buildIslandRingNetwork` build the island ring with its splits, and `buildForeverRoadNetwork` builds the sector highway network. Ribbon geometry stays in the app or a later `@khr3/roads/three` subpath.

Map tests in `test/map.test.mjs` cover a three-seed slope acceptance table (land ~15.4 km², ~26% desert, slope medians, 5 m vs 14.58 m grid independence), determinism, the ring road staying on the ring, and Forever network construction.

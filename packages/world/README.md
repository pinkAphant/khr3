# @khr3/world

Generate a terrain tile from a seed, carve downhill rivers and roadbeds, subdivide corridor lots, and populate zero-floating wilderness or corridor spawn slots with runtime respawn queries. The same grid supplies render geometry and Rapier collision data with zero runtime dependencies.

```sh
npm install @khr3/world
```

## Lower one vertex and check a building site

This 65 × 65 grid covers 64 × 64 meters. Lower the vertex at (8, 12) by 2 m and test a 3 m square around it. The footprint check sees the depression even when all four corners are level.

```ts
import { makeTerrain, height, terrainMesh, terrainSurface, canPlaceOnTerrain, sampleRapierHeightfield } from "@khr3/world";

const tile = makeTerrain(42, {
    originX: 0, originZ: 0, columns: 65, rows: 65, spacing: 1,
    amplitude: 10, wavelength: 64
});
tile.heights[12 * tile.columns + 8] -= 2;
const elevation = height(tile, 8, 12);
const { normal } = terrainSurface(tile, 8.5, 12.25);
const { positions, indices, faceNormals } = terrainMesh(tile);
const columnMajor = sampleRapierHeightfield(tile);
const buildable = canPlaceOnTerrain(tile, [[6, 10], [9, 10], [9, 13], [6, 13]], {
    maxSlope: Math.PI / 12, maxElevationDifference: 0.25
});
```

## Sampling and editing

`tile.heights[row * columns + column]` is the vertex elevation in meters. Columns advance along X and rows along Z. Each cell splits along the diagonal from (column + 1, row) to (column, row + 1). `height` and `terrainSurface` intersect that triangle at the supplied world XZ. `terrainNormal` returns its upward unit normal. Queries outside the tile throw a RangeError.

`canPlaceOnTerrain` clips a simple XZ polygon against every covered triangle, including those entirely inside the footprint. It accepts concave polygons. Omit the repeated closing vertex. Slope is measured in radians from horizontal and elevation difference in meters across the whole footprint. A footprint extending outside the tile returns false.

## Rendering and collision

`terrainMesh` returns world-space XYZ positions and triangle indices. Each consecutive index triple has one XYZ normal in `faceNormals`. For Rapier, use `ColliderDesc.heightfield(rows - 1, columns - 1, columnMajor, { x: width, y: 1, z: depth })`. Width is (columns − 1) × spacing and depth is (rows − 1) × spacing. Place its center at (originX + width / 2, 0, originZ + depth / 2).

Rapier heightfields require uniform spacing. At large world origins, Float32 rounding can make adjacent cells different widths. Use `ColliderDesc.trimesh(positions, indices)` for an exact match to that mesh.

Queries read edits immediately. Regenerate the mesh and column-major samples and update the renderer and collider after editing. Neighboring tiles share an edge when their seeds and settings match and their origins differ by one width or depth. Copy edits on shared edges to both tiles.

## Package imports

Replace imports from `@khr3/world/terrain` with `@khr3/world`. The function names stay the same.

[API reference · triangle sampling, tile seams and collider placement](https://github.com/pinkAphant/khr3/blob/main/packages/world/docs/api-reference.md)

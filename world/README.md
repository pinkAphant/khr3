# @khr3/world

Editable terrain in metres with +Y up. Import terrain functions from `@khr3/world`.

```ts
import { makeTerrain, height, sampleRapierHeightfield } from "@khr3/world";

const tile = makeTerrain(42, {
    originX: 0, originZ: 0, columns: 65, rows: 65, spacing: 1,
    amplitude: 10, wavelength: 64
});
tile.heights[12 * tile.columns + 8] -= 2;
const elevation = height(tile, 8, 12);
const columnMajor = sampleRapierHeightfield(tile);
```

The mutable row-major Float32Array stores vertices with X increasing fastest. Bilinear queries read current values. Regenerate the column-major copy after edits. For matching seams, use the same seed and settings and offset the next tile by (columns − 1) × spacing along X or (rows − 1) × spacing along Z.

## Upgrading to 0.7.0

Replace imports from `@khr3/world/terrain` with `@khr3/world`. The function names stay the same.

# @khr3/core/c12

Snap pieces to a 3 m building grid, check structural support, and turn the result into instance matrices. C12 keeps placement exact through twelve 30° rotations. Convert to floating point when you send a pose to the renderer or physics engine.

```sh
npm install @khr3/core
```

## Place a two-storey hall

The hall is two modules wide and three deep, so its footprint measures 6 × 9 m. The index records accepted pieces. If any placement fails, the whole proposal stays out of the index.

```ts
import {
  applyBlueprint, buildFootprint, createPlacementIndex,
  instanceBatches, latticePose
} from "@khr3/core/c12";

const index = createPlacementIndex();
const hall = buildFootprint("hall", latticePose(0, 0), 2, 3, 2);
const result = applyBlueprint(index, hall.pieces);
if (!result.ok) throw new Error(result.id + " failed: " + result.reason);

const batches = instanceBatches(index.pieces);
console.table(batches.map(({ kind, count }) => ({ kind, count })));
```

Every batch contains `count` column-major 4 × 4 transforms for one kind of piece. Use the kind to pick your geometry and material.

## Read a pose

`latticePose(xSteps, zSteps, yaw, ySteps)` takes integer steps of 0.25 m. The third argument counts turns of 30°. For example, `latticePose(12, 0, 3, 4)` puts a piece at (3, 1, 0) metres facing +X.

## Join two street pads

Use the roads entry from the same package. The pad centres are 33 m apart. Each pad occupies 1.5 m of the gap, leaving 30 m between their facing edges.

```ts
import { edgeSpan, latticePose, worldSockets } from "@khr3/core/c12";
import { connectRoad } from "@khr3/core/roads";

const start = worldSockets("Street", latticePose(0, 0))[0];
const end = worldSockets("Street", latticePose(0, 132))[2];
const road = connectRoad(edgeSpan(start), edgeSpan(end, true));
console.log(road.length);
```

The second span is reversed so the road heads into the receiving pad. Keep the exact poses for later edits.

[API reference · sockets, support, persistence and instancing](https://github.com/pinkAphant/khr3/blob/main/c12/docs/api-reference.md)

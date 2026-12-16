# @khr3/c12

Exact cyclotomic transforms, twelve-way rotation, sockets, occupancy, structural support and modular assembly. Install with `npm install @khr3/c12`. The package has no runtime dependencies.

## Place a building

```ts
import { applyBlueprint, buildFootprint, createPlacementIndex, instanceBatches, latticePose } from "@khr3/c12";

const index = createPlacementIndex();
const hall = buildFootprint("hall", latticePose(0, 0), 2, 3, 2);
const result = applyBlueprint(index, hall.pieces);
if (!result.ok) throw new Error(result.reason);
const batches = instanceBatches(hall.pieces);
```

The width and depth count 3 m modules. The last argument counts storeys. A failed blueprint leaves the index unchanged.

## Connect a street edge to a spline

The application can pass the endpoints of a snapped 3 m edge directly to `@khr3/roads`. Install that package separately for this example. The starting span faces out of the first tile. Reverse the receiving span to face into the second tile.

```ts
import { edgeSpan, latticePose, worldSockets } from "@khr3/c12";
import { connectRoad } from "@khr3/roads";

const start = worldSockets("Street", latticePose(0, 0))[0];
const end = worldSockets("Street", latticePose(0, 132))[2];
const road = connectRoad(edgeSpan(start), edgeSpan(end, true));
console.log(road.length); // 30 metres between the edges
```

Coordinates use quarter-metre steps. Keep poses exact while snapping and editing. See the [API reference](docs/api-reference.md) for placement, blueprints, removal and instance batches.

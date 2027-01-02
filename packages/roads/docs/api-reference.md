# @khr3/roads API reference

Install with `npm install @khr3/roads`. Use `connectRoad` for fixed entrances, branches and junctions. Use `roadFromPoints` or `growRoad` for a centerline you want to sample along a path.

## Route between two spans

A `Point` is an XYZ tuple in meters with Y up. A `Span` is a pair of points ordered from right to left in the direction of travel. Facing +Z, left is +X. Both spans follow the same direction. The midpoint sets the center, the horizontal separation sets the width and the height difference sets the bank.

```ts
import { connectRoad } from "@khr3/roads";

const road = connectRoad(
  [[-3, 0, 0], [3, 0, 0]],
  [[-3, 2, 100], [3, 2, 100]],
  { maxGrade: 0.08, step: 0.5 }
);
const section = road.at(25);
console.log(section.edges[1]);             // left edge at station 25
console.log(road.closestPoint(9, 50).s);   // 50
console.log(road.distanceToEdge(9, 50));   // 6 meters outside
```

`connectRoad(start, end, options?)` returns a `RoutedRoad`. Station `s` measures horizontal centerline distance from the start. `at(s)` clamps to the road ends. `closestPoint(x, z)` finds a centerline section. Each `Section` includes `s`, center `pos`, horizontal unit vectors `tangent` and `left`, signed `grade`, `bank`, `halfWidth` and both `edges`. The `samples` array includes both terminals.

### RouteOptions

| Option | Meaning |
| --- | --- |
| `seed`, `wander` | Seed and lateral displacement budget in meters. Both default to zero. |
| `controlSpacing` | Positive horizontal spacing of route controls, default 40 m. |
| `step` | Positive maximum sample spacing, default 1 m. The router caps it at 1 m. |
| `minRadius` | Additional lower bound on the horizontal turn radius in meters. |
| `maxGrade` | Absolute rise divided by horizontal run. The default 0.08 means 8%. Allow room for level joins at the ends. |
| `sampleHeight(x, z)` | Preferred terrain elevation between the fixed ends. Supply a finite height wherever the route can travel. |
| `width(t)` | Full horizontal width in meters. It must be positive and match each terminal. |
| `bank(t)` | Extra roll in radians added to the interpolated bank. Return zero at both ends. |

For width and bank, t runs from 0 to 1 along the route. A positive bank raises the left edge. If routing throws `RangeError` with “No viable route”, check span order, rise, run and the space available to turn. A wide road on a tight bend can fold across its inside edge.

## Cut a side road

`branchSpan(host, side, fromS, toS)` returns the outward-facing span on the chosen edge. Use increasing stations within the host. `connectBranch` builds that span and routes to the supplied end. Its `RoadLink` stores both roads and their connecting stations.

```ts
import { connectRoad, connectBranch, buildRoadNetwork } from "@khr3/roads";

const host = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
const link = connectBranch(host, "left", 47, 53, [[80, 0, 53], [80, 0, 47]]);
const network = buildRoadNetwork([host, link.branch], [link]);
console.log(network.reachable(host).has(link.branch)); // true
console.log(network.junctions[0].center);
```

Pass the same road objects to the network that you used to create the link. Include the branch in the roads array and the link in the connections array. The builder trims the approaches and fills the junction. Use the resulting mesh to avoid drawing the uncut roads on top of it.

## Cross at grade or pass overhead

```ts
import { buildRoadNetwork, connectCrossing, connectRoad } from "@khr3/roads";

const north = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
const east = (y: number) =>
  connectRoad([[-50, y, 53], [-50, y, 47]], [[50, y, 53], [50, y, 47]]);
const street = east(0);
const crossing = connectCrossing(north, street);
const streets = buildRoadNetwork([north, street], [crossing]);
console.log(streets.heightsAt(0, 50)); // [0]

const bridge = east(6);
const layers = buildRoadNetwork([north, bridge]);
console.log(layers.heightsAt(0, 50));             // [0, 6]
console.log(layers.reachable(north).has(bridge)); // false
```

`connectCrossing(host, branch, { nearS, cornerRadius })` finds an interior crossing. Omit the options for a single unambiguous crossing. Set `nearS` to the desired station on the host when paths cross more than once. A per-link `cornerRadius` overrides the network option. Declared crossings need matching elevations and space on every approach. Catch `ConstraintError` for geometry that cannot form a junction.

## Use the finished network

`buildRoadNetwork(roads, connections?, options?)` returns Float32 XYZ `positions` and Uint32 triangle `indices`. Use the same arrays for indexed render geometry and static triangle collision. Each entry in `junctions` records its center, link and trimmed sections in `seams`.

| Query | Result |
| --- | --- |
| `neighbors.get(road)` | Directly connected roads. |
| `reachable(road)` | Set of reachable road objects, including the start. |
| `heightsAt(x, z)` | Distinct pavement heights in ascending order, or an empty array off the surface. |
| `contains(x, z)` | Whether pavement covers this XZ point at any height. |
| `distanceToEdge(x, z)` | Signed distance to the edge. Negative inside, zero on the boundary, positive outside. |
| `clearance(polygon)` | Horizontal gap to pavement in meters, zero on contact or overlap. |
| `intersects(polygon, setback?)` | Whether pavement is within the nonnegative setback, which defaults to zero. |

A lot polygon needs at least three finite `[x, z]` pairs. Clearance is horizontal, so a bridge can block a lot even if its deck is high above it. Use `heightsAt` to inspect the levels at a point.

## Sample a spline

`roadFromPoints` and `growRoad` use the centripetal Catmull–Rom spans from `@khr3/spline`. Road stations retain horizontal XZ distance and horizontal tangents for grading, walls and barriers. For a spatial track, pass the same controls to `splineFromPoints` and measure distance in XYZ. A 3 m rise over 4 m of ground spans 4 road meters and 5 track meters.

```ts
import { roadFromPoints, maxGrade } from "@khr3/roads";

const path = roadFromPoints([[0, 0, 0], [0, 1, 30], [10, 1, 60]], 3, 0.5);
console.log(path.at(path.length / 2).tangent, maxGrade(path));
```

The spline `Road` takes a half-width in meters. Repeat the first point at the end for a closed path. Stations wrap on closed paths and clamp on open ones. `growRoad(seed, options)` generates a path from length, halfWidth, controlSpacing, maxTurn, maxGrade and hilliness. Use `seedFrom` to convert a name to a seed and `childSeed` for independent random streams.

## Extrude walls and place modular barriers

```ts
import { extrudeRoadWall, placeRoadBarriers, roadJunctionGaps } from "@khr3/roads";

const gaps = roadJunctionGaps(host, network.junctions);
const wall = extrudeRoadWall(host, {
  profile: [[0, 0], [0.4, 0], [0.4, 0.85], [0, 0.85]],
  profileClosed: true,
  side: "both",
  gaps,
});
const barriers = placeRoadBarriers(host, {
  side: "both",
  length: 3.0,
  boxHalfExtents: [0.25, 0.45, 1.45],
  gaps,
});
```

- `roadJunctionGaps(road, junctions)` — computes open `[from, to]` station intervals trimmed by network junctions along `road`.
- `extrudeRoadWall(road, options)` — sweeps a 2D `[outward, up]` profile along `"left"`, `"right"`, or `"both"` pavement edges, skipping `gaps` / `junctions`, sealing open span caps when `caps !== false`, and emitting indexed `{ positions, normals, uvs, indices, hulls }` ready for rendering and Rapier `ConvexHullCollider` spans.
- `placeRoadBarriers(road, options)` — places non-overlapping modular barrier OBBs (`{ position, quaternion, length, boxHalfExtents, side, s }`) along banked or curved roads (including closed loops), automatically widening inner-curve pitch and pruning overlaps.

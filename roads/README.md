# @khr3/roads

A deterministic TypeScript road solver in metres, with +Y up and +Z forward. Uses PMNDRS math.

```ts
import { connectRoad, connectBranch, buildRoadNetwork } from "@khr3/roads";

const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 100], [3, 2, 100]]);
const clearance = road.distanceToEdge(9, 50); // 6 metres
const link = connectBranch(road, "left", 47, 53, [[80, 2, 53], [80, 2, 47]]);
const pavement = buildRoadNetwork([road, link.branch], [link]);
const elevations = pavement.heightsAt(0, 50);
```

Order each span consistently. A span from −X to +X faces +Z. For that heading, the side called `left` is +X. Width is horizontal. The supplied endpoints determine the terminal bank. Optional width and extra bank callbacks receive normalized arc length and must be finite, smooth, deterministic and match both seams.

`connectRoad` fits a cubic baseline and tries a bounded set of seeded deviations within `wander`. It takes the first feasible route. A failed search reports the constraints it encountered. It cannot prove that no other path exists.

`at(s)` and `closestPoint(x,z)` evaluate the spline. Clearance, containment, and polygon intersection share one triangulated strip. The diagonal connects the first edge point of each section to the second edge point of the next. Decrease `step` for tight curves or rapidly changing profiles. Curvature is bounded by adaptive subdivision. Width and bank callbacks are checked at sampled stations and regular fractions of the length. An arbitrary callback cannot be certified between evaluations.


Pass the final section’s `edges` to the next road for an exact seam. `branchSpan` gives a chord for a side opening. `connectBranch` builds the branch and returns an explicit `RoadLink` at the opening midpoint. For a four-way junction use `connectCrossing(host, other)`. Pass `nearS` in the options to choose among multiple centerline intersections.

## Shared pavement

`buildRoadNetwork([road, link.branch], [link], { cornerRadius: 2 })` trims the approaches to a T and joins the sections with rounded corners. Supply both roads and the result of `connectCrossing` for a four-way intersection. The default corner radius is 2 metres. Crossings require centerline elevations within 5 cm. Leave bridges disconnected and declare every intended at-grade junction. Rebuild from the current roads and links after edits.

Use `positions` (XYZ Float32Array) and `indices` (Uint32Array, +Y winding) for both rendering and triangle collision. `neighbors` and `reachable(road)` expose the graph. `heightsAt(x,z)` reports distinct pavement levels. `contains`, `distanceToEdge`, `clearance(polygon)` and `intersects(polygon, setback)` project onto XZ across all layers. Point distance is negative inside. Footprint clearance is zero on overlap. Queries scan the compiled mesh. Sharp turns, short approaches, incompatible radii and closely spaced junctions can fail compilation. The compiler does not resolve undeclared overlaps.

`connectRoad` accepts `sampleHeight(x,z)` for preferred elevations between fixed endpoints. For modular terminals, pass the two XYZ endpoints of the starting edge in outward order and the receiving edge in inward order. The application can use `edgeSpan` from `@khr3/c12` to obtain those tuples without either package depending on the other.

# @khr3/roads

A deterministic TypeScript road solver in metres, with +Y up and +Z forward. Uses PMNDRS math.

```ts
import { connectRoad, connectBranch } from "@khr3/roads";

const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 100], [3, 2, 100]]);
const clearance = road.distanceToEdge(9, 50); // 6 metres
const link = connectBranch(road, "left", 47, 53, [[80, 2, 53], [80, 2, 47]]);
```

Order each span consistently. A span from −X to +X faces +Z. For that heading, the side called `left` is +X. Width is horizontal. The supplied endpoints determine the terminal bank. Optional width and extra bank callbacks receive normalized arc length and must be finite, smooth, deterministic and match both seams.

`connectRoad` fits a cubic baseline and tries a bounded set of seeded deviations within `wander`. It takes the first feasible route. A failed search reports the constraints it encountered. It cannot prove that no other path exists.

`at(s)` and `closestPoint(x,z)` evaluate the spline. Clearance, containment, and polygon intersection share one triangulated strip. The diagonal connects the first edge point of each section to the second edge point of the next. Decrease `step` for tight curves or rapidly changing profiles. Curvature is bounded by adaptive subdivision. Width and bank callbacks are checked at sampled stations and regular fractions of the length. An arbitrary callback cannot be certified between evaluations.


Pass the final section’s `edges` to the next road for an exact seam. `branchSpan` gives a chord for a side opening. `connectBranch` builds the branch and returns an explicit `RoadLink` at the opening midpoint. Crossings create no links. Junction tessellation belongs to the caller.

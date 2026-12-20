# @khr3/roads

Connect a pair of road edges, cut a junction and query the resulting pavement. The output is indexed triangle geometry in metres. You can use the same positions and indices for a visible surface and a static collision mesh.

```sh
npm install @khr3/roads
```

## Build a T-junction

Start with a 6 m wide road running along +Z. Open its left edge from metre 47 to 53 and run a side road towards +X. The two roads share a surface where they meet.

```ts
import { buildRoadNetwork, connectBranch, connectRoad } from "@khr3/roads";

const main = connectRoad(
  [[-3, 2, 0], [3, 2, 0]],
  [[-3, 2, 100], [3, 2, 100]]
);
const turn = connectBranch(main, "left", 47, 53, [[80, 2, 53], [80, 2, 47]]);
const network = buildRoadNetwork([main, turn.branch], [turn]);

console.log(network.heightsAt(0, 50));             // [2]
console.log(network.reachable(main).has(turn.branch)); // true
```

## Pick the right query

| Question | Call |
| --- | --- |
| Where should I put a sign 20 m from the start? | `main.at(20).edges` gives both shoulders. |
| Which way is traffic heading near a point? | `main.closestPoint(x, z).tangent` gives the forward direction. |
| Is the lot clear of the pavement? | `network.intersects(lot, setback)` tests the lot and margin in XZ. |
| Is there a bridge above the ground road? | `network.heightsAt(x, z)` returns the pavement levels at the point. |

A road crossing another in plan view only becomes a junction when you supply a link. Omit the link for an overpass.

[API reference · spans, grade, banking, junctions and mesh queries](https://github.com/pinkAphant/khr3/blob/main/packages/roads/docs/api-reference.md)

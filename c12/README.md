# @khr3/c12

Exact lattice transforms, modular piece placement and settlement planning.

```sh
npm install @khr3/c12
```

```ts
import { latticePose, poseToJSON, poseFromJSON, poseEq } from "@khr3/c12";

const pose = latticePose(2, -3, 1);
const restored = poseFromJSON(JSON.parse(JSON.stringify(poseToJSON(pose))));
console.log(poseEq(pose, restored));
```

The package exports its API from `@khr3/c12`. The API guide in
`docs/api-reference.md` covers scalar arithmetic, sockets, placement,
blueprints, settlement planning and instancing.

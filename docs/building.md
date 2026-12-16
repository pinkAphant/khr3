# Check a build before placing it

The workspace contains `@khr3/core`, `@khr3/c12`, `@khr3/roads` and `@khr3/world`. Run `npm ci` and `npm run build` at the root. The building entry ships C12 code inside `@khr3/core`. The root GLB entry stays independent of the building modules.

## Preview, validate and commit

```ts
import {
    applyBlueprint, createPlacementIndex, latticePose, previewPlacement,
    removePiece, validateBlueprint, worldSockets, type PlacedPiece,
} from "@khr3/core/building";

const world = createPlacementIndex();
const base: PlacedPiece = {
    id: "base", kind: "FoundationSquare", pose: latticePose(0, 0),
};
const edge = worldSockets(base.kind, base.pose)[0];
const preview = previewPlacement(createPlacementIndex([base]), "Doorway", edge);

if (preview.ok) {
    const proposal: PlacedPiece[] = [
        base,
        { id: "frame", kind: "Doorway", pose: preview.pose },
        { id: "door", kind: "DoorLeaf", pose: preview.pose },
    ];
    const check = validateBlueprint(world, proposal);
    if (check.ok) {
        const result = applyBlueprint(world, proposal);
        if (result.ok) {
            const removal = removePiece(world, "frame");
            if (removal.ok) console.log(removal.unsupported.map(p => p.id)); // ["door"]
        }
    } else {
        console.log(check.step, check.id, check.reason);
    }
}
```

Use a server-owned index for commits. A preview reserves nothing. Each commit checks the current index and the ordered proposal again before publishing any changes. Keep game permissions, inventory, terrain suitability and interactions with external physics objects in the host. C12 treats foundations and street pads as roots. Support is reachability through legal placements. It does not measure material strength or simulate structural stress.

## Check a proposal over MCP

The host owns the transport and the world. This example uses an MCP TypeScript SDK v1 server with the tools capability enabled. If the server already has a tool dispatcher, add the definition and route the tool name there.

```ts
import { Server } from "@modelcontextprotocol/sdk/server/index.js";
import { CallToolRequestSchema, ListToolsRequestSchema } from "@modelcontextprotocol/sdk/types.js";
import { createBuildingTool, createPlacementIndex } from "@khr3/core/building";

const world = createPlacementIndex();
const check = createBuildingTool(() => world);
const server = new Server({ name: "construction", version: "1.0.0" }, { capabilities: { tools: {} } });
server.setRequestHandler(ListToolsRequestSchema, async () => ({ tools: [check.definition] }));
server.setRequestHandler(CallToolRequestSchema, async ({ params }) => {
    if (params.name !== check.definition.name) throw new Error("Unknown tool");
    return check.call(params.arguments);
});
```

Supply these arguments to `check_build` for a square foundation at the origin.

```json
{
  "pieces": [{
    "id": "base",
    "kind": "FoundationSquare",
    "pose": [[["0","0",0], ["0","0",0], ["0","0",0]], 0]
  }]
}
```

Encode existing poses with `poseToJSON`. Each scalar represents (a + b√3) / 2ᵏ metres. The tool accepts up to 4,096 pieces, IDs up to 128 characters, decimal coefficients up to 64 digits, exponents from 0 to 64 and yaw indices from 0 to 11. Malformed input returns a tool error. A valid request returns the blueprint verdict as structured content and JSON text. The tool never commits.

## Generate a town

```ts
import { connectRoad } from "@khr3/roads";
import { planSettlement, instanceBatches } from "@khr3/core/building";

const road = connectRoad([[-4, 0, 0], [4, 0, 0]], [[-4, 0, 600], [4, 0, 600]]);
const town = planSettlement(road, "town", 7);
const batches = instanceBatches(town.pieces);
```

Keep exact poses for subsequent edits. For a KHR asset inside a React Three Fiber physics provider, pass `position` and `quaternion` from `poseToFloat(piece.pose)` to `KhrAssembly`. Give each mounted piece its own bundle instance and key it by ID. After removal, render the remaining pieces so dependent bodies unmount too.

## Source and verification

The C12 workspace started from [khr3-c12 at b68d9ba](https://github.com/pinkAphant/khr3-c12/tree/b68d9ba14fa0f1c2deb46fad146f294de756b0e6). Its MIT license, examples and API guide are under `c12/`. After a build, run `npm run bench -w @khr3/c12` for the 2,941-piece placement budget and `npm run example -w @khr3/c12` for the triangle and town examples.

# `@khr3/c12` API and Configuration Guide

Import the public functions and types from `@khr3/c12`. The exact arithmetic, placement and batching functions have no runtime dependencies.

## Place a wall and save its pose

```ts
import {
  createPlacementIndex, latticePose, placePiece, poseEq, poseFromJSON,
  poseToJSON, previewPlacement, removePiece, worldSockets
} from "@khr3/c12";

const index = createPlacementIndex();
const base = latticePose(0, 0);
const pad = placePiece(index, { id: "base", kind: "FoundationSquare", pose: base });
if (!pad.ok) throw new Error(pad.reason);

const edge = worldSockets("FoundationSquare", base)[0];
const preview = previewPlacement(index, "Wall", edge);
if (!preview.ok) throw new Error(preview.reason);
const wall = placePiece(index, { id: "wall", kind: "Wall", pose: preview.pose });
if (!wall.ok) throw new Error(wall.reason);

const saved = JSON.stringify(poseToJSON(preview.pose));
const restored = poseFromJSON(JSON.parse(saved));
console.log(poseEq(restored, preview.pose)); // true

const removal = removePiece(index, "base");
if (removal.ok) console.log(removal.unsupported.map(p => p.id)); // ["wall"]
```

Use `poseToJSON` before stringifying a pose. It converts the bigint coefficients to decimal strings and keeps the yaw index. Save the ID and piece kind alongside it. To restore a build, reconstruct the poses and apply the pieces in support order with `applyBlueprint`.

## Coordinate Conventions

- Right-handed SI meters (`+Y` up).
- `yaw` is an integer in `0..11` representing `30°` (`Math.PI / 6`) steps about `+Y`.
- `yaw = 0` faces `+Z` with left toward `+X` and right toward `-X`.
- Positive yaw rotates `+Z` toward `+X` (counter-clockwise seen from above).
- Building grid step: `STEP = 0.25 m` (`exact(1, 0, 2)`).
- Module size: `MODULE_STEPS = 12` (`MODULE = 3 m`, `SIDE = STORY = MODULE`, `SIDE_METERS = STORY_METERS = 3`).

## Exact Cyclotomic Scalars (`Ex` / `scalar`)

An `Exact` represents $(a + b\sqrt{3}) / 2^k$ in canonical reduced form (`k >= 0`).

```ts
export interface Exact {
  readonly a: bigint;
  readonly b: bigint;
  readonly k: number;
}

export type ExactJSON = readonly [string, string, number];
```

### Constants & Constructors

| Export | Value / Signature | Description |
| --- | --- | --- |
| `ZERO` | `0` | Canonical `0/2^0` |
| `ONE` | `1` | Canonical `1/2^0` |
| `NEG_ONE` | `-1` (via `Ex.NEG_ONE`) | Canonical `-1/2^0` |
| `HALF` | `1/2` | Canonical `1/2^1` |
| `ROOT3` | `√3` | Canonical `(0 + 1√3)/2^0` |
| `HALF_ROOT3` | `√3/2` | Canonical `(0 + 1√3)/2^1` |
| `exact` | `(a: bigint \| number, b?: bigint \| number, k?: number) => Exact` | Construct canonical scalar (`b = 0`, `k = 0`) |
| `fromInt` | `(n: number \| bigint) => Exact` | Integer as exact scalar |
| `toFloat` | `(x: Exact) => number` | 53-bit precision float conversion |

Additional helpers exported on `Ex`: `add`, `neg`, `sub`, `mul`, `scale`, `half` (`n = 1`), `isZero`, `eq`, `sign`, `cmp`, `abs`, `min`, `max`, `sum`, `toJSON`, `fromJSON`, `format`.

## Vectors, Yaws, and Rotations (`rotation`)

```ts
import type { Exact, ExactJSON } from "@khr3/c12";

export interface ExactVec3 {
  readonly x: Exact;
  readonly y: Exact;
  readonly z: Exact;
}

export type ExactVec3JSON = readonly [ExactJSON, ExactJSON, ExactJSON];
export type Yaw = number; // integer 0..11, 30° steps about +Y

export interface ExactMat3 {
  readonly m: readonly [Exact, Exact, Exact, Exact, Exact, Exact, Exact, Exact, Exact];
}

export type ExactMat3JSON = readonly ExactJSON[]; // length 9, row-major
```

| Export | Signature / Value | Description |
| --- | --- | --- |
| `YAW_STEPS` | `12` | Steps per full turn |
| `YAW_STEP_RADIANS` | `Math.PI / 6` | `30°` in radians |
| `COS12`, `SIN12` | `readonly Exact[]` | Exact cosines/sines for `0..11` |
| `wrapYaw` | `(i: number) => Yaw` | Normalize integer yaw to `0..11` |
| `yawCos`, `yawSin` | `(i: number) => Exact` | Exact cosine/sine |
| `yawRadians` | `(i: number) => number` | Float radians |
| `yawForward`, `yawLeft`, `yawRight` | `(i: number) => ExactVec3` | Unit basis vectors |
| `M_IDENTITY` | `ExactMat3` | 3×3 exact identity matrix |
| `rotY`, `rotX`, `rotZ` | `(i: number) => ExactMat3` | Exact `30°`-step `SO(3)` rotation matrices |
| `mMul`, `mTranspose`, `mApply`, `mEq`, `mDet`, `isProperRotation` | matrix ops | Exact matrix algebra |
| `mToFloat`, `mToQuaternion` | conversion | Row-major float matrix & unit `[x, y, z, w]` quaternion |
| `mToJSON`, `mFromJSON` | `(p: ExactMat3) => ExactMat3JSON` / `(j: ExactMat3JSON) => ExactMat3` | Exact matrix JSON serialization |

Vector helpers: `V_ZERO`, `vec`, `vAdd`, `vSub`, `vNeg`, `vScale`, `vDot`, `vCross`, `vEq`, `vIsZero`, `vLengthSq`, `vToFloat`, `vToJSON`, `vFromJSON`.

## Rigid Transforms & Lattice (`transform`)

```ts
import type { ExactMat3, ExactMat3JSON, ExactVec3, ExactVec3JSON } from "@khr3/c12";

export interface ExactTransform {
  readonly rot: ExactMat3;
  readonly pos: ExactVec3;
}

export interface ExactTransformJSON {
  readonly r: ExactMat3JSON;
  readonly p: ExactVec3JSON;
}
```

| Export | Signature / Value | Description |
| --- | --- | --- |
| `STEP`, `STEP_METERS` | `exact(1, 0, 2)` / `0.25` | Building grid increment (`0.25 m`) |
| `MODULE_STEPS`, `MODULE`, `MODULE_METERS` | `12` / `scale(STEP, 12)` / `3` | One foundation edge / story height (`3 m`) |
| `steps`, `meters` | `(n: number) => Exact` | Exact length constructors |
| `T_IDENTITY` | `ExactTransform` | Identity transform |
| `transform`, `translation`, `yawTransform`, `placement` | constructors | Build `ExactTransform` |
| `compose`, `invert`, `applyPoint`, `applyDirection`, `tEq`, `relative` | ops | Exact rigid transform algebra |
| `tToFloat` | `(t: ExactTransform) => { position, quaternion }` | Final float pose for Three.js / Rapier |
| `tToJSON`, `tFromJSON` | `(t: ExactTransform) => ExactTransformJSON` / `(j: ExactTransformJSON) => ExactTransform` | Exact transform JSON serialization |
| `latticePoint`, `alongYaw`, `acrossYaw`, `turtleMove` | lattice builders | Exact step movement |
| `stepsToFloat`, `latticeToFloat`, `floatToSteps`, `floatToExact` | conversions | Step/meter conversions (`floatToExact` quantizes to `2^-20 m`) |
| `nearestYaw`, `yawToFloat`, `yawToQuaternion`, `yawStepToQuaternion`, `slopeToFloat`, `tiltToFloat` | helpers | Angle, `0..11` yaw-step quaternion, and slope helpers |

## Pieces & Socket Snapping (`pieces` & `piecePlacement`)

```ts
import type { ExactVec3, ExactVec3JSON, Yaw } from "@khr3/c12";

export const PIECE_KINDS = [
  "FoundationSquare", "FoundationTriangle", "Street",
  "Wall", "HalfWall", "LowWall",
  "Doorway", "DoorLeaf",
  "WindowWall", "WindowLeaf",
  "WallFrame", "DoubleDoor", "GarageDoor",
  "Floor", "FloorTriangle", "FloorFrame", "FloorTriangleFrame",
  "LadderHatch", "LadderHatchTriangle",
  "Roof", "RoofTriangle", "RoofSlope", "RoofGable",
  "Stairs",
] as const;

export type PieceKind = (typeof PIECE_KINDS)[number];
export type SocketKind = "edge" | "top" | "cell";

export interface PiecePose {
  pos: ExactVec3;
  yaw: Yaw;
}

export type PiecePoseJSON = readonly [ExactVec3JSON, number];

export interface Socket {
  kind: SocketKind;
  mid: ExactVec3;
  yaw: Yaw;
}

export interface PlacedPiece {
  id: string;
  kind: PieceKind;
  pose: PiecePose;
}
```

### Piece Constants

| Export | Value | Description |
| --- | --- | --- |
| `SIDE`, `SIDE_METERS` | `MODULE` / `3` | Foundation side length (`3 m`) |
| `STORY`, `STORY_METERS` | `MODULE` / `3` | Full story height (`3 m`) |
| `HALF_STORY`, `HALF_STORY_METERS` | `steps(6)` / `1.5` | Half-story height (`1.5 m`) for `HalfWall`, `RoofSlope`, and `RoofGable` |
| `QUARTER_STORY`, `QUARTER_STORY_METERS` | `steps(3)` / `0.75` | Quarter-story height (`0.75 m`) for `LowWall` |
| `TRI_EDGE_YAWS` | `[6, 2, 10]` | Equilateral triangle edge socket yaws |
| `TRI_CORNER_YAWS` | `[0, 4, 8]` | Equilateral triangle corner yaws |

### Piece Functions

| Export | Signature | Description |
| --- | --- | --- |
| `triangleCorners`, `squareCorners` | `() => [number, number, number][]` | Triangle and square foundation corners in meters |
| `edgePieceHeight` | `(kind: PieceKind) => Exact` | Vertical span occupied by an edge-mounted structural piece (`STORY`, `HALF_STORY`, `QUARTER_STORY`, or `ZERO`) |
| `localSockets` | `(kind: PieceKind) => Socket[]` | Local `"edge"`, `"top"`, `"cell"` sockets (`HalfWall` emits a `1.5 m` upper `"edge"` socket for split-level floors and vertical stacking; `FloorFrame` / `FloorTriangleFrame` emit bay-level `"top"` sockets for hatches) |
| `worldSocket`, `worldSockets` | `(pose, socket) => Socket` / `(kind, pose) => Socket[]` | Transform sockets to building frame |
| `socketFor` | `(kind: PieceKind) => SocketKind` | Required socket kind for placement |
| `snapPose` | `(kind: PieceKind, target: Socket, own = 0) => PiecePose` | Exact snap onto target socket |
| `poseEq`, `poseToJSON`, `poseFromJSON`, `poseToFloat` | pose helpers | Equality, JSON, `{ position, yaw, quaternion }` float conversion |
| `latticePose` | `(xSteps: number, zSteps: number, yaw: Yaw = 0, ySteps = 0) => PiecePose` | Ground lattice pose in `0.25 m` steps |
| `canPlace` | `(existing: readonly PlacedPiece[], kind: PieceKind, rawPose: PiecePose) => { ok: boolean; reason: string }` | Exact overlap, edge-interval, frame-insert exclusivity, and structural support check |

### Construction operations

`createPlacementIndex(existing)` indexes trusted pieces with unique IDs. Use `canPlaceWithIndex` for repeated queries. The low-level `addPieceToPlacementIndex` assumes validated input. Treat stored pieces and exact values as immutable.

| Operation | Effect |
|---|---|
| `previewPlacement(index, kind, socket, turn)` | Snap and validate without insertion. Turns select foundation edges, reverse walls and doors, or rotate square and triangular caps by 90° and 120° respectively. |
| `placePiece(index, piece)` | Check ID and placement, then insert on success. |
| `validateBlueprint(index, pieces)` | Check pieces in order against the world and earlier steps without mutation. |
| `applyBlueprint(index, pieces)` | Recheck the proposal and append every piece together on success. |
| `resolveSupport(pieces)` | Rebuild from ground pads and return the supported index and unsupported remainder. |
| `removePiece(index, id)` | Recheck support in the contact component, rebuild the occupancy index and report the unsupported pieces removed with the target. |

Blueprints return `{ ok: true }` or `{ ok: false, step, id, reason }`. Step indices start at zero. Removal replaces the index's internal arrays and maps, so read them from the index again after removal.

## Street pads and external spans

`Street` occupies a square module with four edge sockets. It is independently supported. Placing the next pad uses the same exact edge alignment as a square foundation. A pad has no upper floor or wall support.

`edgeSpan(socket, inward = false)` takes an edge socket from `worldSockets` and returns two XYZ tuples in meters. Both corners use exact arithmetic until conversion. The default order faces out of the piece. Use `true` at the receiving edge. The endpoints can feed any geometry consumer that takes an ordered cross section. Keep the original pose for subsequent placement and serialization.

## Individual footprints

`buildFootprint(id, pose, width, depth, stories)` generates one rectangular building. Supply positive integer counts of modules and stories. Validate its ordered `pieces` against the destination index before committing.

## Instancing (`instancing`)

```ts
import type { PieceKind } from "@khr3/c12";

export interface InstanceBatch {
  kind: PieceKind;
  count: number;
  /** `count * 16` floats, column-major. Pass to `new THREE.InstancedBufferAttribute(matrices, 16)`. */
  matrices: Float32Array;
}
```

| Export | Signature | Description |
| --- | --- | --- |
| `writePieceMatrix` | `(p: PlacedPiece, out: Float32Array, offset: number) => void` | Column-major 4×4 matrix in building-local frame |
| `instanceBatches` | `(pieces: readonly PlacedPiece[]) => InstanceBatch[]` | One batch per `PieceKind` in building-local frame |
| `mergeBatches` | `(batches: readonly InstanceBatch[]) => InstanceBatch[]` | Concatenate chunk batches per `PieceKind` |

## Continuous `SE(3)` Building Sites, Deep-Skirt Terrain Fit, & Magnetic Ray Snapping (`snap`)

`C12Site` anchors each independent building in its own continuous world `SE(3)` root frame `(origin, yawRad)` so Foundation #1 plants anywhere at any camera heading while every piece inside that building stays on the exact $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$ ring with zero drift.

```ts
import {
  createSite, plantBuilding, placeInSite, snapRay, siteInstanceBatches
} from "@khr3/c12";

const site = createSite();
const groundY = (x: number, z: number) => 0.12 * x;

// Free-plant Foundation #1 at an arbitrary world position and 17° heading
const first = snapRay(site, [2, 3.2, -3], [0, -0.45, 0.89], "FoundationSquare", {
  groundHit: [2, groundY(2, 1.5), 1.5],
  playerYawRad: (17 * Math.PI) / 180,
  sampleTerrainHeight: groundY,
});
if (first.mode === "free" && first.ok) {
  plantBuilding(site, "b1", "f0", "FoundationSquare", first.origin, first.yawRad, groundY);
}

// Magnetic ray-to-socket snap for subsequent pieces (with camera-side wall facing & hysteresis)
const wallHit = snapRay(site, [2, 2.8, -2.5], [0, -0.35, 0.93], "Wall", {
  turn: 0,
  lockedSocketKey: null,
});
if (wallHit.mode === "socket" && wallHit.ok) {
  placeInSite(site, wallHit.buildingId, { id: "w0", kind: "Wall", pose: wallHit.pose }, groundY);
}

const batches = siteInstanceBatches(site);
```

| Export | Signature | Description |
| --- | --- | --- |
| `createSite` | `() => C12Site` | Empty multi-building site |
| `plantBuilding` | `(site, buildingId, pieceId, kind, origin, yawRad, sampleTerrainHeight?, skirtOptions?) => { ok: true; building: BuildingRoot } \| { ok: false; reason: string }` | Plant Foundation #1 in a continuous `SE(3)` root frame with deep-skirt terrain and cross-building 2D SAT checks |
| `placeInSite` | `(site, buildingId, piece, sampleTerrainHeight?, skirtOptions?) => { ok: boolean; reason: string }` | Place a snapped piece into an existing building, enforcing exact C12 support, cross-building SAT, and foundation skirt bounds |
| `removeFromSite` | `(site, buildingId, pieceId) => ...` | Remove a piece, cascade unsupported dependents, and prune empty buildings |
| `snapRay` | `(site, rayOrigin, rayDir, kind, options?) => SnapRayResult` | Project a 3D cursor/camera ray against all site sockets (3D edge segments + horizontal bays), auto-orient walls toward camera, apply `lockedSocketKey` hysteresis (`hysteresisMeters`), and fall back to free-ground foundation planting with ray-pitch lift (`freePlantReach`, default `4.5 m`) |
| `checkFoundationSkirtTerrain` | `(polyXZ, deckY, sampleTerrainHeight, options?) => { ok: boolean; reason: string; minReveal: number; maxReveal: number }` | Enforce exact `3 m` foundation burial window `yMin <= deckY <= yMin + skirtDepth` (`skirtDepth` default `3.0 m`, zero artificial offsets): top deck is at least partially exposed (`deckY >= yMin`, `0.000 m` flush on flat ground) and every corner of the bottom sits at or below terrain (`deckY - skirtDepth <= yMin`) |
| `solveFoundationDeckY` | `(polyXZ, aimDeckY, sampleTerrainHeight?, options?) => number` | Clamp desired `aimDeckY` into the exact `[yMin, yMin + skirtDepth]` foundation burial window over static terrain |
| `pieceWorldPose` | `(root, pose) => WorldPoseFloat` | Compose exact local `PiecePose` with building `(origin, yawRad)` into world `{ position, yaw, quaternion }` |
| `slabWorldPolygonXZ` | `(root, kind, pose) => [number, number][]` | World XZ polygon corners for square or triangle slabs |
| `checkCrossBuildingOverlap` | `(site, targetBuildingId, root, kind, pose) => { ok: boolean; reason: string }` | 2D SAT + vertical band overlap check across independent building frames |
| `localToWorldPoint`, `worldToLocalPoint`, `worldToLocalDir` | coordinate helpers | Transform points and directions between world space and a building root |
| `writeWorldPieceMatrix`, `siteInstanceBatches` | instancing helpers | Write composed world 4×4 column-major matrices across all buildings in a `C12Site` |

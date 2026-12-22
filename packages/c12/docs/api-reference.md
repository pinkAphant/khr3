# `@khr3/c12` API and Configuration Guide

Import the public functions and types from `@khr3/c12`. The exact arithmetic, placement, conditional roof derivation, and batching functions have no runtime dependencies.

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
- Exact canonical ring lattice: `1` module = `12` steps (`3` canonical ring units so $\sqrt{3}/3$ cancels `1/3` inside $\mathbb{Z}[1/2, \sqrt{3}]$).
- Uniform `N × N × N` physical scale parameter `C12Scale` (`number | { moduleMeters?: number }`, defaulting to `DEFAULT_MODULE_METERS = 3`): maps canonical module edges and story height uniformly to `N` meters across `c12ToMeters`, `poseToFloat`, `edgeSpan`, `squareCorners`, `triangleCorners`, `writePieceMatrix`, `instanceBatches`, `createSite(scale?)`, `checkFoundationSkirtTerrain`, `solveFoundationDeckY`, `snapRay`, `apertureVolumeSpec`, and `createBuildingInterior(index, apertures?, scale?)` while keeping `45°` roofs/stairs and zero-drift exact $\mathbb{Z}[1/2, \sqrt{3}]$ ring closure invariant. Note: instance matrices scale piece **positions** only (unit rotation diagonal) — supply `N × N` meshes matching `moduleMeters` (or apply uniform `moduleMeters / 3` scale in your renderer).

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
| `STEP`, `STEP_METERS` | `exact(1, 0, 2)` / `0.25` | Canonical grid increment (`1/12` module; `0.25 m` at default `3 m` scale) |
| `MODULE_STEPS`, `MODULE`, `MODULE_METERS` | `12` / `scale(STEP, 12)` / `3` | Canonical foundation edge / story height (`3` ring units) |
| `steps`, `meters` | `(n: number) => Exact` | Exact canonical length constructors |
| `T_IDENTITY` | `ExactTransform` | Identity transform |
| `transform`, `translation`, `yawTransform`, `placement` | constructors | Build `ExactTransform` |
| `compose`, `invert`, `applyPoint`, `applyDirection`, `tEq`, `relative` | ops | Exact rigid transform algebra |
| `tToFloat` | `(t: ExactTransform) => { position, quaternion }` | Final float pose in canonical units |
| `tToJSON`, `tFromJSON` | `(t: ExactTransform) => ExactTransformJSON` / `(j: ExactTransformJSON) => ExactTransform` | Exact transform JSON serialization |
| `latticePoint`, `alongYaw`, `acrossYaw`, `turtleMove` | lattice builders | Exact step movement |
| `stepsToFloat`, `latticeToFloat`, `floatToSteps`, `floatToExact` | conversions | Step/canonical conversions (`floatToExact` quantizes to `2^-20`) |
| `nearestYaw`, `yawToFloat`, `yawToQuaternion`, `yawStepToQuaternion`, `slopeToFloat`, `tiltToFloat` | helpers | Angle, `0..11` yaw-step quaternion, and slope helpers |

## Pieces, Roofs & Socket Snapping (`pieces`, `piecePlacement`, `conditional`)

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
  "Roof", "RoofTriangle", "RoofSlope", "RoofTriangleSlope", "RoofGable",
  "Stairs",
] as const;

export const CONDITIONAL_PIECE_KINDS = [
  "RoofTriangleInverted",
  "RoofSideLeft",
  "RoofSideRight",
] as const;

export type PieceKind = (typeof PIECE_KINDS)[number];
export type ConditionalPieceKind = (typeof CONDITIONAL_PIECE_KINDS)[number];
export type RenderPieceKind = PieceKind | ConditionalPieceKind;
export type SocketKind = "edge" | "top" | "cell";

export type C12Scale = number | { readonly moduleMeters?: number };
```

### Piece Constants

| Export | Value | Description |
| --- | --- | --- |
| `DEFAULT_MODULE_METERS` | `3` | Default uniform `N × N × N` module size in meters |
| `SIDE`, `SIDE_METERS` | `MODULE` / `3` | Canonical foundation side length |
| `STORY`, `STORY_METERS` | `MODULE` / `3` | Full story height (`RoofSlope`, `RoofTriangleSlope`, `RoofGable`, `Wall`) |
| `HALF_STORY`, `HALF_STORY_METERS` | `steps(6)` / `1.5` | Half-story height for `HalfWall` and split-level floors |
| `QUARTER_STORY`, `QUARTER_STORY_METERS` | `steps(3)` / `0.75` | Quarter-story height for `LowWall` |
| `TRI_EDGE_YAWS` | `[6, 2, 10]` | Equilateral triangle edge socket yaws |
| `TRI_CORNER_YAWS` | `[0, 4, 8]` | Equilateral triangle corner yaws |

### Piece Functions

| Export | Signature | Description |
| --- | --- | --- |
| `resolveC12Scale` | `(scale?: C12Scale) => ResolvedC12Scale` | Validate and resolve uniform `N × N` scale (`moduleMeters`, `scaleFactor = moduleMeters / 3`) |
| `c12ToMeters` | `(v: ExactVec3, scale?: C12Scale) => [number, number, number]` | Convert exact canonical vector to physical meters |
| `triangleCorners`, `squareCorners` | `(scale?: C12Scale) => [number, number, number][]` | Triangle and square foundation corners in meters |
| `edgePieceHeight` | `(kind: PieceKind) => Exact` | Vertical span occupied by an edge-mounted structural piece (`STORY`, `HALF_STORY`, `QUARTER_STORY`, or `ZERO`) |
| `localSockets` | `(kind: PieceKind) => Socket[]` | Local `"edge"`, `"top"`, `"cell"` sockets (`RoofSlope` emits a high ridge `"edge"` socket at `+STORY` for multi-tier roofs) |
| `worldSocket`, `worldSockets` | `(pose, socket) => Socket` / `(kind, pose) => Socket[]` | Transform sockets to building frame |
| `edgeSpan` | `(socket: Socket, inward?: boolean, scale?: C12Scale) => [[number, number, number], [number, number, number]]` | Ordered module edge endpoints in meters |
| `socketFor` | `(kind: PieceKind) => SocketKind` | Required socket kind for placement |
| `snapPose` | `(kind: PieceKind, target: Socket, own = 0) => PiecePose` | Exact snap onto target socket |
| `poseEq`, `poseToJSON`, `poseFromJSON`, `poseToFloat` | `poseToFloat(p, scale?)` | Equality, JSON, `{ position, yaw, quaternion }` float conversion |
| `latticePose` | `(xSteps: number, zSteps: number, yaw: Yaw = 0, ySteps = 0) => PiecePose` | Ground lattice pose in `1/12`-module steps |
| `canPlace` | `(existing: readonly PlacedPiece[], kind: PieceKind, rawPose: PiecePose) => { ok: boolean; reason: string }` | Exact overlap, edge-interval, commutative `Stairs`+`RoofSlope`, frame-insert exclusivity, and support check |
| `resolveConditionalPieces` | `(index: PlacementIndex) => ConditionalPiece[]` | Purely derive auto-filled `RoofTriangleInverted` (`▲ ▽ ▲`, `Sq + Tri`, 60° `Sq + Sq`) and exact-handedness `RoofSideLeft` / `RoofSideRight` gables |
| `previewConditionalDelta` | `(index: PlacementIndex, kind: PieceKind, pose: PiecePose) => ConditionalDelta` | Preview which conditional pieces would appear/disappear on commit |

### Construction Operations

`createPlacementIndex(existing)` indexes trusted pieces with unique IDs. Use `canPlaceWithIndex` for repeated queries. The low-level `addPieceToPlacementIndex` assumes validated input. Treat stored pieces and exact values as immutable.

| Operation | Effect |
| --- | --- |
| `previewPlacement(index, kind, socket, turn)` | Snap and validate without insertion. Turns select foundation edges, reverse walls/doors, or rotate square (`90°`) and triangular (`120°`) caps. |
| `placePiece(index, piece)` | Check ID and placement, then insert on success. |
| `validateBlueprint(index, pieces)` | Check pieces in order against the world and earlier steps without mutation. |
| `applyBlueprint(index, pieces)` | Recheck the proposal and append every piece together on success. |
| `resolveSupport(pieces)` | Rebuild from ground pads and return the supported index and unsupported remainder. |
| `removePiece(index, id)` | Recheck support in the contact component, rebuild the occupancy index, and report unsupported pieces removed with the target. |

## Street Pads & Footprints

- `Street` occupies a square module with four edge sockets and independent ground support.
- `buildFootprint(id, pose, width, depth, stories)` generates a rectangular structural shell in `pieces` and separate front `DoorLeaf` in `apertures`.
- `buildHouseBlueprint(id, pose, width, depth, options?)` generates a multi-room house with exterior windows, interior partitions, flat or multi-tier full-story gable roofs (`w >= 2` even), and strictly separated `apertures`.

## Instancing (`instancing`)

```ts
export interface InstanceBatch {
  kind: RenderPieceKind;
  count: number;
  /** `count * 16` floats, column-major. Pass to `new THREE.InstancedBufferAttribute(matrices, 16)`. */
  matrices: Float32Array;
}
```

| Export | Signature | Description |
| --- | --- | --- |
| `writePieceMatrix` | `(p: Pick<PlacedPiece \| ConditionalPiece, "pose">, out: Float32Array, offset: number, scale?: C12Scale) => void` | Column-major 4×4 matrix in building-local frame |
| `instanceBatches` | `(pieces: readonly (PlacedPiece \| ConditionalPiece)[], scale?: C12Scale) => InstanceBatch[]` | One batch per `RenderPieceKind` in building-local frame |
| `structuralInstanceBatches` | `(pieces: readonly (PlacedPiece \| ConditionalPiece)[], scale?: C12Scale) => InstanceBatch[]` | Batch only static structural & conditional shell pieces |
| `mergeBatches` | `(batches: readonly InstanceBatch[]) => InstanceBatch[]` | Concatenate chunk batches per `RenderPieceKind` |

## Continuous `SE(3)` Building Sites, Deep-Skirt Terrain Fit, & Magnetic Ray Snapping (`snap`)

`C12Site` anchors each independent building in its own continuous world `SE(3)` root frame `(origin, yawRad)` so Foundation #1 plants anywhere at any camera heading while every piece inside that building stays on the exact $\mathbb{Z}[\frac{1}{2}, \sqrt{3}]$ ring with zero drift.

```ts
import {
  createSite, plantBuilding, placeInSite, snapRay, siteStructuralBatches
} from "@khr3/c12";

const site = createSite(3); // uniform 3 x 3 m modules
const groundY = (x: number, z: number) => 0.12 * x;

const first = snapRay(site, [2, 3.2, -3], [0, -0.45, 0.89], "FoundationSquare", {
  groundHit: [2, groundY(2, 1.5), 1.5],
  playerYawRad: (17 * Math.PI) / 180,
  sampleTerrainHeight: groundY,
  validateFootprint: ({ polyXZ }) =>
    roadNetwork.intersects(polyXZ, 1.5) ? { ok: false, reason: "Blocked by road" } : { ok: true },
});
if (first.mode === "free" && first.ok) {
  plantBuilding(site, "b1", "f0", "FoundationSquare", first.origin, first.yawRad, groundY);
}
```

| Export | Signature | Description |
| --- | --- | --- |
| `createSite` | `(scale?: C12Scale) => C12Site` | Empty multi-building site under uniform `N × N` scale |
| `plantBuilding` | `(site, buildingId, pieceId, kind, origin, yawRad, sampleTerrainHeight?, skirtOptions?) => { ok: true; building: BuildingRoot } \| { ok: false; reason: string }` | Plant Foundation #1 in a continuous `SE(3)` root frame with deep-skirt terrain, `validateFootprint`, and cross-building 2D SAT checks |
| `placeInSite` | `(site, buildingId, piece, sampleTerrainHeight?, skirtOptions?) => { ok: boolean; reason: string }` | Place a snapped piece into an existing building, enforcing exact C12 support, cross-building SAT, `validateFootprint`, and skirt depth |
| `removeFromSite` | `(site, buildingId, pieceId) => ...` | Remove a piece, cascade unsupported dependents, and prune empty buildings |
| `snapRay` | `(site, rayOrigin, rayDir, kind, options?) => SnapRayResult` | Project a 3D ray against all site sockets with hysteresis, `validateFootprint`, red/blue ghost socket priority, `conditionalDelta` preview, and free-plant fallback |
| `checkFoundationSkirtTerrain` | `(polyXZ, deckY, sampleTerrainHeight, options?) => { ok: boolean; reason: string; minReveal: number; maxReveal: number }` | Enforce exact `N m` foundation burial window `yMin <= deckY <= yMin + skirtDepth` (`skirtDepth` defaults to `scale.moduleMeters`) |
| `solveFoundationDeckY` | `(polyXZ, aimDeckY, sampleTerrainHeight?, options?) => number` | Clamp desired `aimDeckY` into `[yMin, yMin + skirtDepth]` |
| `pieceWorldPose` | `(root, pose) => WorldPoseFloat` | Compose exact local `PiecePose` with building `(origin, yawRad, scale)` into world `{ position, yaw, quaternion }` |
| `slabWorldPolygonXZ` | `(root, kind, pose) => [number, number][]` | World XZ polygon corners for square or triangle slabs |
| `checkCrossBuildingOverlap` | `(site, targetBuildingId, root, kind, pose) => { ok: boolean; reason: string }` | 2D SAT + vertical band overlap check across independent building frames |
| `localToWorldPoint`, `worldToLocalPoint`, `worldToLocalDir` | coordinate helpers | Transform points and directions between world space and a building root |
| `writeWorldPieceMatrix`, `siteInstanceBatches` | instancing helpers | Write composed world 4×4 column-major matrices across all buildings in a `C12Site` |
| `siteStructuralBatches` | `(site: C12Site, options?: { includeConditional?: boolean }) => InstanceBatch[]` | Batch static structural shell + conditional roof fillers/gables (excludes operable apertures) |
| `siteApertureEntities` | `(site: C12Site) => SiteApertureEntity[]` | Extract all separate operable aperture entities with world `SE(3)` poses |

---

## Separate Operable Apertures, Exact 3D `{ solid, clearance }` Volume Math, and Interior Layout

### 1. Structural Shell vs. Separate Operable Apertures

`STRUCTURAL_PIECE_KINDS` (`isStructuralPieceKind`) and `APERTURE_PIECE_KINDS` (`isAperturePieceKind`) separate static building shells from operable aperture entities (`DoorLeaf`, `WindowLeaf`, `DoubleDoor`, `GarageDoor`, `LadderHatch`, `LadderHatchTriangle`):

- `buildFootprint` and `buildHouseBlueprint` emit **only** static structural pieces in `building.pieces` and emit operable apertures separately in `building.apertures`.
- `structuralInstanceBatches(pieces, scale?)` and `siteStructuralBatches(site)` build `InstancedMesh` buffers strictly for the static structural shell (plus derived conditional roof pieces), while `siteApertureEntities(site)` extracts separate world-posed aperture entities.

### 2. Agnostic `{ solid, clearance }` 3D OBB + Convex-Prism SAT Placement

`@khr3/c12` stays joint-schema-free and domain-neutral: any placeable object or aperture is represented by a `PlaceableVolumeSpec` containing resting `solid` boxes, optional swept/access `clearance` boxes (authored directly or pre-baked once from a `KHR_physics_rigid_bodies` bundle via `@khr3/core`'s `bakeKhrClearance`), and optional child `surfaces`:

- Both manual placement (`canPlaceFurnishing` / `placeFurnishing`) and procedural room layout (`extractBuildingRooms` → `zoneBuildingRooms` → `furnishBuilding`) execute the **exact same 3D SAT query**:
  - `candidate.solid` and `candidate.clearance` must clear all static and conditional C12 structural solids (15-axis OBB SAT for walls/floors/slopes + exact 3D convex-prism SAT for triangular slabs, `FloorTriangleFrame`, `RoofTriangleSlope`, `RoofTriangleInverted`, `RoofSideLeft`, `RoofSideRight`, and `RoofGable`).
  - Against every mounted aperture and placed object `other`, `canPlaceFurnishing` enforces `solid_A ∩ solid_B = ∅`, `clearance_A ∩ solid_B = ∅`, and `solid_A ∩ clearance_B = ∅` while permitting `clearance_A ∩ clearance_B ≠ ∅` for independent operation (so facing operable fronts require `max(d_A, d_B)` rather than `d_A + d_B`, and genuinely crossing corner apertures coexist).

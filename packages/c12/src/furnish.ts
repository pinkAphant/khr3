/**
 * Pure math-based C12 room graph extraction, engine-agnostic room zoning, separate aperture
 * mounting (`DoorLeaf`, `DoubleDoor`, `WindowLeaf`, `GarageDoor`, `LadderHatch`), exact 3D
 * convex-prism + OBB SAT structural collision (including derived conditional roofs & gables),
 * and unified `{ solid, clearance }` placement & auto-furnishing (`canPlaceFurnishing` / `furnishBuilding`).
 *
 * Manual placement and procedural auto-furnishing execute the exact same `canPlaceFurnishing` query.
 */
import type { PlacedAperture } from "./footprint.js";
import { canonicalEdgeKey, createPlacementIndex, exactVecKey, type PlacementIndex } from "./piecePlacement.js";
import { placePiece } from "./building/placement.js";
import { resolveConditionalPieces } from "./conditional.js";
import {
    type AperturePieceKind,
    type C12Scale,
    type ConditionalPiece,
    type PieceKind,
    type PiecePose,
    type PlacedPiece,
    type RenderPieceKind,
    type ResolvedC12Scale,
    c12ToMeters,
    isAperturePieceKind,
    isStructuralPieceKind,
    poseToFloat,
    resolveC12Scale,
    squareCorners,
    triangleCorners,
    worldSockets,
} from "./pieces.js";
import { type Yaw } from "./rotation.js";
import { yawToFloat } from "./transform.js";
import {
    type AABB3,
    type LocalBox,
    type PlaceableVolumeSpec,
    type QuatTuple,
    type RigidPose3,
    type TransformedVolume,
    type Vec3Tuple,
    type WorldConvexPrism,
    type WorldOBB,
    apertureVolumeSpec,
    composeRigid,
    extrudeConvexPrism,
    localBoxToWorldOBB,
    obbOverlapsConvexPrism3D,
    obbToAABB,
    obbsOverlap3D,
    poseFromYaw,
    quatFromAxisAngle,
    quatNormalize,
    quatRotateVec,
    transformVolumeSpec,
} from "./volumes.js";

function createRng(seed: number): () => number {
    let a = seed >>> 0;
    return () => {
        a = (a + 0x6d2b79f5) >>> 0;
        let t = Math.imul(a ^ (a >>> 15), 1 | a);
        t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
}

function deriveSeed(seed: number, tag: string): number {
    let h = (0x811c9dc5 ^ (seed >>> 0)) >>> 0;
    for (let i = 0; i < tag.length; i++) {
        h ^= tag.charCodeAt(i);
        h = Math.imul(h, 0x01000193) >>> 0;
    }
    h ^= h >>> 16;
    h = Math.imul(h, 0x85ebca6b) >>> 0;
    h ^= h >>> 13;
    return (Math.imul(h, 0xc2b2ae35) ^ (h >>> 16)) >>> 0;
}

// ---------------------------------------------------------------------------
// Exact 3D Structural Solids (OBBs + Exact Triangular/Sloped Prisms)
// ---------------------------------------------------------------------------

const WALL_THICK_RATIO = 0.16 / 3;
const FLOOR_SLAB_THICK_RATIO = 0.04 / 3;
const SQRT2 = Math.SQRT2;
const SQRT3 = Math.sqrt(3);

export type StructuralSolid =
    | { readonly kind: "obb"; readonly pieceId: string; readonly obb: WorldOBB; readonly aabb: AABB3 }
    | { readonly kind: "prism"; readonly pieceId: string; readonly prism: WorldConvexPrism; readonly aabb: AABB3 };

function triLocalCorners(N: number): [Vec3Tuple, Vec3Tuple, Vec3Tuple] {
    // Exact C12 equilateral triangle corners (centroid at (0, 0, 0)):
    // C0 (apex +Z): (0, 0, N * sqrt(3)/3), C1: (+N/2, 0, -N * sqrt(3)/6), C2: (-N/2, 0, -N * sqrt(3)/6)
    const rOut = (N * SQRT3) / 3;
    const rIn = (N * SQRT3) / 6;
    const h = N * 0.5;
    return [
        [0, 0, rOut],
        [h, 0, -rIn],
        [-h, 0, -rIn],
    ];
}

function structuralLocalBoxes(kind: RenderPieceKind, sc: ResolvedC12Scale): LocalBox[] {
    const N = sc.moduleMeters;
    const k = sc.scaleFactor;
    const halfN = N * 0.5;
    const quarterN = N * 0.25;
    const wallThick = N * WALL_THICK_RATIO;
    const slabThick = N * FLOOR_SLAB_THICK_RATIO;
    const diagLen = N * SQRT2;
    const angle45 = Math.PI / 4;

    switch (kind) {
        case "FoundationSquare":
        case "Street":
            return [{ center: [0, -0.10 * k, 0], size: [N, 0.20 * k, N] }];
        case "Floor":
            return [{ center: [0, -slabThick * 0.5, 0], size: [N, slabThick, N] }];
        case "FloorFrame": {
            const rim = 0.85 * k;
            const off = (N - rim) * 0.5;
            const y = -slabThick * 0.5;
            return [
                { center: [-off, y, 0], size: [rim, slabThick, N] },
                { center: [off, y, 0], size: [rim, slabThick, N] },
                { center: [0, y, -off], size: [N - 2 * rim, slabThick, rim] },
                { center: [0, y, off], size: [N - 2 * rim, slabThick, rim] },
            ];
        }
        case "Roof":
            return [{ center: [0, slabThick * 0.5, 0], size: [N, slabThick, N] }];
        case "RoofSlope": {
            // Exact 45-deg full-story roof slab rising from (z = -N/2, y = 0) to (z = +N/2, y = N).
            // Offset along the exact tilted outward normal (0, +cos(45), -sin(45)) by +slabThick/2 so
            // the underside plane passes cleanly through the eave and ridge lines with zero dip.
            const nShift = slabThick * 0.5 * Math.SQRT1_2;
            return [
                {
                    center: [0, halfN + nShift, -nShift],
                    size: [N, slabThick, diagLen],
                    rotation: quatFromAxisAngle([-1, 0, 0], angle45),
                },
            ];
        }
        case "Wall":
            return [{ center: [0, halfN, 0], size: [N, N, wallThick] }];
        case "HalfWall":
            return [{ center: [0, halfN * 0.5, 0], size: [N, halfN, wallThick] }];
        case "LowWall":
            return [{ center: [0, quarterN * 0.5, 0], size: [N, quarterN, wallThick] }];
        case "Doorway":
            return [
                { center: [-1.01 * k, halfN, 0], size: [0.98 * k, N, wallThick] },
                { center: [1.01 * k, halfN, 0], size: [0.98 * k, N, wallThick] },
                { center: [0, 2.60 * k, 0], size: [1.04 * k, 0.80 * k, wallThick] },
            ];
        case "WindowWall":
            return [
                { center: [0, 0.45 * k, 0], size: [N, 0.90 * k, wallThick] },
                { center: [0, 2.55 * k, 0], size: [N, 0.90 * k, wallThick] },
                { center: [-1.075 * k, 1.50 * k, 0], size: [0.85 * k, 1.20 * k, wallThick] },
                { center: [1.075 * k, 1.50 * k, 0], size: [0.85 * k, 1.20 * k, wallThick] },
            ];
        case "WallFrame":
            return [
                { center: [-1.425 * k, halfN, 0], size: [0.15 * k, N, wallThick] },
                { center: [1.425 * k, halfN, 0], size: [0.15 * k, N, wallThick] },
                { center: [0, 2.85 * k, 0], size: [2.70 * k, 0.30 * k, wallThick] },
            ];
        case "Stairs":
            return [
                {
                    center: [0, halfN, 0],
                    size: [N * 0.88, 0.22 * k, diagLen * 0.92],
                    rotation: quatFromAxisAngle([-1, 0, 0], angle45),
                },
            ];
        default:
            return [];
    }
}

function structuralPrisms(
    kind: RenderPieceKind,
    pose: RigidPose3,
    pieceId: string,
    sc: ResolvedC12Scale,
): WorldConvexPrism[] {
    const N = sc.moduleMeters;
    const k = sc.scaleFactor;
    const wallThick = N * WALL_THICK_RATIO;
    const slabThick = N * FLOOR_SLAB_THICK_RATIO;
    const [c0, c1, c2] = triLocalCorners(N);

    switch (kind) {
        case "FoundationTriangle":
            return [extrudeConvexPrism([c0, c1, c2], [0, -0.20 * k, 0], pose, pieceId)];
        case "FloorTriangle":
            return [extrudeConvexPrism([c0, c1, c2], [0, -slabThick, 0], pose, pieceId)];
        case "RoofTriangle":
            return [extrudeConvexPrism([c0, c1, c2], [0, slabThick, 0], pose, pieceId)];
        case "FloorTriangleFrame": {
            // Three exact trapezoidal rim strips around the central concentric triangle opening (inset scale 0.52).
            const innerScale = 0.52;
            const i0: Vec3Tuple = [c0[0] * innerScale, 0, c0[2] * innerScale];
            const i1: Vec3Tuple = [c1[0] * innerScale, 0, c1[2] * innerScale];
            const i2: Vec3Tuple = [c2[0] * innerScale, 0, c2[2] * innerScale];
            const ext: Vec3Tuple = [0, -slabThick, 0];
            return [
                extrudeConvexPrism([c0, c1, i1, i0], ext, pose, `${pieceId}:rim0`),
                extrudeConvexPrism([c1, c2, i2, i1], ext, pose, `${pieceId}:rim1`),
                extrudeConvexPrism([c2, c0, i0, i2], ext, pose, `${pieceId}:rim2`),
            ];
        }
        case "RoofTriangleSlope": {
            // Exact sloped equilateral triangle: base edge (c1, c2) at y = 0, apex c0 at y = N.
            // Face normal: (c2 - c1) = (-N, 0, 0), (c0 - c1) = (-N/2, N, N*sqrt(3)/2)
            // Upward unit normal = (0, sqrt(3)/sqrt(7), -2/sqrt(7)).
            const invNorm = 1 / Math.sqrt(7);
            const ext: Vec3Tuple = [0, slabThick * SQRT3 * invNorm, -slabThick * 2 * invNorm];
            const p0: Vec3Tuple = [c0[0], N, c0[2]];
            const p1: Vec3Tuple = [c1[0], 0, c1[2]];
            const p2: Vec3Tuple = [c2[0], 0, c2[2]];
            return [extrudeConvexPrism([p0, p1, p2], ext, pose, pieceId)];
        }
        case "RoofTriangleInverted": {
            // Exact inverted coplanar triangle: low apex c0 at y = 0, high ridge edge (c1, c2) at y = N.
            // Upward unit normal = (0, sqrt(3)/sqrt(7), +2/sqrt(7)).
            const invNorm = 1 / Math.sqrt(7);
            const ext: Vec3Tuple = [0, slabThick * SQRT3 * invNorm, slabThick * 2 * invNorm];
            const p0: Vec3Tuple = [c0[0], 0, c0[2]];
            const p1: Vec3Tuple = [c1[0], N, c1[2]];
            const p2: Vec3Tuple = [c2[0], N, c2[2]];
            return [extrudeConvexPrism([p0, p1, p2], ext, pose, pieceId)];
        }
        case "RoofSideLeft":
        case "RoofSideRight": {
            // Exact full-story 45-deg right-triangle side wall on a RoofSlope lateral edge:
            // pose is at the edge midpoint with the RoofSlope's yaw (+Z = low-to-high slope direction, X = wall thickness).
            const halfW = N * 0.5;
            const halfT = wallThick * 0.5;
            const tri: Vec3Tuple[] = [
                [-halfT, 0, -halfW],
                [-halfT, 0, halfW],
                [-halfT, N, halfW],
            ];
            return [extrudeConvexPrism(tri, [wallThick, 0, 0], pose, pieceId)];
        }
        case "RoofGable": {
            // Exact right-triangular gable wall in edge local space (X = span [-N/2, +N/2], Y = [0, N], Z = thickness).
            const halfW = N * 0.5;
            const halfT = wallThick * 0.5;
            const tri: Vec3Tuple[] = [
                [-halfW, 0, -halfT],
                [halfW, 0, -halfT],
                [halfW, N, -halfT],
            ];
            return [extrudeConvexPrism(tri, [0, 0, wallThick], pose, pieceId)];
        }
        default:
            return [];
    }
}

/** Build building-local 3D collision OBBs for rectangular C12 structural shell pieces under `scale` (default `3 m`). */
export function structuralPieceOBBs(piece: PlacedPiece | ConditionalPiece, scale?: C12Scale): WorldOBB[] {
    if (!isStructuralPieceKind(piece.kind)) return [];
    const sc = resolveC12Scale(scale);
    const pf = poseToFloat(piece.pose, sc);
    const pose: RigidPose3 = { position: pf.position, quaternion: pf.quaternion };
    return structuralLocalBoxes(piece.kind, sc).map((b) => localBoxToWorldOBB(b, pose, piece.id));
}

/** Build building-local exact 3D structural collision solids (both OBBs and exact triangular/sloped prisms). */
export function structuralPieceSolids(piece: PlacedPiece | ConditionalPiece, scale?: C12Scale): StructuralSolid[] {
    if (!isStructuralPieceKind(piece.kind)) return [];
    const sc = resolveC12Scale(scale);
    const pf = poseToFloat(piece.pose, sc);
    const pose: RigidPose3 = { position: pf.position, quaternion: pf.quaternion };
    const out: StructuralSolid[] = [];
    for (const b of structuralLocalBoxes(piece.kind, sc)) {
        const obb = localBoxToWorldOBB(b, pose, piece.id);
        out.push({ kind: "obb", pieceId: piece.id, obb, aabb: obbToAABB(obb) });
    }
    for (const prism of structuralPrisms(piece.kind, pose, piece.id, sc)) {
        out.push({ kind: "prism", pieceId: piece.id, prism, aabb: prism.aabb });
    }
    return out;
}

// ---------------------------------------------------------------------------
// Room Graph Extraction & Agnostic Room Zoning
// ---------------------------------------------------------------------------

export interface RoomWallEdge {
    readonly midpoint: Vec3Tuple;
    readonly inwardNormal: Vec3Tuple;
    readonly inwardYawRad: number;
    readonly edgeKind: "solid" | "window" | "door" | "frame" | "open";
    readonly isExterior: boolean;
}

export interface RoomCell {
    readonly pieceId: string;
    readonly kind: "FoundationSquare" | "Floor" | "FloorFrame" | "FoundationTriangle" | "FloorTriangle" | "FloorTriangleFrame";
    readonly pose: PiecePose;
    readonly center: Vec3Tuple;
    readonly polygonXZ: [number, number][];
    readonly edges: readonly RoomWallEdge[];
    readonly hasStairs: boolean;
}

export interface BuildingRoom {
    readonly roomId: string;
    readonly storyIndex: number;
    readonly floorY: number;
    readonly cells: readonly RoomCell[];
    readonly exteriorDoorCount: number;
    readonly interiorDoorCount: number;
    readonly windowCount: number;
    readonly hasStairs: boolean;
    readonly connectedRoomIds: readonly string[];
}

export interface RoomZoneRule<RoomZoneId extends string = string> {
    readonly zone: RoomZoneId;
    readonly weight: number;
    readonly story?: "ground" | "upper" | "any";
    readonly minCells?: number;
    readonly maxCells?: number;
    readonly requiresExteriorDoor?: boolean;
    readonly minWindows?: number;
    readonly allowStairwell?: boolean;
}

export interface ZonedBuildingRoom<RoomZoneId extends string = string> extends BuildingRoom {
    readonly zone: RoomZoneId;
}

function pointInPolygon2D(px: number, pz: number, poly: readonly (readonly [number, number])[]): boolean {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
        const ax = poly[j]![0], az = poly[j]![1];
        const bx = poly[i]![0], bz = poly[i]![1];
        if ((az > pz) !== (bz > pz) && px < ((bx - ax) * (pz - az)) / (bz - az) + ax) {
            inside = !inside;
        }
    }
    return inside;
}

function pointToPolyEdgeDist2D(px: number, pz: number, poly: readonly (readonly [number, number])[]): number {
    let minSq = Infinity;
    for (let i = 0; i < poly.length; i++) {
        const a = poly[i]!, b = poly[(i + 1) % poly.length]!;
        const ux = b[0] - a[0], uz = b[1] - a[1];
        const lenSq = ux * ux + uz * uz;
        const t = lenSq > 1e-12 ? Math.max(0, Math.min(1, ((px - a[0]) * ux + (pz - a[1]) * uz) / lenSq)) : 0;
        const dx = px - (a[0] + ux * t), dz = pz - (a[1] + uz * t);
        const dSq = dx * dx + dz * dz;
        if (dSq < minSq) minSq = dSq;
    }
    return Math.sqrt(minSq);
}

function isTriFloorCell(kind: PieceKind): boolean {
    return kind === "FoundationTriangle" || kind === "FloorTriangle" || kind === "FloorTriangleFrame";
}

function slabPolygonXZ(kind: PieceKind, pose: PiecePose, sc: ResolvedC12Scale): [number, number][] {
    const pf = poseToFloat(pose, sc);
    const c = Math.cos(pf.yaw);
    const s = Math.sin(pf.yaw);
    const corners = isTriFloorCell(kind) ? triangleCorners(sc) : squareCorners(sc);
    return corners.map(([lx, , lz]) => [
        pf.position[0] + lx * c + lz * s,
        pf.position[2] - lx * s + lz * c,
    ]);
}

export function extractBuildingRooms(index: PlacementIndex, scale?: C12Scale): BuildingRoom[] {
    const sc = resolveC12Scale(scale);
    const floorPieces = index.pieces.filter(
        (p): p is PlacedPiece & { kind: RoomCell["kind"] } =>
            p.kind === "FoundationSquare" ||
            p.kind === "Floor" ||
            p.kind === "FloorFrame" ||
            p.kind === "FoundationTriangle" ||
            p.kind === "FloorTriangle" ||
            p.kind === "FloorTriangleFrame",
    );
    if (floorPieces.length === 0) return [];

    const edgePieceByKey = new Map<string, PieceKind>();
    const stairKeySet = new Set<string>();
    for (const p of index.pieces) {
        // LowWall (0.25-story railing/parapet) stays in 3D structural collision but does not divide rooms.
        if (
            p.kind === "Wall" ||
            p.kind === "HalfWall" ||
            p.kind === "Doorway" ||
            p.kind === "WindowWall" ||
            p.kind === "WallFrame" ||
            p.kind === "RoofGable"
        ) {
            edgePieceByKey.set(canonicalEdgeKey(p.pose.pos, p.pose.yaw), p.kind);
        } else if (p.kind === "Stairs") {
            stairKeySet.add(exactVecKey(p.pose.pos));
        }
    }

    interface RawCell {
        idx: number;
        piece: PlacedPiece & { kind: RoomCell["kind"] };
        floorY: number;
        center: Vec3Tuple;
        polyXZ: [number, number][];
        edgeSockets: { key: string; mid: Vec3Tuple; outwardYaw: Yaw }[];
        hasStairs: boolean;
    }

    const rawCells: RawCell[] = floorPieces.map((piece, idx) => {
        const pf = poseToFloat(piece.pose, sc);
        const template = isTriFloorCell(piece.kind) ? "FoundationTriangle" : "FoundationSquare";
        const edgeSockets = worldSockets(template, piece.pose)
            .filter((s) => s.kind === "edge")
            .map((s) => ({
                key: canonicalEdgeKey(s.mid, s.yaw),
                mid: c12ToMeters(s.mid, sc),
                outwardYaw: s.yaw,
            }));
        const sKey = exactVecKey(piece.pose.pos);
        return {
            idx,
            piece,
            floorY: pf.position[1],
            center: pf.position,
            polyXZ: slabPolygonXZ(piece.kind, piece.pose, sc),
            edgeSockets,
            hasStairs: stairKeySet.has(sKey),
        };
    });

    const cellsSharingEdge = new Map<string, number[]>();
    for (const c of rawCells) {
        for (const es of c.edgeSockets) {
            const list = cellsSharingEdge.get(es.key);
            if (list) list.push(c.idx);
            else cellsSharingEdge.set(es.key, [c.idx]);
        }
    }

    const classifyEdge = (k: PieceKind | undefined): RoomWallEdge["edgeKind"] => {
        if (!k) return "open";
        if (k === "Doorway") return "door";
        if (k === "WindowWall") return "window";
        if (k === "WallFrame") return "frame";
        return "solid";
    };

    const roomCellsBuilt: RoomCell[] = rawCells.map((c) => {
        const edges: RoomWallEdge[] = c.edgeSockets.map((es) => {
            const edgeKind = classifyEdge(edgePieceByKey.get(es.key));
            const shared = cellsSharingEdge.get(es.key) ?? [];
            const isExterior = shared.length <= 1;
            const outYawRad = yawToFloat(es.outwardYaw);
            const inNx = -Math.sin(outYawRad);
            const inNz = -Math.cos(outYawRad);
            const inwardYawRad = Math.atan2(inNx, inNz);
            return {
                midpoint: es.mid,
                inwardNormal: [inNx, 0, inNz],
                inwardYawRad,
                edgeKind,
                isExterior,
            };
        });
        return {
            pieceId: c.piece.id,
            kind: c.piece.kind,
            pose: c.piece.pose,
            center: c.center,
            polygonXZ: c.polyXZ,
            edges,
            hasStairs: c.hasStairs,
        };
    });

    const visited = new Uint8Array(rawCells.length);
    const cellToRoomId = new Map<number, string>();
    const roomsDraft: {
        roomId: string;
        storyIndex: number;
        floorY: number;
        cellIndices: number[];
    }[] = [];

    // Compute story index directly from physical elevation relative to lowest floor so split-level
    // half-story shelves do not shift full story 1 up to story 2.
    const minFloorY = rawCells.reduce((m, c) => Math.min(m, c.floorY), Infinity);
    const storyIndexOf = (y: number): number => Math.max(0, Math.floor((y - minFloorY) / sc.moduleMeters + 1e-4));

    for (let i = 0; i < rawCells.length; i++) {
        if (visited[i]) continue;
        const roomId = `room:${roomsDraft.length}`;
        const queue = [i];
        visited[i] = 1;
        const comp: number[] = [];

        while (queue.length > 0) {
            const curIdx = queue.shift()!;
            comp.push(curIdx);
            cellToRoomId.set(curIdx, roomId);
            const cur = rawCells[curIdx]!;
            for (const es of cur.edgeSockets) {
                const kind = classifyEdge(edgePieceByKey.get(es.key));
                if (kind !== "open") continue;
                for (const nb of cellsSharingEdge.get(es.key) ?? []) {
                    if (!visited[nb] && Math.abs(rawCells[nb]!.floorY - cur.floorY) < 1e-3) {
                        visited[nb] = 1;
                        queue.push(nb);
                    }
                }
            }
        }

        roomsDraft.push({
            roomId,
            storyIndex: storyIndexOf(rawCells[i]!.floorY),
            floorY: rawCells[i]!.floorY,
            cellIndices: comp,
        });
    }

    return roomsDraft.map((r) => {
        const cells = r.cellIndices.map((idx) => roomCellsBuilt[idx]!);
        let exteriorDoorCount = 0;
        let interiorDoorCount = 0;
        let windowCount = 0;
        const connected = new Set<string>();

        for (const cIdx of r.cellIndices) {
            const raw = rawCells[cIdx]!;
            for (const es of raw.edgeSockets) {
                const kind = classifyEdge(edgePieceByKey.get(es.key));
                const shared = cellsSharingEdge.get(es.key) ?? [];
                const isExt = shared.length <= 1;
                if (kind === "window" && isExt) windowCount++;
                if (kind === "door" || kind === "frame") {
                    if (isExt) {
                        exteriorDoorCount++;
                    } else {
                        for (const otherIdx of shared) {
                            const otherRoom = cellToRoomId.get(otherIdx);
                            if (otherRoom && otherRoom !== r.roomId) {
                                interiorDoorCount++;
                                connected.add(otherRoom);
                            }
                        }
                    }
                }
            }
        }

        return {
            roomId: r.roomId,
            storyIndex: r.storyIndex,
            floorY: r.floorY,
            cells,
            exteriorDoorCount,
            interiorDoorCount,
            windowCount,
            hasStairs: cells.some((c) => c.hasStairs),
            connectedRoomIds: Array.from(connected),
        };
    });
}

export function zoneBuildingRooms<RoomZoneId extends string = string>(
    rooms: readonly BuildingRoom[],
    rules: readonly RoomZoneRule<RoomZoneId>[],
    seed = 1,
): ZonedBuildingRoom<RoomZoneId>[] {
    if (rules.length === 0) {
        throw new RangeError("zoneBuildingRooms requires at least one RoomZoneRule");
    }
    const rng = createRng(deriveSeed(seed, "room-zoning"));
    return rooms.map((room) => {
        const eligible = rules.filter((rule) => {
            if (!(rule.weight > 0)) return false;
            if (rule.story === "ground" && room.storyIndex !== 0) return false;
            if (rule.story === "upper" && room.storyIndex === 0) return false;
            if (rule.minCells !== undefined && room.cells.length < rule.minCells) return false;
            if (rule.maxCells !== undefined && room.cells.length > rule.maxCells) return false;
            if (rule.requiresExteriorDoor && room.exteriorDoorCount === 0) return false;
            if (rule.minWindows !== undefined && room.windowCount < rule.minWindows) return false;
            if (rule.allowStairwell === false && room.hasStairs) return false;
            return true;
        });

        const pool = eligible.length > 0 ? eligible : rules.filter((r) => r.weight > 0);
        if (pool.length === 0) {
            throw new RangeError("No RoomZoneRule has positive weight");
        }
        const total = pool.reduce((acc, r) => acc + r.weight, 0);
        let pick = rng() * total;
        let chosen = pool[pool.length - 1]!.zone;
        for (const r of pool) {
            pick -= r.weight;
            if (pick <= 0) {
                chosen = r.zone;
                break;
            }
        }
        return { ...room, zone: chosen };
    });
}

// ---------------------------------------------------------------------------
// BuildingInterior: Separate Apertures + Asymmetric `{ solid, clearance }` SAT
// ---------------------------------------------------------------------------

export interface InteriorAperture {
    readonly id: string;
    readonly kind: AperturePieceKind;
    readonly framePieceId?: string;
    readonly c12Pose: PiecePose;
    readonly pose: RigidPose3;
    readonly swingSign: 1 | -1;
    readonly spec: PlaceableVolumeSpec;
    readonly volume: TransformedVolume;
}

export interface PlacedFurnishing<ItemId extends string = string> {
    readonly id: string;
    readonly item: ItemId;
    readonly roomId: string | null;
    readonly hostItemId: string | null;
    readonly hostSurfaceName: string | null;
    readonly pose: RigidPose3;
    readonly spec: PlaceableVolumeSpec;
    readonly volume: TransformedVolume;
}

export interface BuildingInterior<ItemId extends string = string> {
    readonly index: PlacementIndex;
    readonly scale: ResolvedC12Scale;
    readonly rooms: readonly BuildingRoom[];
    readonly conditionalPieces: readonly ConditionalPiece[];
    /** All rectangular structural OBBs (backward-compatible view). */
    readonly structuralBoxes: readonly { readonly pieceId: string; readonly obb: WorldOBB }[];
    /** All exact 3D structural solids (OBBs + exact triangular/sloped prisms + conditional roofs/gables). */
    readonly structuralSolids: readonly StructuralSolid[];
    readonly apertures: Map<string, InteriorAperture>;
    readonly furnishings: Map<string, PlacedFurnishing<ItemId>>;
}

export interface CanPlaceFurnishingOptions {
    readonly hostItemId?: string;
    readonly hostSurfaceName?: string;
    readonly ignoreItemId?: string;
    readonly requireSupport?: boolean;
}

export type CanPlaceFurnishingResult =
    | {
        readonly ok: true;
        readonly volume: TransformedVolume;
        readonly roomId: string | null;
        readonly hostItemId: string | null;
        readonly hostSurfaceName: string | null;
    }
    | {
        readonly ok: false;
        readonly reason: string;
        readonly blockerKind: "support" | "structure" | "aperture" | "furnishing";
        readonly blockerId?: string;
        readonly clearanceConflict?: boolean;
    };

function aabbsDisjoint(a: AABB3, b: AABB3, pad = 1e-4): boolean {
    return (
        a.max[0] < b.min[0] - pad ||
        a.min[0] > b.max[0] + pad ||
        a.max[1] < b.min[1] - pad ||
        a.min[1] > b.max[1] + pad ||
        a.max[2] < b.min[2] - pad ||
        a.min[2] > b.max[2] + pad
    );
}

function anyBoxOverlaps(aList: readonly WorldOBB[], bList: readonly WorldOBB[]): boolean {
    for (const a of aList) {
        for (const b of bList) {
            if (obbsOverlap3D(a, b)) return true;
        }
    }
    return false;
}

function anyBoxOverlapsStructural(boxes: readonly WorldOBB[], s: StructuralSolid): boolean {
    if (s.kind === "obb") {
        for (const b of boxes) {
            if (obbsOverlap3D(b, s.obb)) return true;
        }
        return false;
    }
    for (const b of boxes) {
        if (obbOverlapsConvexPrism3D(b, s.prism)) return true;
    }
    return false;
}

function chooseInwardSwingSign(rooms: readonly BuildingRoom[], apPose: PiecePose, sc: ResolvedC12Scale): 1 | -1 {
    const pf = poseToFloat(apPose, sc);
    const probeDist = 0.22 * sc.moduleMeters;
    const fwdX = Math.sin(pf.yaw);
    const fwdZ = Math.cos(pf.yaw);
    const probePlus: [number, number] = [pf.position[0] + fwdX * probeDist, pf.position[2] + fwdZ * probeDist];
    const probeMinus: [number, number] = [pf.position[0] - fwdX * probeDist, pf.position[2] - fwdZ * probeDist];

    let plusInside = false;
    let minusInside = false;
    const yTol = 0.1 * sc.moduleMeters;
    for (const r of rooms) {
        if (Math.abs(r.floorY - pf.position[1]) > yTol) continue;
        for (const c of r.cells) {
            if (pointInPolygon2D(probePlus[0], probePlus[1], c.polygonXZ)) plusInside = true;
            if (pointInPolygon2D(probeMinus[0], probeMinus[1], c.polygonXZ)) minusInside = true;
        }
    }
    if (plusInside && !minusInside) return 1;
    if (minusInside && !plusInside) return -1;
    return 1;
}

function measureDropBelowHatch(rooms: readonly BuildingRoom[], pos: Vec3Tuple, defaultDrop: number): number {
    let bestDrop = defaultDrop;
    for (const r of rooms) {
        const dy = pos[1] - r.floorY;
        if (!(dy > 0.1) || dy >= bestDrop) continue;
        if (r.cells.some((c) => pointInPolygon2D(pos[0], pos[2], c.polygonXZ) || pointToPolyEdgeDist2D(pos[0], pos[2], c.polygonXZ) <= 1e-2)) {
            bestDrop = dy;
        }
    }
    return bestDrop;
}

export function createBuildingInterior<ItemId extends string = string>(
    index: PlacementIndex,
    initialApertures: readonly PlacedAperture[] = [],
    scale?: C12Scale,
): BuildingInterior<ItemId> {
    const sc = resolveC12Scale(scale);
    const rooms = extractBuildingRooms(index, sc);
    const conditionalPieces = resolveConditionalPieces(index);
    const structuralBoxes: { pieceId: string; obb: WorldOBB }[] = [];
    const structuralSolids: StructuralSolid[] = [];

    const pushSolids = (piece: PlacedPiece | ConditionalPiece) => {
        for (const s of structuralPieceSolids(piece, sc)) {
            structuralSolids.push(s);
            if (s.kind === "obb") {
                structuralBoxes.push({ pieceId: s.pieceId, obb: s.obb });
            }
        }
    };

    for (const piece of index.pieces) {
        if (isStructuralPieceKind(piece.kind)) {
            pushSolids(piece);
        }
    }
    for (const cond of conditionalPieces) {
        pushSolids(cond);
    }

    const interior: BuildingInterior<ItemId> = {
        index,
        scale: sc,
        rooms,
        conditionalPieces,
        structuralBoxes,
        structuralSolids,
        apertures: new Map(),
        furnishings: new Map(),
    };

    for (const piece of index.pieces) {
        if (isAperturePieceKind(piece.kind)) {
            mountAperture(interior, { id: piece.id, kind: piece.kind, pose: piece.pose });
        }
    }
    for (const ap of initialApertures) {
        mountAperture(interior, ap);
    }

    return interior;
}

export function mountAperture<ItemId extends string = string>(
    interior: BuildingInterior<ItemId>,
    aperture: Pick<PlacedAperture, "id" | "kind" | "pose"> & { framePieceId?: string },
    options: { swingSign?: 1 | -1; spec?: PlaceableVolumeSpec } = {},
): { ok: true; aperture: InteriorAperture } | { ok: false; reason: string } {
    if (interior.apertures.has(aperture.id)) {
        return { ok: false, reason: `Duplicate aperture id "${aperture.id}"` };
    }
    const pf = poseToFloat(aperture.pose, interior.scale);
    const pose: RigidPose3 = { position: pf.position, quaternion: pf.quaternion };
    const preferredSwing = options.swingSign ?? chooseInwardSwingSign(interior.rooms, aperture.pose, interior.scale);
    const dropHeight = aperture.kind === "LadderHatch" || aperture.kind === "LadderHatchTriangle"
        ? measureDropBelowHatch(interior.rooms, pf.position, interior.scale.moduleMeters)
        : undefined;
    const candidateSwings: readonly (1 | -1)[] =
        options.swingSign !== undefined || options.spec !== undefined
            ? [preferredSwing]
            : [preferredSwing, (preferredSwing === 1 ? -1 : 1) as 1 | -1];

    let swingSign: 1 | -1 = preferredSwing;
    let spec: PlaceableVolumeSpec = options.spec ?? apertureVolumeSpec(aperture.kind, swingSign, interior.scale, dropHeight);
    let check = canPlaceFurnishing(interior, spec, pose, { requireSupport: false });
    if (!check.ok && candidateSwings.length > 1) {
        const altSwing = candidateSwings[1]!;
        const altSpec = apertureVolumeSpec(aperture.kind, altSwing, interior.scale, dropHeight);
        const altCheck = canPlaceFurnishing(interior, altSpec, pose, { requireSupport: false });
        if (altCheck.ok) {
            swingSign = altSwing;
            spec = altSpec;
            check = altCheck;
        }
    }
    if (!check.ok) {
        return { ok: false, reason: check.reason };
    }

    const entity: InteriorAperture = {
        id: aperture.id,
        kind: aperture.kind,
        framePieceId: aperture.framePieceId,
        c12Pose: aperture.pose,
        pose,
        swingSign,
        spec,
        volume: check.volume,
    };
    interior.apertures.set(entity.id, entity);
    return { ok: true, aperture: entity };
}

/** Replace one insert at its existing socket. Keep shell-only indexes shell-only.
 * Commit only after checking socket compatibility and the new clearance volume.
 * A renderer can replace the insert GLB on success without rebuilding its frame. */
export function replaceAperture<ItemId extends string>(
    interior: BuildingInterior<ItemId>,
    id: string,
    kind: AperturePieceKind,
    options: { swingSign?: 1 | -1; spec?: PlaceableVolumeSpec } = {},
): ReturnType<typeof mountAperture> {
    const old = interior.apertures.get(id);
    if (!old) return { ok: false, reason: "Unknown aperture id" };
    if (!isAperturePieceKind(kind)) return { ok: false, reason: "Expected an aperture kind" };
    const indexed = interior.index.pieces.find(p => p.id === id);
    if (indexed && indexed.kind !== old.kind) return { ok: false, reason: "Aperture id conflicts with indexed piece" };
    const index = createPlacementIndex(interior.index.pieces.filter(p => p.id !== id));
    const piece = { id, kind, pose: old.c12Pose };
    const placement = placePiece(index, piece);
    if (!placement.ok) return { ok: false, reason: placement.reason };
    const apertures = new Map(interior.apertures);
    apertures.delete(id);
    const result = mountAperture(
        { ...interior, index, apertures },
        { ...piece, framePieceId: old.framePieceId },
        options,
    );
    if (!result.ok) return result;
    if (indexed) Object.assign(interior.index, index);
    interior.apertures.set(id, result.aperture);
    return result;
}

function itemBaseFootprintXZ(spec: PlaceableVolumeSpec): {
    halfW: number;
    halfD: number;
    centerX: number;
    centerZ: number;
    minY: number;
} {
    const rest = transformVolumeSpec(spec, { position: [0, 0, 0], quaternion: [0, 0, 0, 1] }).solidAABB;
    if (!Number.isFinite(rest.min[0])) {
        return { halfW: 0.02, halfD: 0.02, centerX: 0, centerZ: 0, minY: 0 };
    }
    return {
        halfW: Math.max(0.02, (rest.max[0] - rest.min[0]) * 0.5),
        halfD: Math.max(0.02, (rest.max[2] - rest.min[2]) * 0.5),
        centerX: (rest.min[0] + rest.max[0]) * 0.5,
        centerZ: (rest.min[2] + rest.max[2]) * 0.5,
        minY: rest.min[1],
    };
}

/**
 * Unified pure-geometry placement query:
 * 1. Verifies full base support (4 corners, 4 edge midpoints, and center — zero overhang shrink,
 *    zero stairwell-bridging blindspots) on an interior floor cell or a host object's `MountSurface`.
 * 2. Tests asymmetric `{ solid, clearance }` 3D OBB + exact convex-prism SAT:
 *    - `candidate.solid` and `candidate.clearance` must clear all static & conditional C12 structural solids.
 *    - Against every mounted aperture and placed interior object `other`:
 *      - `candidate.solid` vs `other.solid` (resting solids never overlap),
 *      - `candidate.clearance` vs `other.solid` (candidate's swept envelope clears resting neighbors),
 *      - `candidate.solid` vs `other.clearance` (candidate's resting solid never obstructs a neighbor's swept envelope).
 *      (`candidate.clearance` vs `other.clearance` may share empty space for independent operation.)
 */
export function canPlaceFurnishing<ItemId extends string = string>(
    interior: BuildingInterior<ItemId>,
    spec: PlaceableVolumeSpec,
    pose: RigidPose3,
    options: CanPlaceFurnishingOptions = {},
): CanPlaceFurnishingResult {
    const volume = transformVolumeSpec(spec, pose);
    const requireSupport = options.requireSupport ?? true;

    let roomId: string | null = null;
    let hostItemId: string | null = options.hostItemId ?? null;
    let hostSurfaceName: string | null = options.hostSurfaceName ?? null;

    if (requireSupport) {
        const base = itemBaseFootprintXZ(spec);
        const yBotLocal = base.minY;
        const epsShrink = 1e-3;
        const hw = Math.max(0, base.halfW - epsShrink);
        const hd = Math.max(0, base.halfD - epsShrink);
        const baseSamplesLocal: Vec3Tuple[] = [
            [base.centerX - hw, yBotLocal, base.centerZ - hd],
            [base.centerX + hw, yBotLocal, base.centerZ - hd],
            [base.centerX + hw, yBotLocal, base.centerZ + hd],
            [base.centerX - hw, yBotLocal, base.centerZ + hd],
            [base.centerX, yBotLocal, base.centerZ - hd],
            [base.centerX, yBotLocal, base.centerZ + hd],
            [base.centerX - hw, yBotLocal, base.centerZ],
            [base.centerX + hw, yBotLocal, base.centerZ],
            [base.centerX, yBotLocal, base.centerZ],
        ];
        const baseSamplesWorld = baseSamplesLocal.map((pt) => composeRigid(pose, { position: pt, quaternion: [0, 0, 0, 1] }).position);
        const bottomWorldY = Number.isFinite(volume.solidAABB.min[1]) ? volume.solidAABB.min[1] : pose.position[1];

        let supported = false;

        const candidateHosts = hostItemId
            ? ([interior.furnishings.get(hostItemId)].filter(Boolean) as PlacedFurnishing<ItemId>[])
            : Array.from(interior.furnishings.values());

        for (const host of candidateHosts) {
            if (host.id === options.ignoreItemId) continue;
            for (const surf of host.spec.surfaces ?? []) {
                if (hostSurfaceName && surf.name !== hostSurfaceName) continue;
                const hq = quatNormalize(host.pose.quaternion);
                const invHostQ: QuatTuple = [-hq[0], -hq[1], -hq[2], hq[3]];
                const halfSW = surf.sizeXZ[0] * 0.5 + 1e-3;
                const halfSD = surf.sizeXZ[1] * 0.5 + 1e-3;
                const scx = surf.centerXZ?.[0] ?? 0;
                const scz = surf.centerXZ?.[1] ?? 0;

                const fitsOnSurface = baseSamplesWorld.every((wp) => {
                    const rel = quatRotateVec(invHostQ, [
                        wp[0] - host.pose.position[0],
                        wp[1] - host.pose.position[1],
                        wp[2] - host.pose.position[2],
                    ]);
                    return (
                        Math.abs(rel[1] - surf.y) <= 1.5e-3 &&
                        Math.abs(rel[0] - scx) <= halfSW &&
                        Math.abs(rel[2] - scz) <= halfSD
                    );
                });

                if (fitsOnSurface) {
                    supported = true;
                    hostItemId = host.id;
                    hostSurfaceName = surf.name;
                    roomId = host.roomId;
                    break;
                }
            }
            if (supported) break;
        }

        if (!supported && !options.hostItemId) {
            for (const room of interior.rooms) {
                if (Math.abs(bottomWorldY - room.floorY) > 1.5e-3) continue;
                const allSamplesOnRoomFloor = baseSamplesWorld.every((wp) =>
                    room.cells.some(
                        (c) =>
                            pointInPolygon2D(wp[0], wp[2], c.polygonXZ) ||
                            pointToPolyEdgeDist2D(wp[0], wp[2], c.polygonXZ) <= 1e-3,
                    ),
                );
                if (allSamplesOnRoomFloor) {
                    supported = true;
                    roomId = room.roomId;
                    break;
                }
            }
        }

        if (!supported) {
            return {
                ok: false,
                reason: `Item "${spec.id}" lacks floor or mount-surface support at y = ${bottomWorldY.toFixed(3)} m`,
                blockerKind: "support",
            };
        }
    }

    // 1. Both solid AND operable clearance must clear all static & conditional C12 structural solids
    for (const sEntry of interior.structuralSolids) {
        if (aabbsDisjoint(volume.totalAABB, sEntry.aabb)) continue;
        if (!aabbsDisjoint(volume.solidAABB, sEntry.aabb) && anyBoxOverlapsStructural(volume.solidBoxes, sEntry)) {
            return {
                ok: false,
                reason: `Item "${spec.id}" solid body collides with structure "${sEntry.pieceId}"`,
                blockerKind: "structure",
                blockerId: sEntry.pieceId,
                clearanceConflict: false,
            };
        }
        if (anyBoxOverlapsStructural(volume.clearanceBoxes, sEntry)) {
            return {
                ok: false,
                reason: `Item "${spec.id}" operable clearance collides with structure "${sEntry.pieceId}"`,
                blockerKind: "structure",
                blockerId: sEntry.pieceId,
                clearanceConflict: true,
            };
        }
    }

    // 2. Asymmetric check against separate operable apertures (doors, hatches, shutters)
    for (const ap of interior.apertures.values()) {
        if (ap.id === options.ignoreItemId) continue;
        if (aabbsDisjoint(volume.totalAABB, ap.volume.totalAABB)) continue;

        if (anyBoxOverlaps(volume.solidBoxes, ap.volume.solidBoxes)) {
            return {
                ok: false,
                reason: `Item "${spec.id}" collides with closed aperture "${ap.id}" (${ap.kind})`,
                blockerKind: "aperture",
                blockerId: ap.id,
                clearanceConflict: false,
            };
        }
        if (
            anyBoxOverlaps(volume.solidBoxes, ap.volume.clearanceBoxes) ||
            anyBoxOverlaps(volume.clearanceBoxes, ap.volume.solidBoxes)
        ) {
            return {
                ok: false,
                reason: `Item "${spec.id}" blocks operable clearance of aperture "${ap.id}" (${ap.kind})`,
                blockerKind: "aperture",
                blockerId: ap.id,
                clearanceConflict: true,
            };
        }
    }

    // 3. Asymmetric check against all placed interior objects
    for (const other of interior.furnishings.values()) {
        if (other.id === options.ignoreItemId) continue;
        if (aabbsDisjoint(volume.totalAABB, other.volume.totalAABB)) continue;

        if (anyBoxOverlaps(volume.solidBoxes, other.volume.solidBoxes)) {
            return {
                ok: false,
                reason: `Item "${spec.id}" solid body overlaps furnishing "${other.id}"`,
                blockerKind: "furnishing",
                blockerId: other.id,
                clearanceConflict: false,
            };
        }
        if (
            anyBoxOverlaps(volume.clearanceBoxes, other.volume.solidBoxes) ||
            anyBoxOverlaps(volume.solidBoxes, other.volume.clearanceBoxes)
        ) {
            return {
                ok: false,
                reason: `Item "${spec.id}" operable clearance collides with furnishing "${other.id}"`,
                blockerKind: "furnishing",
                blockerId: other.id,
                clearanceConflict: true,
            };
        }
    }

    return {
        ok: true,
        volume,
        roomId,
        hostItemId,
        hostSurfaceName,
    };
}

export function placeFurnishing<ItemId extends string = string>(
    interior: BuildingInterior<ItemId>,
    id: string,
    item: ItemId,
    spec: PlaceableVolumeSpec,
    pose: RigidPose3,
    options: CanPlaceFurnishingOptions = {},
): { readonly ok: true; readonly furnishing: PlacedFurnishing<ItemId> } | Extract<CanPlaceFurnishingResult, { readonly ok: false }> {
    if (interior.furnishings.has(id) || interior.apertures.has(id)) {
        return {
            ok: false,
            reason: `Duplicate interior entity id "${id}"`,
            blockerKind: "furnishing",
            blockerId: id,
        };
    }
    const check = canPlaceFurnishing(interior, spec, pose, options);
    if (!check.ok) return check;

    const placed: PlacedFurnishing<ItemId> = {
        id,
        item,
        roomId: check.roomId,
        hostItemId: check.hostItemId,
        hostSurfaceName: check.hostSurfaceName,
        pose,
        spec,
        volume: check.volume,
    };
    interior.furnishings.set(id, placed);
    return { ok: true, furnishing: placed };
}

// ---------------------------------------------------------------------------
// Schema-Driven Procedural Auto-Furnisher (Calls `canPlaceFurnishing` Directly)
// ---------------------------------------------------------------------------

export interface RoomFurnishRule<ItemId extends string = string> {
    readonly item: ItemId;
    readonly count?: readonly [min: number, max: number];
    readonly anchor?: "floor" | "wall" | "window" | "corner" | "center" | "surface";
    readonly hostItems?: readonly ItemId[];
    readonly probability?: number;
}

export interface FurnishingSchema<
    RoomZoneId extends string = string,
    ItemId extends string = string,
> {
    readonly seed: number;
    readonly roomZones: readonly RoomZoneRule<RoomZoneId>[];
    readonly catalog: Readonly<Record<ItemId, PlaceableVolumeSpec>>;
    readonly loadouts: Partial<Record<RoomZoneId, readonly RoomFurnishRule<ItemId>[]>>;
}

export interface FurnishBuildingResult<
    RoomZoneId extends string = string,
    ItemId extends string = string,
> {
    readonly zonedRooms: readonly ZonedBuildingRoom<RoomZoneId>[];
    readonly placed: readonly PlacedFurnishing<ItemId>[];
    readonly rejectedAttempts: number;
}

function shuffleInPlace<T>(arr: T[], rng: () => number): void {
    for (let i = arr.length - 1; i > 0; i--) {
        const j = Math.floor(rng() * (i + 1));
        const tmp = arr[i]!;
        arr[i] = arr[j]!;
        arr[j] = tmp;
    }
}

/** Build a world yaw-aligned pose such that the item's resting base center `(centerX, minY, centerZ)` lands at `(wx, floorY, wz)`. */
function poseForBaseCenter(
    wx: number,
    floorY: number,
    wz: number,
    yawRad: number,
    base: { centerX: number; centerZ: number; minY: number },
): RigidPose3 {
    const c = Math.cos(yawRad);
    const s = Math.sin(yawRad);
    const offX = base.centerX * c + base.centerZ * s;
    const offZ = -base.centerX * s + base.centerZ * c;
    return poseFromYaw([wx - offX, floorY - base.minY, wz - offZ], yawRad);
}

export function furnishBuilding<
    RoomZoneId extends string = string,
    ItemId extends string = string,
>(
    interior: BuildingInterior<ItemId>,
    schema: FurnishingSchema<RoomZoneId, ItemId>,
): FurnishBuildingResult<RoomZoneId, ItemId> {
    const zonedRooms = zoneBuildingRooms(interior.rooms, schema.roomZones, schema.seed);
    const rng = createRng(deriveSeed(schema.seed, "auto-furnish"));
    const placed: PlacedFurnishing<ItemId>[] = [];
    let rejectedAttempts = 0;
    let seq = interior.furnishings.size;

    for (const room of zonedRooms) {
        const rules = schema.loadouts[room.zone] ?? [];
        for (const rule of rules) {
            const prob = rule.probability ?? 1;
            if (prob <= 0 || (prob < 1 && rng() > prob)) continue;
            const spec = schema.catalog[rule.item];
            if (!spec) continue;

            const [cMin, cMax] = rule.count ?? [1, 1];
            const targetCount = Math.max(0, Math.floor(cMin + rng() * (cMax - cMin + 1)));
            if (targetCount === 0) continue;

            const anchor = rule.anchor ?? spec.preferredAnchor ?? "wall";
            const base = itemBaseFootprintXZ(spec);
            const wallGap = spec.wallClearance ?? 0.04;

            for (let n = 0; n < targetCount; n++) {
                interface Candidate {
                    pose: RigidPose3;
                    hostItemId?: string;
                    hostSurfaceName?: string;
                }
                const candidates: Candidate[] = [];

                if (anchor === "surface") {
                    const roomHosts = Array.from(interior.furnishings.values()).filter(
                        (f) =>
                            f.roomId === room.roomId &&
                            (!rule.hostItems || rule.hostItems.includes(f.item)) &&
                            (f.spec.surfaces?.length ?? 0) > 0,
                    );
                    for (const host of roomHosts) {
                        for (const surf of host.spec.surfaces ?? []) {
                            const slackW = surf.sizeXZ[0] * 0.5 - base.halfW;
                            const slackD = surf.sizeXZ[1] * 0.5 - base.halfD;
                            if (slackW < -1e-3 || slackD < -1e-3) continue;
                            const offsetsX = slackW > 0.12 ? [0, -slackW * 0.6, slackW * 0.6] : [0];
                            const offsetsZ = slackD > 0.12 ? [0, -slackD * 0.5, slackD * 0.5] : [0];
                            for (const ox of offsetsX) {
                                for (const oz of offsetsZ) {
                                    const localPos: Vec3Tuple = [
                                        (surf.centerXZ?.[0] ?? 0) + ox - base.centerX,
                                        surf.y - base.minY,
                                        (surf.centerXZ?.[1] ?? 0) + oz - base.centerZ,
                                    ];
                                    candidates.push({
                                        pose: composeRigid(host.pose, { position: localPos, quaternion: [0, 0, 0, 1] }),
                                        hostItemId: host.id,
                                        hostSurfaceName: surf.name,
                                    });
                                }
                            }
                        }
                    }
                } else {
                    for (const cell of room.cells) {
                        if (cell.hasStairs) continue;
                        if (anchor === "center" || anchor === "floor") {
                            for (const k of [0, 1, 2, 3]) {
                                const yaw = yawToFloat(cell.pose.yaw) + (k * Math.PI) / 2;
                                candidates.push({
                                    pose: poseForBaseCenter(cell.center[0], room.floorY, cell.center[2], yaw, base),
                                });
                            }
                            if (anchor === "center") continue;
                        }

                        const isTri = isTriFloorCell(cell.kind);
                        const wallThick = interior.scale.moduleMeters * WALL_THICK_RATIO;
                        const pushIn = wallThick * 0.5 + wallGap + base.halfD;
                        // At a 60-deg triangle corner, moving inward by (pushIn + halfD) narrows usable width by 1/tan(60) = 1/sqrt(3) per side.
                        const cornerTrim = isTri
                            ? (pushIn + base.halfD) / SQRT3 + wallThick / SQRT3
                            : wallThick * 0.5;
                        const maxSlide = Math.max(
                            0,
                            interior.scale.moduleMeters * 0.5 - base.halfW - cornerTrim - 0.04 * interior.scale.moduleMeters,
                        );

                        for (const edge of cell.edges) {
                            if (anchor === "window" && edge.edgeKind !== "window") continue;
                            if ((anchor === "wall" || anchor === "corner" || anchor === "floor") && edge.edgeKind !== "solid" && edge.edgeKind !== "window") {
                                continue;
                            }
                            const tx = edge.inwardNormal[2];
                            const tz = -edge.inwardNormal[0];
                            const lateralSlides = anchor === "corner"
                                ? (maxSlide > 1e-6 ? [-maxSlide, maxSlide] : [0])
                                : maxSlide > 0.25
                                    ? [0, -maxSlide * 0.55, maxSlide * 0.55, -maxSlide * 0.9, maxSlide * 0.9]
                                    : [0];

                            for (const lat of lateralSlides) {
                                const wx = edge.midpoint[0] + edge.inwardNormal[0] * pushIn + tx * lat;
                                const wz = edge.midpoint[2] + edge.inwardNormal[2] * pushIn + tz * lat;
                                candidates.push({
                                    pose: poseForBaseCenter(wx, room.floorY, wz, edge.inwardYawRad, base),
                                });
                            }
                        }
                    }
                }

                shuffleInPlace(candidates, rng);

                while (interior.furnishings.has(`furn:${rule.item}:${seq}`) || interior.apertures.has(`furn:${rule.item}:${seq}`)) seq++;
                const id = `furn:${rule.item}:${seq}`;
                for (const cand of candidates) {
                    const res = placeFurnishing(interior, id, rule.item, spec, cand.pose, {
                        hostItemId: cand.hostItemId,
                        hostSurfaceName: cand.hostSurfaceName,
                    });
                    if (res.ok) {
                        seq++;
                        placed.push(res.furnishing);
                        break;
                    } else {
                        rejectedAttempts++;
                    }
                }
            }
        }
    }

    return {
        zonedRooms,
        placed,
        rejectedAttempts,
    };
}

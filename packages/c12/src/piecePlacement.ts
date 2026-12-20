/**
 * 2D exact overlap and structural placement validation for C12 pieces.
 */
import { type Exact, ROOT3, ZERO, abs, add, cmp, half, max, min, mul, neg, sub } from "./scalar.js";
import { type ExactVec3, type Yaw, mApply, rotY, vAdd, vSub, vec, wrapYaw, yawCos, yawSin } from "./rotation.js";
import { steps } from "./transform.js";
import { indexPiece, nearbyCells } from "./spatial.js";
import {
    type PieceKind,
    type PiecePose,
    type PlacedPiece,
    HALF_STOREY,
    PIECE_KINDS,
    SIDE,
    STOREY,
    TRI_CORNER_YAWS,
    TRI_EDGE_YAWS,
    edgePieceHeight,
    worldSockets,
} from "./pieces.js";

const HALF_SIDE = half(SIDE);
const NEG_HALF_SIDE = neg(HALF_SIDE);
const SLAB_CLEARANCE: Exact = steps(2); // 0.50 m minimum vertical clearance between overlapping slabs
const MAX_SPAN = steps(17); // 4.25 m bounds the square diagonal.

const SQ_CORNERS: ExactVec3[] = [
    vec(NEG_HALF_SIDE, ZERO, NEG_HALF_SIDE), vec(HALF_SIDE, ZERO, NEG_HALF_SIDE),
    vec(HALF_SIDE, ZERO, HALF_SIDE), vec(NEG_HALF_SIDE, ZERO, HALF_SIDE),
];
const TRI_CORNERS: ExactVec3[] = TRI_CORNER_YAWS.map((y) => mApply(rotY(y), vec(ZERO, ZERO, ROOT3)));

const exactScalarKey = (s: Exact): string => `${s.a}/${s.b}/${s.k}`;
const exactVecKey = (v: ExactVec3): string => `${exactScalarKey(v.x)}|${exactScalarKey(v.y)}|${exactScalarKey(v.z)}`;

const isTriangleSlab = (k: PieceKind): boolean =>
    k === "FoundationTriangle" || k === "FloorTriangle" || k === "FloorTriangleFrame" || k === "RoofTriangle";
const isGroundPad = (k: PieceKind): boolean =>
    k === "FoundationSquare" || k === "FoundationTriangle" || k === "Street";
const isUpperSlab = (k: PieceKind): boolean =>
    k === "Floor" || k === "FloorTriangle" || k === "FloorFrame" || k === "FloorTriangleFrame" ||
    k === "Roof" || k === "RoofTriangle" || k === "RoofSlope";
const isSlab = (k: PieceKind): boolean => isGroundPad(k) || isUpperSlab(k);
const isRoofSlab = (k: PieceKind): boolean => k === "Roof" || k === "RoofTriangle" || k === "RoofSlope";
const isFloorBaseSlab = (k: PieceKind): boolean =>
    k === "FoundationSquare" || k === "FoundationTriangle" ||
    k === "Floor" || k === "FloorTriangle" || k === "FloorFrame" || k === "FloorTriangleFrame";

const isStructuralEdgePiece = (k: PieceKind): boolean =>
    k === "Wall" || k === "HalfWall" || k === "LowWall" ||
    k === "Doorway" || k === "WindowWall" || k === "WallFrame" || k === "RoofGable";
const isLoadBearingEdgePiece = (k: PieceKind): boolean =>
    k === "Wall" || k === "HalfWall" || k === "Doorway" || k === "WindowWall" || k === "WallFrame";
const isEdgeInsertPiece = (k: PieceKind): boolean =>
    k === "DoorLeaf" || k === "WindowLeaf" || k === "DoubleDoor" || k === "GarageDoor";

export function canonicalEdgeKey(mid: ExactVec3, yaw: Yaw): string {
    const y = wrapYaw(yaw);
    const canonYaw = Math.min(y, wrapYaw(y + 6));
    return `${exactVecKey(mid)}@${canonYaw}`;
}

function canonicalEdgeXZKey(mid: ExactVec3, yaw: Yaw): string {
    const y = wrapYaw(yaw);
    const canonYaw = Math.min(y, wrapYaw(y + 6));
    return `${exactScalarKey(mid.x)}|${exactScalarKey(mid.z)}@${canonYaw}`;
}

function slabPeerGroup(k: PieceKind): string {
    if (k === "Floor" || k === "FloorFrame") return "SqFloor";
    if (k === "FloorTriangle" || k === "FloorTriangleFrame") return "TriFloor";
    if (k === "Roof" || k === "RoofSlope") return "SqRoof";
    return k;
}

/** Exact contact points delimit the component to revisit. Placement rules decide support. */
function contacts({ kind, pose }: PlacedPiece) {
    const up = vec(ZERO, STOREY, ZERO);
    const halfUp = vec(ZERO, HALF_STOREY, ZERO);
    if (isStructuralEdgePiece(kind) || isEdgeInsertPiece(kind)) {
        const keys = [canonicalEdgeKey(pose.pos, pose.yaw)];
        if (isLoadBearingEdgePiece(kind)) {
            const h = edgePieceHeight(kind);
            keys.push(canonicalEdgeKey(vAdd(pose.pos, vec(ZERO, h, ZERO)), pose.yaw));
        }
        return keys;
    }
    if (kind === "LadderHatch" || kind === "LadderHatchTriangle") {
        return [exactVecKey(pose.pos)];
    }
    if (kind === "Street") return [];
    const keys = [exactVecKey(pose.pos)];
    const template = isTriangleSlab(kind) ? "FoundationTriangle" : "FoundationSquare";
    for (const s of worldSockets(template, pose)) {
        if (s.kind === "edge") keys.push(canonicalEdgeKey(s.mid, s.yaw));
        if (s.kind === "top" && !isRoofSlab(kind)) {
            keys.push(exactVecKey(s.mid));
            keys.push(exactVecKey(vAdd(pose.pos, halfUp)));
            if (kind === "Stairs") keys.push(exactVecKey(vAdd(s.mid, up)));
        }
    }
    return keys;
}

export function connectedPieces(index: PlacementIndex, start: PlacedPiece) {
    const connected = new Set([start]);
    const visited = new Set<PlacedPiece[]>();
    const byContact = new Map<string, PlacedPiece[]>();
    for (const piece of connected) {
        for (const cell of nearbyCells(index.cells, piece.pose.pos)) {
            if (visited.has(cell)) continue;
            visited.add(cell);
            for (const neighbor of cell) for (const key of contacts(neighbor)) {
                const group = byContact.get(key);
                if (group) group.push(neighbor);
                else byContact.set(key, [neighbor]);
            }
        }
        for (const key of contacts(piece))
            for (const other of byContact.get(key) ?? []) connected.add(other);
    }
    return connected;
}

function projectRange(verts: ExactVec3[], axis: Yaw): [Exact, Exact] {
    const nx = yawSin(axis);
    const nz = yawCos(axis);
    let lo = add(mul(verts[0].x, nx), mul(verts[0].z, nz));
    let hi = lo;
    for (let i = 1; i < verts.length; i++) {
        const d = add(mul(verts[i].x, nx), mul(verts[i].z, nz));
        lo = min(lo, d);
        hi = max(hi, d);
    }
    return [lo, hi];
}

export function slabsOverlap2D(aKind: PieceKind, aPose: PiecePose, bKind: PieceKind, bPose: PiecePose): boolean {
    if (cmp(abs(sub(aPose.pos.x, bPose.pos.x)), MAX_SPAN) >= 0 ||
        cmp(abs(sub(aPose.pos.z, bPose.pos.z)), MAX_SPAN) >= 0) return false;
    const aTri = isTriangleSlab(aKind);
    const bTri = isTriangleSlab(bKind);
    const rotA = rotY(aPose.yaw);
    const rotB = rotY(bPose.yaw);
    const vertsA = (aTri ? TRI_CORNERS : SQ_CORNERS).map((c) => vAdd(aPose.pos, mApply(rotA, c)));
    const vertsB = (bTri ? TRI_CORNERS : SQ_CORNERS).map((c) => vAdd(bPose.pos, mApply(rotB, c)));
    const axesA = (aTri ? TRI_EDGE_YAWS : [0, 3]).map((a) => wrapYaw(aPose.yaw + a));
    const axesB = (bTri ? TRI_EDGE_YAWS : [0, 3]).map((a) => wrapYaw(bPose.yaw + a));
    for (const axis of [...axesA, ...axesB]) {
        const [aLo, aHi] = projectRange(vertsA, axis);
        const [bLo, bHi] = projectRange(vertsB, axis);
        if (cmp(max(aLo, bLo), min(aHi, bHi)) >= 0)
            return false;
    }
    return true;
}

export interface IndexedSlabEntry {
    readonly kind: PieceKind;
    readonly pose: PiecePose;
    readonly groundPad: boolean;
}

export interface EdgeVerticalSpan {
    readonly y0: Exact;
    readonly y1: Exact;
    readonly kind: PieceKind;
}

/**
 * Incremental exact C12 occupancy index for interactive cursor snapping
 * and authoritative room placement validation.
 */
export interface PlacementIndex {
    readonly pieces: PlacedPiece[];
    readonly ids: Set<string>;
    readonly slabs: IndexedSlabEntry[];
    readonly cells: Map<string, PlacedPiece[]>;
    readonly slabEdgeKeys: Set<string>;
    readonly wallEdgeKeys: Set<string>;
    readonly wallTopEdgeKeys: Set<string>;
    readonly edgePieceKindByKey: Map<string, PieceKind>;
    readonly edgeSpansByXZ: Map<string, EdgeVerticalSpan[]>;
    readonly doorwayEdgeKeys: Set<string>;
    readonly doorLeafEdgeKeys: Set<string>;
    readonly windowWallEdgeKeys: Set<string>;
    readonly windowLeafEdgeKeys: Set<string>;
    readonly wallFrameEdgeKeys: Set<string>;
    readonly frameInsertByEdgeKey: Map<string, PieceKind>;
    readonly baseEdgeKeys: Set<string>;
    readonly slabEdgesByKind: Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>;
    readonly triTopBases: Map<string, PlacedPiece>;
    readonly sqTopBases: Map<string, PlacedPiece>;
    readonly triHalfTopBases: Map<string, PlacedPiece>;
    readonly sqHalfTopBases: Map<string, PlacedPiece>;
    readonly sqFrameByPos: Map<string, PlacedPiece>;
    readonly triFrameByPos: Map<string, PlacedPiece>;
    readonly hatchByPos: Map<string, PieceKind>;
    readonly sqCellBases: Map<string, PlacedPiece>;
    readonly stairByPos: Map<string, PlacedPiece>;
    readonly solidFloorOrRoofKeys: Set<string>;
}

/** Indexes a single placed piece into `index` in O(1) exact cyclotomic key operations. */
export function addPieceToPlacementIndex(index: PlacementIndex, p: PlacedPiece): void {
    if (index.ids.has(p.id)) throw new RangeError(`Duplicate piece id: ${p.id}`);
    const pPose: PiecePose = { pos: p.pose.pos, yaw: wrapYaw(p.pose.yaw) };
    const normalized: PlacedPiece = { ...p, pose: pPose };
    index.pieces.push(normalized);
    index.ids.add(p.id);
    indexPiece(index.cells, normalized);

    if (isSlab(p.kind)) {
        index.slabs.push({ kind: p.kind, pose: pPose, groundPad: isGroundPad(p.kind) });
    }
    if (isStructuralEdgePiece(p.kind)) {
        const edgeKey = canonicalEdgeKey(pPose.pos, pPose.yaw);
        const xzKey = canonicalEdgeXZKey(pPose.pos, pPose.yaw);
        const h = edgePieceHeight(p.kind);
        let spans = index.edgeSpansByXZ.get(xzKey);
        if (!spans) {
            spans = [];
            index.edgeSpansByXZ.set(xzKey, spans);
        }
        spans.push({ y0: pPose.pos.y, y1: add(pPose.pos.y, h), kind: p.kind });

        if (!index.edgePieceKindByKey.has(edgeKey)) {
            index.edgePieceKindByKey.set(edgeKey, p.kind);
        }
        if (isLoadBearingEdgePiece(p.kind)) {
            index.wallEdgeKeys.add(edgeKey);
            const topPos = vAdd(pPose.pos, vec(ZERO, h, ZERO));
            index.wallTopEdgeKeys.add(canonicalEdgeKey(topPos, pPose.yaw));
        }
        if (p.kind === "Doorway") index.doorwayEdgeKeys.add(edgeKey);
        else if (p.kind === "WindowWall") index.windowWallEdgeKeys.add(edgeKey);
        else if (p.kind === "WallFrame") index.wallFrameEdgeKeys.add(edgeKey);
    } else if (p.kind === "DoorLeaf") {
        index.doorLeafEdgeKeys.add(canonicalEdgeKey(pPose.pos, pPose.yaw));
    } else if (p.kind === "WindowLeaf") {
        index.windowLeafEdgeKeys.add(canonicalEdgeKey(pPose.pos, pPose.yaw));
    } else if (p.kind === "DoubleDoor" || p.kind === "GarageDoor") {
        index.frameInsertByEdgeKey.set(canonicalEdgeKey(pPose.pos, pPose.yaw), p.kind);
    } else if (p.kind === "LadderHatch" || p.kind === "LadderHatchTriangle") {
        index.hatchByPos.set(exactVecKey(pPose.pos), p.kind);
    }

    if (p.kind === "Floor" || p.kind === "Roof" || p.kind === "RoofSlope") {
        index.solidFloorOrRoofKeys.add(exactVecKey(pPose.pos));
    }
    if (p.kind === "FloorFrame") {
        index.sqFrameByPos.set(exactVecKey(pPose.pos), normalized);
    } else if (p.kind === "FloorTriangleFrame") {
        index.triFrameByPos.set(exactVecKey(pPose.pos), normalized);
    }
    if (p.kind === "Stairs") {
        const stairKey = exactVecKey(pPose.pos);
        if (!index.stairByPos.has(stairKey)) {
            index.stairByPos.set(stairKey, normalized);
        }
    }
    if (isUpperSlab(p.kind)) {
        const tmpl: PieceKind = isTriangleSlab(p.kind) ? "FoundationTriangle" : "FoundationSquare";
        const edges = new Set<string>();
        for (const s of worldSockets(tmpl, pPose)) {
            if (s.kind === "edge")
                edges.add(canonicalEdgeKey(s.mid, s.yaw));
        }
        let list = index.slabEdgesByKind.get(p.kind);
        if (!list) {
            list = [];
            index.slabEdgesByKind.set(p.kind, list);
        }
        list.push({ yaw: pPose.yaw, edges });
        const group = slabPeerGroup(p.kind);
        for (const edge of edges) index.slabEdgeKeys.add(group + edge);
    }
    if (isFloorBaseSlab(p.kind)) {
        const tri = isTriangleSlab(p.kind);
        const tmpl: PieceKind = tri ? "FoundationTriangle" : "FoundationSquare";
        for (const s of worldSockets(tmpl, pPose)) {
            if (s.kind === "edge") {
                index.baseEdgeKeys.add(canonicalEdgeKey(s.mid, s.yaw));
            } else if (s.kind === "top") {
                (tri ? index.triTopBases : index.sqTopBases).set(exactVecKey(s.mid), normalized);
            } else if (s.kind === "cell" && !tri && p.kind !== "FloorFrame") {
                index.sqCellBases.set(exactVecKey(s.mid), normalized);
            }
        }
        const halfTopPos = vAdd(pPose.pos, vec(ZERO, HALF_STOREY, ZERO));
        (tri ? index.triHalfTopBases : index.sqHalfTopBases).set(exactVecKey(halfTopPos), normalized);
    }
}

/** Builds a reusable exact C12 `PlacementIndex` from `existing` pieces. */
export function createPlacementIndex(existing: readonly PlacedPiece[] = []): PlacementIndex {
    const index: PlacementIndex = {
        pieces: [],
        ids: new Set(),
        slabs: [],
        cells: new Map(),
        slabEdgeKeys: new Set(),
        wallEdgeKeys: new Set<string>(),
        wallTopEdgeKeys: new Set<string>(),
        edgePieceKindByKey: new Map<string, PieceKind>(),
        edgeSpansByXZ: new Map<string, EdgeVerticalSpan[]>(),
        doorwayEdgeKeys: new Set<string>(),
        doorLeafEdgeKeys: new Set<string>(),
        windowWallEdgeKeys: new Set<string>(),
        windowLeafEdgeKeys: new Set<string>(),
        wallFrameEdgeKeys: new Set<string>(),
        frameInsertByEdgeKey: new Map<string, PieceKind>(),
        baseEdgeKeys: new Set<string>(),
        slabEdgesByKind: new Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>(),
        triTopBases: new Map<string, PlacedPiece>(),
        sqTopBases: new Map<string, PlacedPiece>(),
        triHalfTopBases: new Map<string, PlacedPiece>(),
        sqHalfTopBases: new Map<string, PlacedPiece>(),
        sqFrameByPos: new Map<string, PlacedPiece>(),
        triFrameByPos: new Map<string, PlacedPiece>(),
        hatchByPos: new Map<string, PieceKind>(),
        sqCellBases: new Map<string, PlacedPiece>(),
        stairByPos: new Map<string, PlacedPiece>(),
        solidFloorOrRoofKeys: new Set<string>(),
    };
    for (const p of existing) {
        addPieceToPlacementIndex(index, p);
    }
    return index;
}

/**
 * Validates whether `kind` can be placed at `rawPose` using a pre-built `PlacementIndex`
 * without per-call Set/Map allocations across existing pieces.
 */
export function canPlaceWithIndex(index: PlacementIndex, kind: PieceKind, rawPose: PiecePose): { ok: boolean; reason: string } {
    if (!PIECE_KINDS.includes(kind)) return { ok: false, reason: "Unknown piece kind" };
    const pose: PiecePose = { pos: rawPose.pos, yaw: wrapYaw(rawPose.yaw) };
    const groundPad = isGroundPad(kind);
    const slab = isSlab(kind);
    const poseKey = exactVecKey(pose.pos);

    if (slab) {
        for (const cell of nearbyCells(index.cells, pose.pos)) for (const s of cell) {
            if (!isSlab(s.kind)) continue;
            const band = groundPad && isGroundPad(s.kind) ? STOREY : SLAB_CLEARANCE;
            if (cmp(abs(sub(s.pose.pos.y, pose.pos.y)), band) < 0 && slabsOverlap2D(s.kind, s.pose, kind, pose)) {
                return { ok: false, reason: `a ${s.kind} already stands there` };
            }
        }
    } else if (isStructuralEdgePiece(kind)) {
        const xzKey = canonicalEdgeXZKey(pose.pos, pose.yaw);
        const y0 = pose.pos.y;
        const y1 = add(y0, edgePieceHeight(kind));
        const existingSpans = index.edgeSpansByXZ.get(xzKey);
        if (existingSpans) {
            for (const sp of existingSpans) {
                if (cmp(max(y0, sp.y0), min(y1, sp.y1)) < 0) {
                    return { ok: false, reason: `a ${sp.kind} already stands there` };
                }
            }
        }
    } else if (kind === "DoorLeaf") {
        const edgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        if (index.doorLeafEdgeKeys.has(edgeKey)) {
            return { ok: false, reason: "a DoorLeaf already stands there" };
        }
    } else if (kind === "WindowLeaf") {
        const edgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        if (index.windowLeafEdgeKeys.has(edgeKey)) {
            return { ok: false, reason: "a WindowLeaf already stands there" };
        }
    } else if (kind === "DoubleDoor" || kind === "GarageDoor") {
        const edgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        const existingInsert = index.frameInsertByEdgeKey.get(edgeKey);
        if (existingInsert !== undefined) {
            return { ok: false, reason: `a ${existingInsert} already stands there` };
        }
    } else if (kind === "LadderHatch" || kind === "LadderHatchTriangle") {
        const existingHatch = index.hatchByPos.get(poseKey);
        if (existingHatch !== undefined) {
            return { ok: false, reason: `a ${existingHatch} already stands there` };
        }
    } else if (kind === "Stairs") {
        if (index.stairByPos.has(poseKey)) {
            return { ok: false, reason: "a Stairs already stands there" };
        }
    }

    if (groundPad)
        return { ok: true, reason: "" };

    if (kind === "DoorLeaf") {
        const framed = index.doorwayEdgeKeys.has(canonicalEdgeKey(pose.pos, pose.yaw));
        return framed ? { ok: true, reason: "" } : { ok: false, reason: "a DoorLeaf needs a Doorway at the same edge" };
    }
    if (kind === "WindowLeaf") {
        const framed = index.windowWallEdgeKeys.has(canonicalEdgeKey(pose.pos, pose.yaw));
        return framed ? { ok: true, reason: "" } : { ok: false, reason: "a WindowLeaf needs a WindowWall at the same edge" };
    }
    if (kind === "DoubleDoor" || kind === "GarageDoor") {
        const framed = index.wallFrameEdgeKeys.has(canonicalEdgeKey(pose.pos, pose.yaw));
        return framed ? { ok: true, reason: "" } : { ok: false, reason: `a ${kind} needs a WallFrame at the same edge` };
    }
    if (kind === "LadderHatch") {
        const frame = index.sqFrameByPos.get(poseKey);
        if (!frame)
            return { ok: false, reason: "a LadderHatch needs a FloorFrame at the same top socket" };
        return wrapYaw(pose.yaw - frame.pose.yaw) % 3 === 0
            ? { ok: true, reason: "" }
            : { ok: false, reason: "LadderHatch yaw must align in 90° steps with FloorFrame" };
    }
    if (kind === "LadderHatchTriangle") {
        const frame = index.triFrameByPos.get(poseKey);
        if (!frame)
            return { ok: false, reason: "a LadderHatchTriangle needs a FloorTriangleFrame at the same top socket" };
        return wrapYaw(pose.yaw - frame.pose.yaw) % 4 === 0
            ? { ok: true, reason: "" }
            : { ok: false, reason: "LadderHatchTriangle yaw must align in 120° steps with FloorTriangleFrame" };
    }

    const oneStoreyUp = vec(ZERO, STOREY, ZERO);
    if (isStructuralEdgePiece(kind)) {
        const hereEdgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        const heldByBase = index.baseEdgeKeys.has(hereEdgeKey);
        const heldByWallTop = index.wallTopEdgeKeys.has(hereEdgeKey);
        return heldByBase || heldByWallTop
            ? { ok: true, reason: "" }
            : { ok: false, reason: `a ${kind} needs a foundation, floor, or wall below` };
    }

    // Checks whether any load-bearing wall top reaches the slab's elevation along one of its perimeter edges.
    const hasSupportingWallTop = (slabTri: boolean, slabPose: PiecePose): boolean => {
        const tmpl: PieceKind = slabTri ? "FoundationTriangle" : "FoundationSquare";
        return worldSockets(tmpl, slabPose).some(
            (e) => e.kind === "edge" && index.wallTopEdgeKeys.has(canonicalEdgeKey(e.mid, e.yaw)),
        );
    };

    const hasAdjSlab = (slabKind: PieceKind, slabPose: PiecePose): boolean => {
        const template = isTriangleSlab(slabKind) ? "FoundationTriangle" : "FoundationSquare";
        const group = slabPeerGroup(slabKind);
        return worldSockets(template, slabPose).some(e => e.kind === "edge" &&
            index.slabEdgeKeys.has(group + canonicalEdgeKey(e.mid, e.yaw)));
    };

    if (kind === "FloorTriangle" || kind === "FloorTriangleFrame" || kind === "RoofTriangle") {
        const below = index.triTopBases.get(poseKey) ?? (!isRoofSlab(kind) ? index.triHalfTopBases.get(poseKey) : undefined);
        if (!below)
            return { ok: false, reason: `a ${kind} needs a triangle foundation or triangle floor below it` };
        if (wrapYaw(pose.yaw - below.pose.yaw) % 4 !== 0)
            return { ok: false, reason: `${kind} yaw must align in 120° steps with triangle support below` };
        return hasSupportingWallTop(true, pose) || hasAdjSlab(kind, pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
    }

    if (kind === "Floor" || kind === "FloorFrame" || kind === "Roof" || kind === "RoofSlope") {
        const stairAtCell = index.stairByPos.has(poseKey);
        const stairOneBelow = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
        if ((kind === "Floor" || kind === "FloorFrame") && (stairAtCell || stairOneBelow))
            return { ok: false, reason: `a ${kind} cannot cap or occupy a stairwell cell` };
        if (kind === "Roof" && stairOneBelow)
            return { ok: false, reason: "a flat Roof cannot directly cap an open stairwell one storey below" };
        const below = index.sqTopBases.get(poseKey) ?? (!isRoofSlab(kind) ? index.sqHalfTopBases.get(poseKey) : undefined);
        if (below) {
            if (wrapYaw(pose.yaw - below.pose.yaw) % 3 !== 0)
                return { ok: false, reason: `${kind} yaw must align in 90° steps with support below` };
            return hasSupportingWallTop(false, pose) || hasAdjSlab(kind, pose)
                ? { ok: true, reason: "" }
                : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
        }
        if (kind === "Roof" || kind === "RoofSlope") {
            const twoStoreysDownPos = vSub(vSub(pose.pos, oneStoreyUp), oneStoreyUp);
            const candidateStair = !stairAtCell ? index.stairByPos.get(exactVecKey(twoStoreysDownPos)) : undefined;
            const stairBelow = candidateStair && !index.stairByPos.has(exactVecKey(vAdd(candidateStair.pose.pos, oneStoreyUp)))
                ? candidateStair
                : undefined;
            if (stairBelow) {
                if (wrapYaw(pose.yaw - stairBelow.pose.yaw) % 3 !== 0)
                    return { ok: false, reason: `${kind} yaw must align in 90° steps with stairwell below` };
                return hasSupportingWallTop(false, pose) || hasAdjSlab(kind, pose)
                    ? { ok: true, reason: "" }
                    : { ok: false, reason: `a ${kind} above a stairwell needs a supporting wall at the storey below` };
            }
        }
        return { ok: false, reason: `a ${kind} needs a square foundation, floor, or stairwell below it` };
    }

    // Stairs
    const topPos = vAdd(pose.pos, oneStoreyUp);
    if (index.solidFloorOrRoofKeys.has(exactVecKey(topPos)))
        return { ok: false, reason: "stairs cannot rise into a solid floor or roof above" };
    const baseCell = index.sqCellBases.get(poseKey);
    if (baseCell)
        return wrapYaw(pose.yaw - baseCell.pose.yaw) % 3 === 0 ? { ok: true, reason: "" } : { ok: false, reason: "stairs yaw must align in 90° steps with base below" };
    const stairUnder = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
    if (stairUnder) {
        if (wrapYaw(pose.yaw - stairUnder.pose.yaw) % 3 !== 0)
            return { ok: false, reason: "stairs yaw must align in 90° steps with stairs below" };
        return hasSupportingWallTop(false, pose) || hasAdjSlab("Floor", pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: "upper stairs need a wall or adjacent floor" };
    }
    return { ok: false, reason: "stairs need a square foundation, floor, or stairwell below" };
}

/** Whether a piece may be placed at a pose, given what stands already. */
export function canPlace(existing: readonly PlacedPiece[], kind: PieceKind, rawPose: PiecePose): { ok: boolean; reason: string } {
    return canPlaceWithIndex(createPlacementIndex(existing), kind, rawPose);
}

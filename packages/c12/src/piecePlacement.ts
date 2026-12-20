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
    PIECE_KINDS,
    SIDE,
    STOREY,
    TRI_CORNER_YAWS,
    TRI_EDGE_YAWS,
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

const exactVecKey = (v: ExactVec3): string => `${v.x.a}/${v.x.b}/${v.x.k}|${v.y.a}/${v.y.b}/${v.y.k}|${v.z.a}/${v.z.b}/${v.z.k}`;

const isTriangleSlab = (k: PieceKind): boolean =>
    k === "FoundationTriangle" || k === "FloorTriangle" || k === "RoofTriangle";
const isGroundPad = (k: PieceKind): boolean =>
    k === "FoundationSquare" || k === "FoundationTriangle" || k === "Street";
const isSlab = (k: PieceKind): boolean =>
    isGroundPad(k) || k === "Floor" || k === "FloorTriangle" || k === "Roof" || k === "RoofTriangle";
const isEdgePiece = (k: PieceKind): boolean => k === "Wall" || k === "Doorway";

function canonicalEdgeKey(mid: ExactVec3, yaw: Yaw): string {
    const y = wrapYaw(yaw);
    const canonYaw = Math.min(y, wrapYaw(y + 6));
    return `${exactVecKey(mid)}@${canonYaw}`;
}

/** Exact contact points delimit the component to revisit. Placement rules decide support. */
function contacts({ kind, pose }: PlacedPiece) {
    const up = vec(ZERO, STOREY, ZERO);
    if (isEdgePiece(kind) || kind === "DoorLeaf") {
        const keys = [canonicalEdgeKey(pose.pos, pose.yaw)];
        if (kind !== "DoorLeaf") keys.push(canonicalEdgeKey(vAdd(pose.pos, up), pose.yaw));
        return keys;
    }
    if (kind === "Street") return [];
    const keys = [exactVecKey(pose.pos)];
    const template = isTriangleSlab(kind) ? "FoundationTriangle" : "FoundationSquare";
    for (const s of worldSockets(template, pose)) {
        if (s.kind === "edge") keys.push(canonicalEdgeKey(s.mid, s.yaw));
        if (s.kind === "top" && kind !== "Roof" && kind !== "RoofTriangle") {
            keys.push(exactVecKey(s.mid));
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

function slabsOverlap2D(aKind: PieceKind, aPose: PiecePose, bKind: PieceKind, bPose: PiecePose): boolean {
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
    readonly edgePieceKindByKey: Map<string, PieceKind>;
    readonly doorwayEdgeKeys: Set<string>;
    readonly doorLeafEdgeKeys: Set<string>;
    readonly baseEdgeKeys: Set<string>;
    readonly slabEdgesByKind: Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>;
    readonly triTopBases: Map<string, PlacedPiece>;
    readonly sqTopBases: Map<string, PlacedPiece>;
    readonly sqCellBases: Map<string, PlacedPiece>;
    readonly stairByPos: Map<string, PlacedPiece>;
    readonly floorOrRoofKeys: Set<string>;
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
    if (isEdgePiece(p.kind)) {
        const edgeKey = canonicalEdgeKey(pPose.pos, pPose.yaw);
        index.wallEdgeKeys.add(edgeKey);
        if (!index.edgePieceKindByKey.has(edgeKey)) {
            index.edgePieceKindByKey.set(edgeKey, p.kind);
        }
        if (p.kind === "Doorway") {
            index.doorwayEdgeKeys.add(edgeKey);
        }
    } else if (p.kind === "DoorLeaf") {
        index.doorLeafEdgeKeys.add(canonicalEdgeKey(pPose.pos, pPose.yaw));
    }
    if (p.kind === "Floor" || p.kind === "Roof") {
        index.floorOrRoofKeys.add(exactVecKey(pPose.pos));
    }
    if (p.kind === "Stairs") {
        const stairKey = exactVecKey(pPose.pos);
        if (!index.stairByPos.has(stairKey)) {
            index.stairByPos.set(stairKey, normalized);
        }
    }
    if (p.kind === "Floor" || p.kind === "Roof" || p.kind === "FloorTriangle" || p.kind === "RoofTriangle") {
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
        for (const edge of edges) index.slabEdgeKeys.add(p.kind + edge);
    }
    if (p.kind === "FoundationSquare" || p.kind === "FoundationTriangle" || p.kind === "Floor" || p.kind === "FloorTriangle") {
        const tri = isTriangleSlab(p.kind);
        for (const s of worldSockets(p.kind, pPose)) {
            if (s.kind === "edge")
                index.baseEdgeKeys.add(canonicalEdgeKey(s.mid, s.yaw));
            else if (s.kind === "top")
                (tri ? index.triTopBases : index.sqTopBases).set(exactVecKey(s.mid), normalized);
            else if (s.kind === "cell" && !tri)
                index.sqCellBases.set(exactVecKey(s.mid), normalized);
        }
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
        edgePieceKindByKey: new Map<string, PieceKind>(),
        doorwayEdgeKeys: new Set<string>(),
        doorLeafEdgeKeys: new Set<string>(),
        baseEdgeKeys: new Set<string>(),
        slabEdgesByKind: new Map<PieceKind, Array<{ yaw: Yaw; edges: ReadonlySet<string> }>>(),
        triTopBases: new Map<string, PlacedPiece>(),
        sqTopBases: new Map<string, PlacedPiece>(),
        sqCellBases: new Map<string, PlacedPiece>(),
        stairByPos: new Map<string, PlacedPiece>(),
        floorOrRoofKeys: new Set<string>(),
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
    } else if (isEdgePiece(kind)) {
        const occupiedKind = index.edgePieceKindByKey.get(canonicalEdgeKey(pose.pos, pose.yaw));
        if (occupiedKind !== undefined) {
            return { ok: false, reason: `a ${occupiedKind} already stands there` };
        }
    } else if (kind === "DoorLeaf") {
        const edgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        if (index.doorLeafEdgeKeys.has(edgeKey)) {
            return { ok: false, reason: "a DoorLeaf already stands there" };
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

    const oneStoreyUp = vec(ZERO, STOREY, ZERO);
    if (isEdgePiece(kind)) {
        const hereEdgeKey = canonicalEdgeKey(pose.pos, pose.yaw);
        const heldByBase = index.baseEdgeKeys.has(hereEdgeKey);
        const lowerEdgeKey = canonicalEdgeKey(vSub(pose.pos, oneStoreyUp), pose.yaw);
        const heldByWall = index.wallEdgeKeys.has(lowerEdgeKey);
        return heldByBase || heldByWall ? { ok: true, reason: "" } : { ok: false, reason: `a ${kind} needs a foundation, floor, or wall below` };
    }

    const hasEdgeWall = (cellKind: PieceKind, cellPose: PiecePose): boolean =>
        worldSockets(cellKind, cellPose).some((e) => e.kind === "edge" && index.wallEdgeKeys.has(canonicalEdgeKey(e.mid, e.yaw)));

    const hasAdjSlab = (slabKind: PieceKind, slabPose: PiecePose): boolean => {
        const template = isTriangleSlab(slabKind) ? "FoundationTriangle" : "FoundationSquare";
        return worldSockets(template, slabPose).some(e => e.kind === "edge" &&
            index.slabEdgeKeys.has(slabKind + canonicalEdgeKey(e.mid, e.yaw)));
    };

    if (kind === "FloorTriangle" || kind === "RoofTriangle") {
        const below = index.triTopBases.get(poseKey);
        if (!below)
            return { ok: false, reason: `a ${kind} needs a triangle foundation or triangle floor one storey below it` };
        if (wrapYaw(pose.yaw - below.pose.yaw) % 4 !== 0)
            return { ok: false, reason: `${kind} yaw must align in 120° steps with triangle support below` };
        return hasEdgeWall(below.kind, below.pose) || hasAdjSlab(kind, pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
    }

    if (kind === "Floor" || kind === "Roof") {
        const stairAtCell = index.stairByPos.has(poseKey);
        const stairOneBelow = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
        if (kind === "Floor" && (stairAtCell || stairOneBelow))
            return { ok: false, reason: "a Floor cannot cap or occupy a stairwell cell" };
        if (kind === "Roof" && stairOneBelow)
            return { ok: false, reason: "a flat Roof cannot directly cap an open stairwell one storey below" };
        const below = index.sqTopBases.get(poseKey);
        if (below) {
            if (wrapYaw(pose.yaw - below.pose.yaw) % 3 !== 0)
                return { ok: false, reason: `${kind} yaw must align in 90° steps with support below` };
            return hasEdgeWall("FoundationSquare", below.pose) || hasAdjSlab(kind, pose)
                ? { ok: true, reason: "" }
                : { ok: false, reason: `a ${kind} needs a wall under one of its edges` };
        }
        if (kind === "Roof") {
            const twoStoreysDownPos = vSub(vSub(pose.pos, oneStoreyUp), oneStoreyUp);
            const candidateStair = !stairAtCell ? index.stairByPos.get(exactVecKey(twoStoreysDownPos)) : undefined;
            const stairBelow = candidateStair && !index.stairByPos.has(exactVecKey(vAdd(candidateStair.pose.pos, oneStoreyUp)))
                ? candidateStair
                : undefined;
            if (stairBelow) {
                if (wrapYaw(pose.yaw - stairBelow.pose.yaw) % 3 !== 0)
                    return { ok: false, reason: "Roof yaw must align in 90° steps with stairwell below" };
                return hasEdgeWall("FoundationSquare", { pos: vSub(pose.pos, oneStoreyUp), yaw: pose.yaw }) || hasAdjSlab("Roof", pose)
                    ? { ok: true, reason: "" }
                    : { ok: false, reason: "a Roof above a stairwell needs a supporting wall at the storey below" };
            }
        }
        return { ok: false, reason: `a ${kind} needs a square foundation, floor, or stairwell below it` };
    }

    // Stairs
    const topPos = vAdd(pose.pos, oneStoreyUp);
    if (index.floorOrRoofKeys.has(exactVecKey(topPos)))
        return { ok: false, reason: "stairs cannot rise into a solid floor or flat roof above" };
    const baseCell = index.sqCellBases.get(poseKey);
    if (baseCell)
        return wrapYaw(pose.yaw - baseCell.pose.yaw) % 3 === 0 ? { ok: true, reason: "" } : { ok: false, reason: "stairs yaw must align in 90° steps with base below" };
    const stairUnder = index.stairByPos.get(exactVecKey(vSub(pose.pos, oneStoreyUp)));
    if (stairUnder) {
        if (wrapYaw(pose.yaw - stairUnder.pose.yaw) % 3 !== 0)
            return { ok: false, reason: "stairs yaw must align in 90° steps with stairs below" };
        return hasEdgeWall("FoundationSquare", pose) || hasAdjSlab("Floor", pose)
            ? { ok: true, reason: "" }
            : { ok: false, reason: "upper stairs need a wall or adjacent floor" };
    }
    return { ok: false, reason: "stairs need a square foundation, floor, or stairwell below" };
}

/** Whether a piece may be placed at a pose, given what stands already. */
export function canPlace(existing: readonly PlacedPiece[], kind: PieceKind, rawPose: PiecePose): { ok: boolean; reason: string } {
    return canPlaceWithIndex(createPlacementIndex(existing), kind, rawPose);
}

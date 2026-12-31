/**
 * Pure deterministic conditional roof & gable derivation from an authoritative C12 `PlacementIndex`.
 *
 * Separation of concerns:
 * - `PlacementIndex` stores ONLY player-placed pieces (exact support, clean removal, JSON round-trip).
 * - `resolveConditionalPieces(index)` inspects exact Z[1/2, sqrt(3)] socket contacts and emits:
 *   1. `RoofTriangleInverted`: auto-filled inverted upside-down triangle roof (`▽`) whenever two
 *      flanking `RoofTriangleSlope` (`▲`) and/or `RoofSlope` pieces bound BOTH slanted edges of an
 *      unoccupied `▽` cell on the exact same slope plane (e.g. `▲ ▽ ▲`, `Sq + Tri`, `Sq + Sq` at 60 deg).
 *   2. `RoofSideLeft` / `RoofSideRight`: exact-handedness full-story 45 deg right-triangle side walls
 *      on open lateral edges of `RoofSlope`, automatically hidden on shared interior roof seams or walls.
 */
import { HALF_ROOT3, ROOT3, ZERO, add, half } from "./scalar.js";
import { type ExactVec3, type Yaw, mApply, rotY, vAdd, vec, wrapYaw } from "./rotation.js";
import {
    type ConditionalPiece,
    type PieceKind,
    type PiecePose,
    SIDE,
    worldSockets,
} from "./pieces.js";
import {
    type PlacementIndex,
    canonicalEdgeKey,
    createPlacementIndex,
    exactVecKey,
    slabsOverlap2D,
} from "./piecePlacement.js";
import { nearbyCells } from "./spatial.js";

const HALF_SIDE = half(SIDE);
const TRI_IN = HALF_ROOT3;
const SQ_TO_TRI_CENTER = add(HALF_SIDE, TRI_IN);

const along = (yaw: Yaw, dist: ReturnType<typeof half>): ExactVec3 => mApply(rotY(yaw), vec(ZERO, ZERO, dist));

const poseKey = (pose: PiecePose): string => `${exactVecKey(pose.pos)}@${wrapYaw(pose.yaw)}`;

interface InvertedVote {
    readonly pose: PiecePose;
    edge1Id?: string;
    edge2Id?: string;
}

/**
 * Derive all conditional roof filler triangles (`RoofTriangleInverted`) and open-edge gable side walls
 * (`RoofSideLeft`, `RoofSideRight`) purely from exact C12 neighbor topology in `index`.
 */
export function resolveConditionalPieces(index: PlacementIndex): ConditionalPiece[] {
    const out: ConditionalPiece[] = [];
    const votes = new Map<string, InvertedVote>();

    // Track slanted roof edge keys (directed low-to-high direction via canonicalEdgeKey + rise dir)
    // so RoofSlope side walls automatically open seamlessly into adjacent RoofSlope, RoofTriangleSlope,
    // or auto-filled RoofTriangleInverted slopes!
    const roofSlopeEdgeCounts = new Map<string, number>();
    const triSlantedEdges = new Set<string>();

    const recordVote = (pose: PiecePose, slot: 1 | 2, sourceId: string) => {
        const key = poseKey(pose);
        let entry = votes.get(key);
        if (!entry) {
            entry = { pose };
            votes.set(key, entry);
        }
        if (slot === 1) entry.edge1Id ??= sourceId;
        else entry.edge2Id ??= sourceId;
    };

    const addRoofSlopeEdge = (edgeKey: string, yaw: Yaw) => {
        const k = `${edgeKey}@${yaw}`;
        roofSlopeEdgeCounts.set(k, (roofSlopeEdgeCounts.get(k) ?? 0) + 1);
    };

    for (const p of index.pieces) {
        if (p.kind === "RoofTriangleSlope") {
            const y = wrapYaw(p.pose.yaw);
            // Slanted edge 1 (local yaw +2) and slanted edge 2 (local yaw +10)
            const e1Mid = vAdd(p.pose.pos, along(wrapYaw(y + 2), TRI_IN));
            const e2Mid = vAdd(p.pose.pos, along(wrapYaw(y + 10), TRI_IN));
            triSlantedEdges.add(canonicalEdgeKey(e1Mid, wrapYaw(y + 2)));
            triSlantedEdges.add(canonicalEdgeKey(e2Mid, wrapYaw(y + 10)));

            // Adjacent inverted triangle ▽ across edge 1 (outward y + 2) has yaw = y + 6, sharing ▽'s edge 1
            recordVote(
                { pos: vAdd(p.pose.pos, along(wrapYaw(y + 2), ROOT3)), yaw: wrapYaw(y + 6) },
                1,
                p.id,
            );
            // Adjacent inverted triangle ▽ across edge 2 (outward y + 10) has yaw = y + 6, sharing ▽'s edge 2
            recordVote(
                { pos: vAdd(p.pose.pos, along(wrapYaw(y + 10), ROOT3)), yaw: wrapYaw(y + 6) },
                2,
                p.id,
            );
        } else if (p.kind === "RoofSlope") {
            const y = wrapYaw(p.pose.yaw);
            const leftYaw = wrapYaw(y + 3);
            const rightYaw = wrapYaw(y + 9);
            const leftMid = vAdd(p.pose.pos, along(leftYaw, HALF_SIDE));
            const rightMid = vAdd(p.pose.pos, along(rightYaw, HALF_SIDE));
            addRoofSlopeEdge(canonicalEdgeKey(leftMid, leftYaw), y);
            addRoofSlopeEdge(canonicalEdgeKey(rightMid, rightYaw), y);

            // A 60-deg triangle ▽ outside RoofSlope's left edge has low apex at RoofSlope's low-left corner:
            // center = pos + along(y + 3, HALF_SIDE + TRI_IN), triYaw = y + 7 (shares ▽'s edge 1).
            recordVote(
                { pos: vAdd(p.pose.pos, along(leftYaw, SQ_TO_TRI_CENTER)), yaw: wrapYaw(y + 7) },
                1,
                p.id,
            );
            // A 60-deg triangle ▽ outside RoofSlope's right edge has low apex at RoofSlope's low-right corner:
            // center = pos + along(y + 9, HALF_SIDE + TRI_IN), triYaw = y + 5 (shares ▽'s edge 2).
            recordVote(
                { pos: vAdd(p.pose.pos, along(rightYaw, SQ_TO_TRI_CENTER)), yaw: wrapYaw(y + 5) },
                2,
                p.id,
            );
        }
    }

    // 1. Emit auto-filled `RoofTriangleInverted` wherever BOTH slanted edges of ▽ are bounded and cell is free.
    for (const [key, vote] of votes) {
        if (!vote.edge1Id || !vote.edge2Id) continue;
        // Skip if any placed slab at the same elevation already occupies this triangle cell.
        let occupied = false;
        const checkedSlabs = new Set<string>();
        for (const bucket of nearbyCells(index.cells, vote.pose.pos)) {
            for (const slab of bucket) {
                if (checkedSlabs.has(slab.id)) continue;
                checkedSlabs.add(slab.id);
                if (
                    !slab.kind.startsWith("Foundation") &&
                    !slab.kind.startsWith("Floor") &&
                    !slab.kind.startsWith("Roof")
                ) continue;
                if (
                    slab.kind === "RoofGable" ||
                    slab.kind === "FloorFrame" ||
                    slab.kind === "FloorTriangleFrame"
                ) continue;
                if (
                    slab.pose.pos.y.a === vote.pose.pos.y.a &&
                    slab.pose.pos.y.b === vote.pose.pos.y.b &&
                    slab.pose.pos.y.k === vote.pose.pos.y.k &&
                    slabsOverlap2D(slab.kind, slab.pose, "RoofTriangleSlope", vote.pose)
                ) {
                    occupied = true;
                    break;
                }
            }
            if (occupied) break;
        }
        if (occupied) continue;

        const invPiece: ConditionalPiece = {
            id: `cond:RoofTriangleInverted:${key}`,
            kind: "RoofTriangleInverted",
            pose: vote.pose,
            sourceIds: [vote.edge1Id, vote.edge2Id],
        };
        out.push(invPiece);

        // Register the filled ▽'s two slanted edges so flanking RoofSlopes suppress their side walls onto it.
        const ty = wrapYaw(vote.pose.yaw);
        triSlantedEdges.add(canonicalEdgeKey(vAdd(vote.pose.pos, along(wrapYaw(ty + 2), TRI_IN)), wrapYaw(ty + 2)));
        triSlantedEdges.add(canonicalEdgeKey(vAdd(vote.pose.pos, along(wrapYaw(ty + 10), TRI_IN)), wrapYaw(ty + 10)));
    }

    // 2. Emit conditional `RoofSideLeft` / `RoofSideRight` 45-deg side gables on open lateral edges of `RoofSlope`.
    const edgeOccupied = (mid: ExactVec3, edgeYaw: Yaw, slopeYaw: Yaw): boolean => {
        const ek = canonicalEdgeKey(mid, edgeYaw);
        if (index.edgePieceKindByKey.has(ek)) return true;
        if (triSlantedEdges.has(ek)) return true;
        // Another collinear RoofSlope sharing this edge means continuous open roof loft
        return (roofSlopeEdgeCounts.get(`${ek}@${slopeYaw}`) ?? 0) >= 2;
    };

    for (const p of index.pieces) {
        if (p.kind !== "RoofSlope") continue;
        const y = wrapYaw(p.pose.yaw);
        const leftYaw = wrapYaw(y + 3);
        const rightYaw = wrapYaw(y + 9);
        const leftMid = vAdd(p.pose.pos, along(leftYaw, HALF_SIDE));
        const rightMid = vAdd(p.pose.pos, along(rightYaw, HALF_SIDE));

        if (!edgeOccupied(leftMid, leftYaw, y)) {
            out.push({
                id: `cond:RoofSideLeft:${p.id}`,
                kind: "RoofSideLeft",
                pose: { pos: leftMid, yaw: y },
                sourceIds: [p.id],
            });
        }
        if (!edgeOccupied(rightMid, rightYaw, y)) {
            out.push({
                id: `cond:RoofSideRight:${p.id}`,
                kind: "RoofSideRight",
                pose: { pos: rightMid, yaw: y },
                sourceIds: [p.id],
            });
        }
    }

    return out;
}

export interface ConditionalDelta {
    readonly added: readonly ConditionalPiece[];
    readonly removedIds: readonly string[];
}

/**
 * Pure preview query signaling to callers which derived conditional pieces (`RoofTriangleInverted`,
 * `RoofSideLeft`, `RoofSideRight`) would appear or disappear if `(kind, pose)` were placed in `index`.
 */
export function previewConditionalDelta(
    index: PlacementIndex,
    kind: PieceKind,
    pose: PiecePose,
): ConditionalDelta {
    // Fillers and gables depend only on pieces within a few meters, so compare the pose's neighborhood
    // (at least one 8 m grid cell on every side) instead of rebuilding the whole building.
    const nearby = [...nearbyCells(index.cells, pose.pos)].flat();
    const before = resolveConditionalPieces(createPlacementIndex(nearby));
    const beforeMap = new Map(before.map((c) => [c.id, c]));
    const draft = createPlacementIndex([
        ...nearby,
        { id: "__preview__", kind, pose: { pos: pose.pos, yaw: wrapYaw(pose.yaw) } },
    ]);
    const after = resolveConditionalPieces(draft);
    const afterIds = new Set(after.map((c) => c.id));
    return {
        added: after.filter((c) => !beforeMap.has(c.id)),
        removedIds: before.filter((c) => !afterIds.has(c.id)).map((c) => c.id),
    };
}

/** Helper to inspect all base sockets of a triangle/square roof piece if needed by external consumers. */
export function roofBaseSockets(kind: "RoofSlope" | "RoofTriangleSlope", pose: PiecePose) {
    const tmpl: PieceKind = kind === "RoofTriangleSlope" ? "FoundationTriangle" : "FoundationSquare";
    return worldSockets(tmpl, pose).filter((s) => s.kind === "edge");
}

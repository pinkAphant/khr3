import { addPieceToPlacementIndex, canPlaceWithIndex, type PlacementIndex } from "../piecePlacement.js";
import { snapPose, socketFor, type PieceKind, type PlacedPiece, type Socket } from "../pieces.js";
import { wrapYaw } from "../rotation.js";

const posMod = (n: number, m: number): number => ((n % m) + m) % m;

const isFlippableEdgeKind = (k: PieceKind): boolean =>
    k === "Wall" ||
    k === "HalfWall" ||
    k === "LowWall" ||
    k === "Doorway" ||
    k === "DoorLeaf" ||
    k === "WindowWall" ||
    k === "WindowLeaf" ||
    k === "WallFrame" ||
    k === "DoubleDoor" ||
    k === "GarageDoor" ||
    k === "RoofGable";

const isTriTopKind = (k: PieceKind): boolean =>
    k === "FloorTriangle" ||
    k === "FloorTriangleFrame" ||
    k === "LadderHatchTriangle" ||
    k === "RoofTriangle" ||
    k === "RoofTriangleSlope";

export function previewPlacement(index: PlacementIndex, kind: PieceKind, target: Socket, turn = 0) {
    if (!Number.isSafeInteger(turn)) throw new RangeError("Expected integer turns");
    if (socketFor(kind) !== target.kind)
        return { ok: false, reason: `Expected a ${socketFor(kind)} socket` } as const;
    const pose = snapPose(kind, target, turn);
    if (isFlippableEdgeKind(kind))
        pose.yaw = wrapYaw(pose.yaw + 6 * posMod(turn, 2));
    if (target.kind === "top") {
        const step = isTriTopKind(kind) ? 4 : 3;
        pose.yaw = wrapYaw(pose.yaw + step * posMod(turn, 12));
    }
    return { pose, ...canPlaceWithIndex(index, kind, pose) };
}

export function placePiece(index: PlacementIndex, piece: PlacedPiece) {
    if (typeof piece.id !== "string" || !piece.id.trim())
        return { ok: false, reason: "Expected a piece id" };
    if (index.ids.has(piece.id))
        return { ok: false, reason: "Duplicate piece id" };
    const result = canPlaceWithIndex(index, piece.kind, piece.pose);
    if (result.ok) addPieceToPlacementIndex(index, { ...piece, pose: { ...piece.pose } });
    return result;
}

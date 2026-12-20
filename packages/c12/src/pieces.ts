/**
 * Base and Rust-style modular pieces placed by exact transforms on the 3.0 m C12 lattice.
 * Every piece pose inside a building is an exact position and one of 12 yaws (30-degree steps);
 * snapping is an exact equation so a ring of 6 equilateral triangle foundations
 * closes on itself with zero drift.
 */
import { type Exact, HALF_ROOT3, ROOT3, ZERO, half } from "./scalar.js";
import {
    type ExactVec3,
    type ExactVec3JSON,
    type Yaw,
    V_ZERO,
    mApply,
    mToQuaternion,
    rotY,
    vAdd,
    vEq,
    vFromJSON,
    vSub,
    vToFloat,
    vToJSON,
    vec,
    wrapYaw,
} from "./rotation.js";
import { MODULE, MODULE_STEPS, steps, stepsToFloat, yawToFloat } from "./transform.js";

export const PIECE_KINDS = [
    "FoundationSquare",
    "FoundationTriangle",
    "Street",
    "Wall",
    "HalfWall",
    "LowWall",
    "Doorway",
    "DoorLeaf",
    "WindowWall",
    "WindowLeaf",
    "WallFrame",
    "DoubleDoor",
    "GarageDoor",
    "Floor",
    "FloorTriangle",
    "FloorFrame",
    "FloorTriangleFrame",
    "LadderHatch",
    "LadderHatchTriangle",
    "Roof",
    "RoofTriangle",
    "RoofSlope",
    "RoofGable",
    "Stairs",
] as const;

export type PieceKind = (typeof PIECE_KINDS)[number];

/** A foundation's side and a story's height: one 3 m module, 12 steps. */
export const SIDE: Exact = MODULE;
export const SIDE_METERS = stepsToFloat(MODULE_STEPS);
/** @deprecated Use `SIDE_METERS`. */
export const SIDE_METRES = SIDE_METERS;
export const STORY: Exact = MODULE;
export const STORY_METERS = stepsToFloat(MODULE_STEPS);
/** @deprecated Use `STORY`. */
export const STOREY: Exact = STORY;
/** @deprecated Use `STORY_METERS`. */
export const STOREY_METRES = STORY_METERS;
/** Half-story (1.5 m = 6 steps) for Rust-style HalfWall, RoofSlope rise, and RoofGable. */
export const HALF_STORY: Exact = steps(MODULE_STEPS / 2);
export const HALF_STORY_METERS = stepsToFloat(MODULE_STEPS / 2);
/** @deprecated Use `HALF_STORY`. */
export const HALF_STOREY: Exact = HALF_STORY;
/** @deprecated Use `HALF_STORY_METERS`. */
export const HALF_STOREY_METRES = HALF_STORY_METERS;
/** Quarter-story (0.75 m = 3 steps) for Rust-style LowWall / parapet / railing. */
export const QUARTER_STORY: Exact = steps(MODULE_STEPS / 4);
export const QUARTER_STORY_METERS = stepsToFloat(MODULE_STEPS / 4);
/** @deprecated Use `QUARTER_STORY`. */
export const QUARTER_STOREY: Exact = QUARTER_STORY;
/** @deprecated Use `QUARTER_STORY_METERS`. */
export const QUARTER_STOREY_METRES = QUARTER_STORY_METERS;

export interface PiecePose {
    pos: ExactVec3;
    yaw: Yaw;
}

export type SocketKind = "edge" | "top" | "cell";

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

const HALF_SIDE = half(SIDE);
const TRI_IN = HALF_ROOT3;
const TRI_OUT = ROOT3;

export const TRI_EDGE_YAWS: readonly Yaw[] = [6, 2, 10];
export const TRI_CORNER_YAWS: readonly Yaw[] = [0, 4, 8];

const along = (yaw: Yaw, distance: Exact): ExactVec3 => mApply(rotY(yaw), vec(ZERO, ZERO, distance));

const TRI_CORNERS: ExactVec3[] = TRI_CORNER_YAWS.map((y) => along(y, TRI_OUT));

/** Corners of the triangle foundation in its own frame, in metres. */
export const triangleCorners = (): [number, number, number][] => TRI_CORNERS.map(vToFloat);

/** Corners of the square foundation in its own frame, in metres. */
export const squareCorners = (): [number, number, number][] => {
    const h = SIDE_METRES * 0.5;
    return [[-h, 0, -h], [h, 0, -h], [h, 0, h], [-h, 0, h]];
};

/** Vertical span (in exact metres) occupied by an edge-mounted structural piece, or ZERO for non-structural inserts. */
export function edgePieceHeight(kind: PieceKind): Exact {
    if (kind === "Wall" || kind === "Doorway" || kind === "WindowWall" || kind === "WallFrame")
        return STOREY;
    if (kind === "HalfWall" || kind === "RoofGable")
        return HALF_STOREY;
    if (kind === "LowWall")
        return QUARTER_STOREY;
    return ZERO;
}

/** A piece's sockets in its own frame. */
export function localSockets(kind: PieceKind): Socket[] {
    const top: Socket = { kind: "top", mid: vec(ZERO, STOREY, ZERO), yaw: 0 };
    if (kind === "FoundationSquare" || kind === "Floor") {
        return [
            ...[0, 3, 6, 9].map((yaw): Socket => ({ kind: "edge", mid: along(yaw, HALF_SIDE), yaw })),
            top,
            { kind: "cell", mid: V_ZERO, yaw: 0 },
        ];
    }
    if (kind === "FloorFrame") {
        return [
            ...[0, 3, 6, 9].map((yaw): Socket => ({ kind: "edge", mid: along(yaw, HALF_SIDE), yaw })),
            { kind: "top", mid: V_ZERO, yaw: 0 },
            top,
        ];
    }
    if (kind === "FoundationTriangle" || kind === "FloorTriangle") {
        return [
            ...TRI_EDGE_YAWS.map((yaw): Socket => ({ kind: "edge", mid: along(yaw, TRI_IN), yaw })),
            top,
        ];
    }
    if (kind === "FloorTriangleFrame") {
        return [
            ...TRI_EDGE_YAWS.map((yaw): Socket => ({ kind: "edge", mid: along(yaw, TRI_IN), yaw })),
            { kind: "top", mid: V_ZERO, yaw: 0 },
            top,
        ];
    }
    if (kind === "Street")
        return [0, 3, 6, 9].map((yaw): Socket => ({ kind: "edge", mid: along(yaw, HALF_SIDE), yaw }));
    if (kind === "Wall")
        return [{ kind: "edge", mid: top.mid, yaw: 0 }];
    if (kind === "HalfWall")
        return [{ kind: "edge", mid: vec(ZERO, HALF_STOREY, ZERO), yaw: 0 }];
    if (kind === "Doorway" || kind === "WindowWall" || kind === "WallFrame") {
        const upper: Socket = { kind: "edge", mid: top.mid, yaw: 0 };
        return [{ kind: "edge", mid: V_ZERO, yaw: 0 }, upper];
    }
    if (kind === "Stairs")
        return [{ kind: "cell", mid: top.mid, yaw: 0 }, { kind: "top", mid: vAdd(top.mid, top.mid), yaw: 0 }];
    return [];
}

/** A socket of a placed piece, in the building's exact frame. */
export function worldSocket(pose: PiecePose, socket: Socket): Socket {
    return { kind: socket.kind, mid: vAdd(pose.pos, mApply(rotY(pose.yaw), socket.mid)), yaw: wrapYaw(socket.yaw + pose.yaw) };
}

export const worldSockets = (kind: PieceKind, pose: PiecePose): Socket[] => localSockets(kind).map((s) => worldSocket(pose, s));

/** Ordered endpoints of a module edge in metres. Reverse for an inward-facing span.
 * Keep both corners exact until the final conversion to rendering coordinates.
 */
export function edgeSpan(socket: Socket, inward = false): [[number, number, number], [number, number, number]] {
    if (socket.kind !== "edge") throw new RangeError("Expected an edge socket");
    const lateral = along(wrapYaw(socket.yaw + 3), HALF_SIDE);
    const a = vToFloat(vSub(socket.mid, lateral));
    const b = vToFloat(vAdd(socket.mid, lateral));
    return inward ? [b, a] : [a, b];
}

/** Which kind of socket a piece is placed on. */
export function socketFor(kind: PieceKind): SocketKind {
    if (
        kind === "Floor" ||
        kind === "FloorTriangle" ||
        kind === "FloorFrame" ||
        kind === "FloorTriangleFrame" ||
        kind === "LadderHatch" ||
        kind === "LadderHatchTriangle" ||
        kind === "Roof" ||
        kind === "RoofTriangle" ||
        kind === "RoofSlope"
    ) {
        return "top";
    }
    return kind === "Stairs" ? "cell" : "edge";
}

const posMod = (n: number, m: number): number => ((n % m) + m) % m;

/** The pose that puts a piece on a socket. */
export function snapPose(kind: PieceKind, target: Socket, own = 0): PiecePose {
    if (!Number.isSafeInteger(own)) throw new RangeError("Expected an integer socket index");
    if (kind === "FoundationSquare" || kind === "FoundationTriangle" || kind === "Street") {
        const edges = localSockets(kind).filter((s) => s.kind === "edge");
        const mine = edges[posMod(own, edges.length)];
        const yaw = wrapYaw(target.yaw + 6 - mine.yaw);
        return { pos: vSub(target.mid, mApply(rotY(yaw), mine.mid)), yaw };
    }
    if (kind === "Stairs")
        return { pos: target.mid, yaw: wrapYaw(target.yaw + 3 * posMod(own, 4)) };
    return { pos: target.mid, yaw: wrapYaw(target.yaw) };
}

export const poseEq = (a: PiecePose, b: PiecePose): boolean => wrapYaw(a.yaw) === wrapYaw(b.yaw) && vEq(a.pos, b.pos);

export type PiecePoseJSON = readonly [ExactVec3JSON, number];
export const poseToJSON = (p: PiecePose): PiecePoseJSON => [vToJSON(p.pos), wrapYaw(p.yaw)];
export const poseFromJSON = (j: PiecePoseJSON): PiecePose => ({ pos: vFromJSON(j[0]), yaw: wrapYaw(j[1]) });

/** The pose as floats: position in metres, yaw in radians, and unit quaternion `[x, y, z, w]`. */
export const poseToFloat = (p: PiecePose): {
    position: [number, number, number];
    yaw: number;
    quaternion: [number, number, number, number];
} => ({
    position: vToFloat(p.pos),
    yaw: yawToFloat(p.yaw),
    quaternion: mToQuaternion(rotY(p.yaw)),
});

/** A pose on the ground lattice: x and z in 0.25 m steps, yaw in twelfths of a turn. */
export function latticePose(xSteps: number, zSteps: number, yaw: Yaw = 0, ySteps = 0): PiecePose {
    return { pos: vec(steps(xSteps), steps(ySteps), steps(zSteps)), yaw: wrapYaw(yaw) };
}

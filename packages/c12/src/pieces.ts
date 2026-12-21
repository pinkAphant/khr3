/**
 * Base and Rust-style modular pieces placed by exact transforms on the N x N m C12 lattice (default 3 m).
 * Every piece pose inside a building is an exact position in canonical Z[1/2, sqrt(3)] units and one of
 * 12 yaws (30-degree steps); snapping is an exact equation so a ring of 6 equilateral triangle foundations
 * closes on itself with zero drift at any uniform module scale N.
 */
import { type Exact, HALF_ROOT3, ROOT3, ZERO, half, toFloat } from "./scalar.js";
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
    "RoofTriangleSlope",
    "RoofGable",
    "Stairs",
] as const;

export type PieceKind = (typeof PIECE_KINDS)[number];

/** Derived conditional structural pieces emitted by `resolveConditionalPieces` (never hand-placed in `PlacementIndex`). */
export const CONDITIONAL_PIECE_KINDS = [
    "RoofTriangleInverted",
    "RoofSideLeft",
    "RoofSideRight",
] as const;

export type ConditionalPieceKind = (typeof CONDITIONAL_PIECE_KINDS)[number];
export type RenderPieceKind = PieceKind | ConditionalPieceKind;

/** Operable aperture inserts mounted as separate articulated/stateful entities rather than static shell bricks. */
export const APERTURE_PIECE_KINDS = [
    "DoorLeaf",
    "WindowLeaf",
    "DoubleDoor",
    "GarageDoor",
    "LadderHatch",
    "LadderHatchTriangle",
] as const;

export type AperturePieceKind = (typeof APERTURE_PIECE_KINDS)[number];

/** Static load-bearing and enclosure pieces forming the instanced structural shell of a building. */
export const STRUCTURAL_PIECE_KINDS = [
    "FoundationSquare",
    "FoundationTriangle",
    "Street",
    "Wall",
    "HalfWall",
    "LowWall",
    "Doorway",
    "WindowWall",
    "WallFrame",
    "Floor",
    "FloorTriangle",
    "FloorFrame",
    "FloorTriangleFrame",
    "Roof",
    "RoofTriangle",
    "RoofSlope",
    "RoofTriangleSlope",
    "RoofGable",
    "Stairs",
] as const;

export type StructuralPieceKind = (typeof STRUCTURAL_PIECE_KINDS)[number];

const APERTURE_KIND_SET: ReadonlySet<string> = new Set(APERTURE_PIECE_KINDS);

export function isAperturePieceKind(kind: RenderPieceKind): kind is AperturePieceKind {
    return APERTURE_KIND_SET.has(kind);
}

export function isStructuralPieceKind(kind: RenderPieceKind): kind is StructuralPieceKind | ConditionalPieceKind {
    return !APERTURE_KIND_SET.has(kind);
}

/** Default physical edge/story length N (in meters) of one uniform N x N x N C12 module. */
export const DEFAULT_MODULE_METERS = 3;

/** Uniform N x N x N C12 module scale in meters (default `3`). Keeps 45 deg roofs/stairs and exact closure invariant. */
export type C12Scale = number | { readonly moduleMeters?: number };

export interface ResolvedC12Scale {
    /** Physical length N in meters of one uniform C12 module edge and story height. */
    readonly moduleMeters: number;
    /** Uniform multiplier (`moduleMeters / 3`) from canonical C12 ring units (where 1 module = 3 units) to meters. */
    readonly scaleFactor: number;
}

export function resolveC12Scale(scale?: C12Scale): ResolvedC12Scale {
    const moduleMeters = typeof scale === "number" ? scale : (scale?.moduleMeters ?? DEFAULT_MODULE_METERS);
    if (!(moduleMeters > 0) || !Number.isFinite(moduleMeters)) {
        throw new RangeError(`C12Scale moduleMeters must be a positive finite number, got ${moduleMeters}`);
    }
    return {
        moduleMeters,
        scaleFactor: moduleMeters / 3,
    };
}

/** Convert an exact canonical C12 vector into physical meters under uniform N x N `scale` (default `3 m`). */
export function c12ToMeters(v: ExactVec3, scale?: C12Scale): [number, number, number] {
    const { scaleFactor } = resolveC12Scale(scale);
    return [toFloat(v.x) * scaleFactor, toFloat(v.y) * scaleFactor, toFloat(v.z) * scaleFactor];
}

/** A foundation's canonical ring side and story height (3 exact ring units = 12 steps, cancelling 1/3 in sqrt(3)/3). */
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
/** Half-story (1.5 canonical units = 6 steps) for Rust-style HalfWall and split-level floors. */
export const HALF_STORY: Exact = steps(MODULE_STEPS / 2);
export const HALF_STORY_METERS = stepsToFloat(MODULE_STEPS / 2);
/** @deprecated Use `HALF_STORY`. */
export const HALF_STOREY: Exact = HALF_STORY;
/** @deprecated Use `HALF_STORY_METERS`. */
export const HALF_STOREY_METRES = HALF_STORY_METERS;
/** Quarter-story (0.75 canonical units = 3 steps) for Rust-style LowWall / parapet / railing. */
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

export interface ConditionalPiece {
    readonly id: string;
    readonly kind: ConditionalPieceKind;
    readonly pose: PiecePose;
    readonly sourceIds: readonly string[];
}

const HALF_SIDE = half(SIDE);
const TRI_IN = HALF_ROOT3;
const TRI_OUT = ROOT3;

export const TRI_EDGE_YAWS: readonly Yaw[] = [6, 2, 10];
export const TRI_CORNER_YAWS: readonly Yaw[] = [0, 4, 8];

const along = (yaw: Yaw, distance: Exact): ExactVec3 => mApply(rotY(yaw), vec(ZERO, ZERO, distance));

const TRI_CORNERS: ExactVec3[] = TRI_CORNER_YAWS.map((y) => along(y, TRI_OUT));

/** Corners of the triangle foundation in its own frame, in meters under `scale` (default `3 m`). */
export const triangleCorners = (scale?: C12Scale): [number, number, number][] =>
    TRI_CORNERS.map((v) => c12ToMeters(v, scale));

/** Corners of the square foundation in its own frame, in meters under `scale` (default `3 m`). */
export const squareCorners = (scale?: C12Scale): [number, number, number][] => {
    const h = resolveC12Scale(scale).moduleMeters * 0.5;
    return [[-h, 0, -h], [h, 0, -h], [h, 0, h], [-h, 0, h]];
};

/** Vertical span (in exact canonical units) occupied by an edge-mounted structural piece, or ZERO for non-structural inserts. */
export function edgePieceHeight(kind: PieceKind): Exact {
    if (
        kind === "Wall" ||
        kind === "Doorway" ||
        kind === "WindowWall" ||
        kind === "WallFrame" ||
        kind === "RoofGable"
    ) {
        return STORY;
    }
    if (kind === "HalfWall")
        return HALF_STORY;
    if (kind === "LowWall")
        return QUARTER_STORY;
    return ZERO;
}

/** A piece's sockets in its own frame. */
export function localSockets(kind: PieceKind): Socket[] {
    const top: Socket = { kind: "top", mid: vec(ZERO, STORY, ZERO), yaw: 0 };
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
        return [{ kind: "edge", mid: vec(ZERO, HALF_STORY, ZERO), yaw: 0 }];
    if (kind === "Doorway" || kind === "WindowWall" || kind === "WallFrame") {
        const upper: Socket = { kind: "edge", mid: top.mid, yaw: 0 };
        return [{ kind: "edge", mid: V_ZERO, yaw: 0 }, upper];
    }
    if (kind === "RoofSlope") {
        // High ridge edge at (+Z, +STORY) supports continuing a multi-tier pitched roof or ridge wall.
        return [{ kind: "edge", mid: vec(ZERO, STORY, HALF_SIDE), yaw: 0 }];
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

/** Ordered endpoints of a module edge in meters under `scale` (default `3 m`). Reverse for an inward-facing span. */
export function edgeSpan(
    socket: Socket,
    inward = false,
    scale?: C12Scale,
): [[number, number, number], [number, number, number]] {
    if (socket.kind !== "edge") throw new RangeError("Expected an edge socket");
    const lateral = along(wrapYaw(socket.yaw + 3), HALF_SIDE);
    const a = c12ToMeters(vSub(socket.mid, lateral), scale);
    const b = c12ToMeters(vAdd(socket.mid, lateral), scale);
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
        kind === "RoofSlope" ||
        kind === "RoofTriangleSlope"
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

/** The pose as floats: position in meters under uniform N x N `scale` (default `3 m`), yaw in radians, and unit quaternion `[x, y, z, w]`. */
export const poseToFloat = (
    p: PiecePose,
    scale?: C12Scale,
): {
    position: [number, number, number];
    yaw: number;
    quaternion: [number, number, number, number];
} => ({
    position: c12ToMeters(p.pos, scale),
    yaw: yawToFloat(p.yaw),
    quaternion: mToQuaternion(rotY(p.yaw)),
});

/** A pose on the canonical ground lattice: x and z in 1/12-module steps (0.25 m at default 3 m scale), yaw in twelfths of a turn. */
export function latticePose(xSteps: number, zSteps: number, yaw: Yaw = 0, ySteps = 0): PiecePose {
    return { pos: vec(steps(xSteps), steps(ySteps), steps(zSteps)), yaw: wrapYaw(yaw) };
}

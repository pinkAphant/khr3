/**
 * Rust-style continuous SE(3)-rooted C12 building sites, deep-skirt terrain fit
 * (zero heightfield potato-chopping), cross-building 2D SAT collision, and
 * magnetic ray-to-socket cursor snapping with hysteresis.
 *
 * Zero runtime dependencies: pure exact C12 ring inside each building, float
 * world transforms only at the building-root boundary.
 */
import { vToFloat, wrapYaw } from "./rotation.js";
import { yawToFloat } from "./transform.js";
import {
    type PieceKind,
    type PiecePose,
    type PlacedPiece,
    type Socket,
    HALF_STORY_METERS,
    STORY_METERS,
    edgeSpan,
    latticePose,
    socketFor,
    squareCorners,
    triangleCorners,
    worldSockets,
} from "./pieces.js";
import {
    type PlacementIndex,
    canonicalEdgeKey,
    createPlacementIndex,
} from "./piecePlacement.js";
import { placePiece, previewPlacement } from "./building/placement.js";
import { removePiece } from "./building/support.js";
import type { InstanceBatch } from "./instancing.js";

export type Vec3Float = readonly [number, number, number];
export type Vec2Float = readonly [number, number];

export interface WorldPoseFloat {
    readonly position: [number, number, number];
    readonly yaw: number;
    readonly quaternion: [number, number, number, number];
}

export interface BuildingRoot {
    readonly id: string;
    /** World-space origin [x, y, z] in meters corresponding to local C12 (0, 0, 0). */
    readonly origin: [number, number, number];
    /** Continuous world yaw in radians about +Y (0 faces +Z, +pi/2 faces +X). */
    readonly yawRad: number;
    /** Authoritative exact C12 placement index in this building's local frame. */
    readonly index: PlacementIndex;
}

export interface C12Site {
    readonly buildings: Map<string, BuildingRoot>;
}

export function createSite(): C12Site {
    return { buildings: new Map() };
}

/** Transform a local building-frame point (meters) to world space. */
export function localToWorldPoint(root: Pick<BuildingRoot, "origin" | "yawRad">, local: Vec3Float): [number, number, number] {
    const c = Math.cos(root.yawRad);
    const s = Math.sin(root.yawRad);
    return [
        root.origin[0] + local[0] * c + local[2] * s,
        root.origin[1] + local[1],
        root.origin[2] - local[0] * s + local[2] * c,
    ];
}

/** Transform a world-space point (meters) into a building's local frame. */
export function worldToLocalPoint(root: Pick<BuildingRoot, "origin" | "yawRad">, world: Vec3Float): [number, number, number] {
    const dx = world[0] - root.origin[0];
    const dy = world[1] - root.origin[1];
    const dz = world[2] - root.origin[2];
    const c = Math.cos(root.yawRad);
    const s = Math.sin(root.yawRad);
    return [dx * c - dz * s, dy, dx * s + dz * c];
}

/** Transform a world-space direction vector into a building's local frame. */
export function worldToLocalDir(root: Pick<BuildingRoot, "yawRad">, dir: Vec3Float): [number, number, number] {
    const c = Math.cos(root.yawRad);
    const s = Math.sin(root.yawRad);
    return [dir[0] * c - dir[2] * s, dir[1], dir[0] * s + dir[2] * c];
}

/** Convert a piece's exact local C12 pose to its composed continuous world float pose. */
export function pieceWorldPose(root: Pick<BuildingRoot, "origin" | "yawRad">, pose: PiecePose): WorldPoseFloat {
    const localPos = vToFloat(pose.pos);
    const position = localToWorldPoint(root, localPos);
    const yaw = root.yawRad + yawToFloat(pose.yaw);
    const halfYaw = yaw * 0.5;
    return {
        position,
        yaw,
        quaternion: [0, Math.sin(halfYaw), 0, Math.cos(halfYaw)],
    };
}

const isTriangleKind = (k: PieceKind): boolean =>
    k === "FoundationTriangle" || k === "FloorTriangle" || k === "FloorTriangleFrame" || k === "RoofTriangle";

const isGroundPadKind = (k: PieceKind): boolean =>
    k === "FoundationSquare" || k === "FoundationTriangle" || k === "Street";

const isSlabKind = (k: PieceKind): boolean =>
    isGroundPadKind(k) ||
    k === "Floor" || k === "FloorTriangle" || k === "FloorFrame" || k === "FloorTriangleFrame" ||
    k === "Roof" || k === "RoofTriangle" || k === "RoofSlope";

/** World-space XZ polygon vertices for any slab piece. */
export function slabWorldPolygonXZ(
    root: Pick<BuildingRoot, "origin" | "yawRad">,
    kind: PieceKind,
    pose: PiecePose,
): [number, number][] {
    const corners = isTriangleKind(kind) ? triangleCorners() : squareCorners();
    const piecePos = vToFloat(pose.pos);
    const totalYaw = root.yawRad + yawToFloat(pose.yaw);
    const cp = Math.cos(totalYaw);
    const sp = Math.sin(totalYaw);
    const cr = Math.cos(root.yawRad);
    const sr = Math.sin(root.yawRad);
    const cx = root.origin[0] + piecePos[0] * cr + piecePos[2] * sr;
    const cz = root.origin[2] - piecePos[0] * sr + piecePos[2] * cr;
    return corners.map(([lx, , lz]) => [cx + lx * cp + lz * sp, cz - lx * sp + lz * cp]);
}

const POLY_EPS = 1e-6;

function polygonsOverlap2DFloat(polyA: readonly Vec2Float[], polyB: readonly Vec2Float[]): boolean {
    const testEdges = (poly: readonly Vec2Float[]): boolean => {
        for (let i = 0; i < poly.length; i++) {
            const p0 = poly[i]!;
            const p1 = poly[(i + 1) % poly.length]!;
            const ex = p1[0] - p0[0];
            const ez = p1[1] - p0[1];
            const len = Math.hypot(ex, ez);
            if (len < 1e-12) continue;
            const nx = -ez / len;
            const nz = ex / len;
            let aLo = Infinity, aHi = -Infinity;
            for (const v of polyA) {
                const d = v[0] * nx + v[1] * nz;
                if (d < aLo) aLo = d;
                if (d > aHi) aHi = d;
            }
            let bLo = Infinity, bHi = -Infinity;
            for (const v of polyB) {
                const d = v[0] * nx + v[1] * nz;
                if (d < bLo) bLo = d;
                if (d > bHi) bHi = d;
            }
            if (Math.max(aLo, bLo) >= Math.min(aHi, bHi) - POLY_EPS)
                return false;
        }
        return true;
    };
    return testEdges(polyA) && testEdges(polyB);
}

/** Checks whether a candidate slab in `targetRoot` overlaps any slab belonging to a DIFFERENT building in `site`. */
export function checkCrossBuildingOverlap(
    site: C12Site,
    targetBuildingId: string | null,
    root: Pick<BuildingRoot, "origin" | "yawRad">,
    kind: PieceKind,
    pose: PiecePose,
): { ok: boolean; reason: string } {
    if (!isSlabKind(kind)) return { ok: true, reason: "" };
    const worldPose = pieceWorldPose(root, pose);
    const polyA = slabWorldPolygonXZ(root, kind, pose);
    const candGround = isGroundPadKind(kind);
    const maxHorizDistSq = (4.35) * (4.35);

    for (const [otherId, other] of site.buildings) {
        if (otherId === targetBuildingId) continue;
        for (const slab of other.index.slabs) {
            const otherWorld = localToWorldPoint(other, vToFloat(slab.pose.pos));
            const dx = otherWorld[0] - worldPose.position[0];
            const dz = otherWorld[2] - worldPose.position[2];
            if (dx * dx + dz * dz >= maxHorizDistSq) continue;
            const band = candGround && slab.groundPad ? STORY_METERS : 0.50;
            if (Math.abs(otherWorld[1] - worldPose.position[1]) >= band - POLY_EPS) continue;
            const polyB = slabWorldPolygonXZ(other, slab.kind, slab.pose);
            if (polygonsOverlap2DFloat(polyA, polyB)) {
                return { ok: false, reason: `overlaps ${slab.kind} in building ${otherId}` };
            }
        }
    }
    return { ok: true, reason: "" };
}

export interface FoundationSkirtOptions {
    /** Full vertical height of the foundation skirt in meters (default `STORY_METERS` = `3.0`). */
    skirtDepth?: number;
}

/**
 * Pure two-rule 3 m foundation clipping check (zero heightfield carving, zero magic offsets):
 * 1. The top of the foundation cannot be completely buried (`deckY >= yMin`).
 * 2. No part of the bottom of the 3 m foundation can stick out above ground (`deckY - skirtDepth <= yMin`).
 */
export function checkFoundationSkirtTerrain(
    polyXZ: readonly Vec2Float[],
    deckY: number,
    sampleTerrainHeight: (x: number, z: number) => number,
    options: FoundationSkirtOptions = {},
): { ok: boolean; reason: string; minReveal: number; maxReveal: number } {
    const skirtDepth = options.skirtDepth ?? STORY_METERS;
    if (polyXZ.length < 3) throw new RangeError("Expected at least 3 foundation corners");
    if (!Number.isFinite(skirtDepth) || skirtDepth <= 0)
        throw new RangeError("Expected positive finite skirtDepth");

    const samples: Vec2Float[] = [...polyXZ];
    let cx = 0, cz = 0;
    for (let i = 0; i < polyXZ.length; i++) {
        const a = polyXZ[i]!;
        const b = polyXZ[(i + 1) % polyXZ.length]!;
        samples.push([(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5]);
        cx += a[0];
        cz += a[1];
    }
    samples.push([cx / polyXZ.length, cz / polyXZ.length]);

    let minRev = Infinity;  // deckY - yMax (negative when uphill dirt laps onto part of the floor)
    let maxRev = -Infinity; // deckY - yMin (highest exposed top-deck reveal above downhill ground)
    for (const [sx, sz] of samples) {
        const groundY = sampleTerrainHeight(sx, sz);
        const reveal = deckY - groundY;
        if (reveal < minRev) minRev = reveal;
        if (reveal > maxRev) maxRev = reveal;
    }
    // Rule 1: All of the top cannot be buried -> at least one point has deckY >= groundY (maxRev >= 0).
    if (maxRev < -1e-6) {
        return { ok: false, reason: "foundation top is completely buried underground", minReveal: minRev, maxReveal: maxRev };
    }
    // Rule 2: No part of the bottom (deckY - skirtDepth) can stick out of the ground -> maxRev <= skirtDepth.
    if (maxRev > skirtDepth + 1e-6) {
        return { ok: false, reason: "foundation bottom sticks out above terrain", minReveal: minRev, maxReveal: maxRev };
    }
    return { ok: true, reason: "", minReveal: minRev, maxReveal: maxRev };
}

/** Clamps a desired foundation `aimDeckY` into the exact `[yMin, yMin + skirtDepth]` burial window (flush `0.000 m` on flat ground). */
export function solveFoundationDeckY(
    polyXZ: readonly Vec2Float[],
    aimDeckY: number,
    sampleTerrainHeight?: (x: number, z: number) => number,
    options: FoundationSkirtOptions = {},
): number {
    if (!sampleTerrainHeight) return aimDeckY;
    const skirtDepth = options.skirtDepth ?? STORY_METERS;
    let yMin = Infinity;
    let cx = 0, cz = 0;
    for (let i = 0; i < polyXZ.length; i++) {
        const a = polyXZ[i]!;
        const b = polyXZ[(i + 1) % polyXZ.length]!;
        yMin = Math.min(yMin, sampleTerrainHeight(a[0], a[1]));
        yMin = Math.min(yMin, sampleTerrainHeight((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5));
        cx += a[0];
        cz += a[1];
    }
    yMin = Math.min(yMin, sampleTerrainHeight(cx / polyXZ.length, cz / polyXZ.length));
    return Math.min(yMin + skirtDepth, Math.max(yMin, aimDeckY));
}

/** Plants a brand-new building root with Foundation #1 at `(0, 0, 0)` yaw `0` in its own continuous SE(3) frame. */
export function plantBuilding(
    site: C12Site,
    buildingId: string,
    pieceId: string,
    kind: "FoundationSquare" | "FoundationTriangle" | "Street",
    origin: Vec3Float,
    yawRad: number,
    sampleTerrainHeight?: (x: number, z: number) => number,
    skirtOptions?: FoundationSkirtOptions,
): { ok: true; building: BuildingRoot } | { ok: false; reason: string } {
    if (!buildingId.trim()) return { ok: false, reason: "Expected buildingId" };
    if (site.buildings.has(buildingId)) return { ok: false, reason: `Duplicate building id: ${buildingId}` };
    if (!origin.every(Number.isFinite) || !Number.isFinite(yawRad))
        return { ok: false, reason: "Expected finite world origin and yawRad" };

    const draftRoot: BuildingRoot = {
        id: buildingId,
        origin: [origin[0], origin[1], origin[2]],
        yawRad,
        index: createPlacementIndex(),
    };
    const rootPose = latticePose(0, 0, 0, 0);

    if (sampleTerrainHeight) {
        const poly = slabWorldPolygonXZ(draftRoot, kind, rootPose);
        const skirt = checkFoundationSkirtTerrain(poly, origin[1], sampleTerrainHeight, skirtOptions);
        if (!skirt.ok) return { ok: false, reason: skirt.reason };
    }

    const cross = checkCrossBuildingOverlap(site, null, draftRoot, kind, rootPose);
    if (!cross.ok) return { ok: false, reason: cross.reason };

    const placed = placePiece(draftRoot.index, { id: pieceId, kind, pose: rootPose });
    if (!placed.ok) return { ok: false, reason: placed.reason };

    site.buildings.set(buildingId, draftRoot);
    return { ok: true, building: draftRoot };
}

/** Places a snapped piece into an existing building in `site`, enforcing exact C12 support, cross-building SAT, and terrain skirt depth. */
export function placeInSite(
    site: C12Site,
    buildingId: string,
    piece: PlacedPiece,
    sampleTerrainHeight?: (x: number, z: number) => number,
    skirtOptions?: FoundationSkirtOptions,
): { ok: boolean; reason: string } {
    const building = site.buildings.get(buildingId);
    if (!building) return { ok: false, reason: `Unknown building id: ${buildingId}` };

    if (sampleTerrainHeight && isGroundPadKind(piece.kind)) {
        const poly = slabWorldPolygonXZ(building, piece.kind, piece.pose);
        const worldPos = pieceWorldPose(building, piece.pose).position;
        const skirt = checkFoundationSkirtTerrain(poly, worldPos[1], sampleTerrainHeight, skirtOptions);
        if (!skirt.ok) return { ok: false, reason: skirt.reason };
    }

    const cross = checkCrossBuildingOverlap(site, buildingId, building, piece.kind, piece.pose);
    if (!cross.ok) return cross;

    return placePiece(building.index, piece);
}

/** Removes a piece from a building in `site`, cascading unsupported pieces and cleaning up empty buildings. */
export function removeFromSite(site: C12Site, buildingId: string, pieceId: string) {
    const building = site.buildings.get(buildingId);
    if (!building) return { ok: false, reason: "Unknown building id" } as const;
    const res = removePiece(building.index, pieceId);
    if (res.ok && building.index.pieces.length === 0) {
        site.buildings.delete(buildingId);
    }
    return res;
}

/** Write a composed world-space 4x4 column-major instance matrix for one piece in `root`. */
export function writeWorldPieceMatrix(
    root: Pick<BuildingRoot, "origin" | "yawRad">,
    p: PlacedPiece,
    out: Float32Array,
    offset: number,
): void {
    if (!Number.isSafeInteger(offset) || offset < 0 || offset + 16 > out.length)
        throw new RangeError("writeWorldPieceMatrix needs space for 16 floats at an integer offset");
    const wp = pieceWorldPose(root, p.pose);
    const c = Math.cos(wp.yaw);
    const s = Math.sin(wp.yaw);
    out[offset] = c;
    out[offset + 1] = 0;
    out[offset + 2] = -s;
    out[offset + 3] = 0;
    out[offset + 4] = 0;
    out[offset + 5] = 1;
    out[offset + 6] = 0;
    out[offset + 7] = 0;
    out[offset + 8] = s;
    out[offset + 9] = 0;
    out[offset + 10] = c;
    out[offset + 11] = 0;
    out[offset + 12] = wp.position[0];
    out[offset + 13] = wp.position[1];
    out[offset + 14] = wp.position[2];
    out[offset + 15] = 1;
}

/** Batch all placed pieces across every building in `site` into world-space per-kind `InstancedMesh` matrices. */
export function siteInstanceBatches(site: C12Site): InstanceBatch[] {
    const groups = new Map<PieceKind, Array<{ root: BuildingRoot; piece: PlacedPiece }>>();
    for (const root of site.buildings.values()) {
        for (const piece of root.index.pieces) {
            let list = groups.get(piece.kind);
            if (!list) {
                list = [];
                groups.set(piece.kind, list);
            }
            list.push({ root, piece });
        }
    }
    return [...groups].map(([kind, list]) => {
        const matrices = new Float32Array(list.length * 16);
        for (let i = 0; i < list.length; i++) {
            const entry = list[i]!;
            writeWorldPieceMatrix(entry.root, entry.piece, matrices, i * 16);
        }
        return { kind, count: list.length, matrices };
    });
}

// ---------------------------------------------------------------------------
// Interactive Magnetic Ray -> Socket & Free-Plant Snapper
// ---------------------------------------------------------------------------

export interface SnapRayOptions {
    /** Player scroll-wheel / rotate turn index (integer, default `0`). */
    turn?: number;
    /** Maximum camera-to-socket reach in meters (default `8.0`). */
    maxReach?: number;
    /** Maximum perpendicular magnetic capture radius around a socket in meters (default `1.45`). */
    snapRadius?: number;
    /** Previously locked `socketKey` for hysteresis anti-flicker stability. */
    lockedSocketKey?: string | null;
    /** Distance bonus in meters granted to `lockedSocketKey` so edges never flicker at seam midpoints (default `0.25`). */
    hysteresisMeters?: number;
    /** @deprecated Use `hysteresisMeters`. */
    hysteresisMetres?: number;
    /** Optional ground raycast hit `[x, y, z]` used for free-planting a new foundation when no socket is within `snapRadius`. */
    groundHit?: Vec3Float | null;
    /** Continuous player/camera heading in radians for free-planted foundations (defaults to `atan2(rayDir.x, rayDir.z)`). */
    playerYawRad?: number;
    /** Optional horizontal reach distance in meters for pitching a free-planted foundation up out of the dirt (default `4.5`). */
    freePlantReach?: number;
    /** Optional terrain height sampler `(x, z) => y` for deep-skirt terrain validation. */
    sampleTerrainHeight?: (x: number, z: number) => number;
    /** Optional foundation skirt parameters. */
    skirtOptions?: FoundationSkirtOptions;
}

export type SnapRayResult =
    | {
        readonly mode: "socket";
        readonly ok: boolean;
        readonly reason: string;
        readonly buildingId: string;
        readonly socket: Socket;
        readonly socketKey: string;
        readonly pose: PiecePose;
        readonly worldPose: WorldPoseFloat;
        readonly distance: number;
    }
    | {
        readonly mode: "free";
        readonly ok: boolean;
        readonly reason: string;
        readonly origin: [number, number, number];
        readonly yawRad: number;
        readonly pose: PiecePose;
        readonly worldPose: WorldPoseFloat;
        readonly socketKey: null;
    }
    | {
        readonly mode: "none";
        readonly ok: false;
        readonly reason: string;
        readonly socketKey: null;
    };

const isDirectionalEdgeKind = (k: PieceKind): boolean =>
    k === "Wall" || k === "HalfWall" || k === "LowWall" ||
    k === "Doorway" || k === "DoorLeaf" ||
    k === "WindowWall" || k === "WindowLeaf" ||
    k === "WallFrame" || k === "DoubleDoor" || k === "GarageDoor" ||
    k === "RoofGable";

/** Closest distance between a ray `O + t*D` (`t in [0, maxT]`) and a 3D line segment `[A, B]`. */
function rayToSegmentDistance(
    ox: number, oy: number, oz: number,
    dx: number, dy: number, dz: number,
    maxT: number,
    ax: number, ay: number, az: number,
    bx: number, by: number, bz: number,
): { dist: number; tRay: number } {
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const wx = ox - ax, wy = oy - ay, wz = oz - az;
    const a = dx * dx + dy * dy + dz * dz; // ~1
    const b = dx * ux + dy * uy + dz * uz;
    const c = ux * ux + uy * uy + uz * uz;
    const d = dx * wx + dy * wy + dz * wz;
    const e = ux * wx + uy * wy + uz * wz;
    const denom = a * c - b * b;

    let t = 0;
    let s = 0;
    if (denom < 1e-10) {
        s = c > 1e-10 ? Math.max(0, Math.min(1, e / c)) : 0;
        t = Math.max(0, Math.min(maxT, (s * b - d) / a));
    } else {
        t = (b * e - c * d) / denom;
        s = (a * e - b * d) / denom;
        s = Math.max(0, Math.min(1, s));
        t = Math.max(0, Math.min(maxT, (b * s - d) / a));
        s = c > 1e-10 ? Math.max(0, Math.min(1, (b * t + e) / c)) : 0;
        t = Math.max(0, Math.min(maxT, (b * s - d) / a));
    }
    const px = ox + dx * t - (ax + ux * s);
    const py = oy + dy * t - (ay + uy * s);
    const pz = oz + dz * t - (az + uz * s);
    return { dist: Math.hypot(px, py, pz), tRay: t };
}

/** Distance from ray `O + t*D` (`t in [0, maxT]`) to a horizontal slab center `M` (plane intersection when angled, ray perpendicular at grazing). */
function rayToHorizontalTargetDistance(
    ox: number, oy: number, oz: number,
    dx: number, dy: number, dz: number,
    maxT: number,
    mx: number, my: number, mz: number,
): { dist: number; tRay: number } {
    if (Math.abs(dy) > 0.08) {
        const tPlane = (my - oy) / dy;
        if (tPlane >= 0.05 && tPlane <= maxT) {
            const hx = ox + dx * tPlane;
            const hz = oz + dz * tPlane;
            // Weight horizontal planar offset lightly inside a 3 m cell so aiming anywhere in the bay captures cleanly
            return { dist: Math.hypot(hx - mx, hz - mz) * 0.65, tRay: tPlane };
        }
    }
    const vx = mx - ox, vy = my - oy, vz = mz - oz;
    const t = Math.max(0, Math.min(maxT, vx * dx + vy * dy + vz * dz));
    return {
        dist: Math.hypot(ox + dx * t - mx, oy + dy * t - my, oz + dz * t - mz),
        tRay: t,
    };
}

function socketUniqueKey(buildingId: string, sock: Socket): string {
    if (sock.kind === "edge") {
        return `${buildingId}:edge:${canonicalEdgeKey(sock.mid, sock.yaw)}`;
    }
    return `${buildingId}:${sock.kind}:${sock.mid.x.a}/${sock.mid.x.b}/${sock.mid.x.k}|${sock.mid.y.a}/${sock.mid.y.b}/${sock.mid.y.k}|${sock.mid.z.a}/${sock.mid.z.b}/${sock.mid.z.k}`;
}

/**
 * Projects a 3D player/cursor ray `(rayOrigin, rayDir)` against `site` to find the
 * best valid C12 snap pose for `kind`, with hysteresis anti-flicker, view-aware wall
 * orientation, and automatic fallback to Rust-style free foundation planting on terrain.
 */
export function snapRay(
    site: C12Site,
    rayOrigin: Vec3Float,
    rayDir: Vec3Float,
    kind: PieceKind,
    options: SnapRayOptions = {},
): SnapRayResult {
    const turn = options.turn ?? 0;
    if (!Number.isSafeInteger(turn)) throw new RangeError("Expected integer turn");
    const maxReach = options.maxReach ?? 8.0;
    const snapRadius = options.snapRadius ?? 1.45;
    const hysteresis = options.hysteresisMeters ?? options.hysteresisMetres ?? 0.25;
    const lockedKey = options.lockedSocketKey ?? null;

    const dirLen = Math.hypot(rayDir[0], rayDir[1], rayDir[2]);
    if (dirLen < 1e-12) return { mode: "none", ok: false, reason: "Zero ray direction", socketKey: null };
    const dx = rayDir[0] / dirLen;
    const dy = rayDir[1] / dirLen;
    const dz = rayDir[2] / dirLen;

    const targetSocketKind = socketFor(kind);

    let bestValid: (Extract<SnapRayResult, { mode: "socket" }> & { score: number }) | null = null;
    let bestInvalid: (Extract<SnapRayResult, { mode: "socket" }> & { score: number }) | null = null;

    for (const [buildingId, root] of site.buildings) {
        const localRayOrigin = worldToLocalPoint(root, rayOrigin);
        const localRayDir = worldToLocalDir(root, [dx, dy, dz]);
        const seenSockets = new Set<string>();

        for (const placed of root.index.pieces) {
            for (const sock of worldSockets(placed.kind, placed.pose)) {
                if (sock.kind !== targetSocketKind) continue;
                const sKey = socketUniqueKey(buildingId, sock);
                // For foundations/streets attaching onto an edge, outward yaw matters (`target.yaw`),
                // so dedupe foundation edge targets by directed yaw while deduping walls/tops canonically.
                const dedupeKey = isGroundPadKind(kind) ? `${sKey}@dir${sock.yaw}` : sKey;
                if (seenSockets.has(dedupeKey)) continue;
                seenSockets.add(dedupeKey);

                const localMid = vToFloat(sock.mid);
                let dist: number;
                let tRay: number;

                if (sock.kind === "edge") {
                    const [a, b] = edgeSpan(sock);
                    // Vertical center bias for tall wall/frame targets so aiming mid-wall captures its base socket cleanly
                    const yLift = kind === "DoorLeaf" || kind === "WindowLeaf" || kind === "DoubleDoor" || kind === "GarageDoor"
                        ? HALF_STORY_METERS
                        : 0;
                    const seg = rayToSegmentDistance(
                        localRayOrigin[0], localRayOrigin[1], localRayOrigin[2],
                        localRayDir[0], localRayDir[1], localRayDir[2],
                        maxReach,
                        a[0], a[1] + yLift, a[2],
                        b[0], b[1] + yLift, b[2],
                    );
                    dist = seg.dist;
                    tRay = seg.tRay;
                } else {
                    const hit = rayToHorizontalTargetDistance(
                        localRayOrigin[0], localRayOrigin[1], localRayOrigin[2],
                        localRayDir[0], localRayDir[1], localRayDir[2],
                        maxReach,
                        localMid[0], localMid[1], localMid[2],
                    );
                    dist = hit.dist;
                    tRay = hit.tRay;
                }

                if (tRay < 0.05 || tRay > maxReach || dist > snapRadius) continue;

                // Auto-orient directional edge pieces so their front (+Z in piece frame) faces the player camera,
                // then apply user `turn` to flip 180 degrees cleanly.
                let effectiveTurn = turn;
                if (isDirectionalEdgeKind(kind)) {
                    const sockYawRad = yawToFloat(sock.yaw);
                    const fnx = Math.sin(sockYawRad);
                    const fnz = Math.cos(sockYawRad);
                    const toCamX = localRayOrigin[0] - localMid[0];
                    const toCamZ = localRayOrigin[2] - localMid[2];
                    const facesAway = toCamX * fnx + toCamZ * fnz < 0;
                    if (facesAway) effectiveTurn = turn + 1;
                }

                const preview = previewPlacement(root.index, kind, sock, effectiveTurn);
                if (!("pose" in preview)) continue;
                let ok = preview.ok;
                let reason = preview.reason;
                const worldPose = pieceWorldPose(root, preview.pose);

                if (ok) {
                    const cross = checkCrossBuildingOverlap(site, buildingId, root, kind, preview.pose);
                    if (!cross.ok) {
                        ok = false;
                        reason = cross.reason;
                    }
                }
                if (ok && options.sampleTerrainHeight && isGroundPadKind(kind)) {
                    const poly = slabWorldPolygonXZ(root, kind, preview.pose);
                    const skirt = checkFoundationSkirtTerrain(poly, worldPose.position[1], options.sampleTerrainHeight, options.skirtOptions);
                    if (!skirt.ok) {
                        ok = false;
                        reason = skirt.reason;
                    }
                }

                // Score combines perpendicular ray accuracy + slight preference for nearer targets + hysteresis lock
                const lockBonus = lockedKey !== null && sKey === lockedKey ? hysteresis : 0;
                const score = dist + tRay * 0.035 - lockBonus;

                const candidate: Extract<SnapRayResult, { mode: "socket" }> & { score: number } = {
                    mode: "socket",
                    ok,
                    reason,
                    buildingId,
                    socket: sock,
                    socketKey: sKey,
                    pose: preview.pose,
                    worldPose,
                    distance: dist,
                    score,
                };

                if (ok) {
                    if (!bestValid || score < bestValid.score) bestValid = candidate;
                } else {
                    if (!bestInvalid || score < bestInvalid.score) bestInvalid = candidate;
                }
            }
        }
    }

    if (bestValid) {
        const { score: _s, ...clean } = bestValid;
        return clean;
    }

    // Free-plant fallback on open terrain for root foundations / street pads
    if (isGroundPadKind(kind) && (options.groundHit || options.sampleTerrainHeight)) {
        const plantReach = options.freePlantReach ?? 4.5;
        const horizDir = Math.hypot(dx, dz);
        let plantX: number | null = null;
        let plantZ: number | null = null;
        let aimY = 0;

        if (options.groundHit) {
            const gh = options.groundHit;
            const dist3D = Math.hypot(gh[0] - rayOrigin[0], gh[1] - rayOrigin[1], gh[2] - rayOrigin[2]);
            const horizHit = Math.hypot(gh[0] - rayOrigin[0], gh[2] - rayOrigin[2]);
            if (horizHit <= plantReach && dist3D <= maxReach) {
                plantX = gh[0];
                plantZ = gh[2];
                aimY = gh[1];
            } else if (options.sampleTerrainHeight && horizDir > 1e-6) {
                // Camera pitched up past ground reach: clamp horizontal anchor at plantReach and let ray pitch lift deckY
                plantX = rayOrigin[0] + (dx / horizDir) * plantReach;
                plantZ = rayOrigin[2] + (dz / horizDir) * plantReach;
                aimY = rayOrigin[1] + (plantReach / horizDir) * dy;
            } else if (dist3D <= maxReach) {
                plantX = gh[0];
                plantZ = gh[2];
                aimY = gh[1];
            }
        } else if (options.sampleTerrainHeight && horizDir > 1e-6) {
            plantX = rayOrigin[0] + (dx / horizDir) * plantReach;
            plantZ = rayOrigin[2] + (dz / horizDir) * plantReach;
            aimY = rayOrigin[1] + (plantReach / horizDir) * dy;
        }

        if (plantX !== null && plantZ !== null) {
            const baseYaw = options.playerYawRad ?? Math.atan2(dx, dz);
            const yawRad = baseYaw + turn * (Math.PI / 6);
            const rootPose = latticePose(0, 0, 0, 0);
            const tempRoot = { origin: [plantX, aimY, plantZ] as [number, number, number], yawRad };
            const poly = slabWorldPolygonXZ(tempRoot, kind, rootPose);
            const deckY = solveFoundationDeckY(poly, aimY, options.sampleTerrainHeight, options.skirtOptions);
            const origin: [number, number, number] = [plantX, deckY, plantZ];
            const plantedRoot = { origin, yawRad };

            let ok = true;
            let reason = "";
            if (options.sampleTerrainHeight) {
                const skirt = checkFoundationSkirtTerrain(poly, deckY, options.sampleTerrainHeight, options.skirtOptions);
                if (!skirt.ok) {
                    ok = false;
                    reason = skirt.reason;
                }
            }
            if (ok) {
                const cross = checkCrossBuildingOverlap(site, null, plantedRoot, kind, rootPose);
                if (!cross.ok) {
                    ok = false;
                    reason = cross.reason;
                }
            }

            return {
                mode: "free",
                ok,
                reason,
                origin,
                yawRad,
                pose: rootPose,
                worldPose: pieceWorldPose(plantedRoot, rootPose),
                socketKey: null,
            };
        }
    }

    if (bestInvalid) {
        const { score: _s, ...clean } = bestInvalid;
        return clean;
    }

    return {
        mode: "none",
        ok: false,
        reason: isGroundPadKind(kind) ? "Aim at ground or an open foundation edge within reach" : `Aim at a compatible ${targetSocketKind} socket within reach`,
        socketKey: null,
    };
}

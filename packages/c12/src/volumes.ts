/**
 * Pure 3D oriented bounding-box (OBB), exact 3D convex-prism SAT, and `{ solid, clearance }` volume math for `@khr3/c12`.
 *
 * Domain-neutral and joint-schema-free: any operable aperture or interior object is represented
 * solely by its resting `solid` boxes and its swept/access `clearance` boxes.
 */
import { type AperturePieceKind, type C12Scale, resolveC12Scale } from "./pieces.js";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

export interface RigidPose3 {
    readonly position: Vec3Tuple;
    readonly quaternion: QuatTuple;
}

export interface LocalBox {
    /** Box center `[x, y, z]` in item-local meters. */
    readonly center: readonly [number, number, number];
    /** Full box dimensions `[widthX, heightY, depthZ]` in meters. */
    readonly size: readonly [number, number, number];
    /** Optional item-local unit quaternion `[x, y, z, w]`. */
    readonly rotation?: readonly [number, number, number, number];
    /** Optional diagnostic label for the box. */
    readonly label?: string;
}

export interface MountSurface {
    readonly name: string;
    /** Local elevation `y` in meters where hosted items rest. */
    readonly y: number;
    /** Local `[x, z]` center of the usable support rectangle in meters (default `[0, 0]`). */
    readonly centerXZ?: readonly [number, number];
    /** Usable `[widthX, depthZ]` in meters. */
    readonly sizeXZ: readonly [number, number];
}

export type PlacementAnchorKind = "floor" | "wall" | "window" | "corner" | "center" | "surface";

/**
 * Pure mathematical volume contract for any placeable object inside a C12 structure:
 * - `solid`: resting closed geometry (cannot overlap any structure, other `solid`, or other `clearance`).
 * - `clearance`: extra volume swept or required when operated independently (cannot overlap any structure or
 *   other `solid`, while two distinct objects' `clearance` envelopes may share empty space for independent operation).
 */
export interface PlaceableVolumeSpec {
    readonly id: string;
    readonly solid: readonly LocalBox[];
    readonly clearance?: readonly LocalBox[];
    /** Optional horizontal support surfaces exposed by this object for hosting child objects. */
    readonly surfaces?: readonly MountSurface[];
    readonly preferredAnchor?: PlacementAnchorKind;
    /** Standoff distance in meters when anchored against an edge plane (default `0.04`). */
    readonly wallClearance?: number;
}

export interface WorldOBB {
    readonly center: Vec3Tuple;
    readonly axes: readonly [Vec3Tuple, Vec3Tuple, Vec3Tuple];
    readonly halfExtents: Vec3Tuple;
    readonly label?: string;
}

/** Exact 3D convex prism (e.g. triangular floor/roof slab, sloped roof wedge, or 45-deg gable wall). */
export interface WorldConvexPrism {
    readonly vertices: readonly Vec3Tuple[];
    readonly faceNormals: readonly Vec3Tuple[];
    readonly edgeDirs: readonly Vec3Tuple[];
    readonly aabb: AABB3;
    readonly label?: string;
}

export interface AABB3 {
    readonly min: Vec3Tuple;
    readonly max: Vec3Tuple;
}

export interface TransformedVolume {
    readonly solidBoxes: readonly WorldOBB[];
    readonly clearanceBoxes: readonly WorldOBB[];
    readonly solidAABB: AABB3;
    readonly totalAABB: AABB3;
}

// ---------------------------------------------------------------------------
// Quaternion & Rigid Transform Helpers
// ---------------------------------------------------------------------------

export function quatNormalize(q: readonly [number, number, number, number]): QuatTuple {
    const n = Math.hypot(q[0], q[1], q[2], q[3]);
    if (!(n > 1e-12)) return [0, 0, 0, 1];
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

export function quatFromAxisAngle(axis: readonly [number, number, number], rad: number): QuatTuple {
    const len = Math.hypot(axis[0], axis[1], axis[2]);
    if (!(len > 1e-12)) return [0, 0, 0, 1];
    const half = rad * 0.5;
    const s = Math.sin(half) / len;
    return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(half)];
}

export function quatFromYaw(yawRad: number): QuatTuple {
    const half = yawRad * 0.5;
    return [0, Math.sin(half), 0, Math.cos(half)];
}

export function poseFromYaw(position: readonly [number, number, number], yawRad: number): RigidPose3 {
    return {
        position: [position[0], position[1], position[2]],
        quaternion: quatFromYaw(yawRad),
    };
}

export function quatMultiply(
    a: readonly [number, number, number, number],
    b: readonly [number, number, number, number],
): QuatTuple {
    const [ax, ay, az, aw] = a;
    const [bx, by, bz, bw] = b;
    const x = aw * bx + ax * bw + ay * bz - az * by;
    const y = aw * by - ax * bz + ay * bw + az * bx;
    const z = aw * bz + ax * by - ay * bx + az * bw;
    const w = aw * bw - ax * bx - ay * by - az * bz;
    const n = Math.hypot(x, y, z, w) || 1;
    return [x / n, y / n, z / n, w / n];
}

export function quatRotateVec(
    q: readonly [number, number, number, number],
    v: readonly [number, number, number],
): Vec3Tuple {
    const [qx, qy, qz, qw] = q;
    const [vx, vy, vz] = v;
    const tx = 2 * (qy * vz - qz * vy);
    const ty = 2 * (qz * vx - qx * vz);
    const tz = 2 * (qx * vy - qy * vx);
    return [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ];
}

export function composeRigid(parent: RigidPose3, child: RigidPose3): RigidPose3 {
    const pq = quatNormalize(parent.quaternion);
    const rotChild = quatRotateVec(pq, child.position);
    return {
        position: [
            parent.position[0] + rotChild[0],
            parent.position[1] + rotChild[1],
            parent.position[2] + rotChild[2],
        ],
        quaternion: quatMultiply(pq, quatNormalize(child.quaternion)),
    };
}

// ---------------------------------------------------------------------------
// 15-Axis 3D OBB SAT & Exact Convex-Prism SAT
// ---------------------------------------------------------------------------

const dot3 = (a: readonly [number, number, number], b: readonly [number, number, number]): number =>
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const sub3 = (a: readonly [number, number, number], b: readonly [number, number, number]): Vec3Tuple => [
    a[0] - b[0],
    a[1] - b[1],
    a[2] - b[2],
];
const add3 = (a: readonly [number, number, number], b: readonly [number, number, number]): Vec3Tuple => [
    a[0] + b[0],
    a[1] + b[1],
    a[2] + b[2],
];
const cross3 = (a: readonly [number, number, number], b: readonly [number, number, number]): Vec3Tuple => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
];
const norm3 = (v: readonly [number, number, number]): Vec3Tuple | null => {
    const len = Math.hypot(v[0], v[1], v[2]);
    if (!(len > 1e-10)) return null;
    return [v[0] / len, v[1] / len, v[2] / len];
};

function projectRadius(obb: WorldOBB, axis: Vec3Tuple): number {
    return (
        obb.halfExtents[0] * Math.abs(dot3(obb.axes[0], axis)) +
        obb.halfExtents[1] * Math.abs(dot3(obb.axes[1], axis)) +
        obb.halfExtents[2] * Math.abs(dot3(obb.axes[2], axis))
    );
}

export function obbToAABB(obb: WorldOBB): AABB3 {
    const rx =
        obb.halfExtents[0] * Math.abs(obb.axes[0][0]) +
        obb.halfExtents[1] * Math.abs(obb.axes[1][0]) +
        obb.halfExtents[2] * Math.abs(obb.axes[2][0]);
    const ry =
        obb.halfExtents[0] * Math.abs(obb.axes[0][1]) +
        obb.halfExtents[1] * Math.abs(obb.axes[1][1]) +
        obb.halfExtents[2] * Math.abs(obb.axes[2][1]);
    const rz =
        obb.halfExtents[0] * Math.abs(obb.axes[0][2]) +
        obb.halfExtents[1] * Math.abs(obb.axes[1][2]) +
        obb.halfExtents[2] * Math.abs(obb.axes[2][2]);
    return {
        min: [obb.center[0] - rx, obb.center[1] - ry, obb.center[2] - rz],
        max: [obb.center[0] + rx, obb.center[1] + ry, obb.center[2] + rz],
    };
}

export function unionAABBs(boxes: readonly WorldOBB[]): AABB3 {
    if (boxes.length === 0) {
        return { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] };
    }
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (const b of boxes) {
        const aabb = obbToAABB(b);
        if (aabb.min[0] < minX) minX = aabb.min[0];
        if (aabb.min[1] < minY) minY = aabb.min[1];
        if (aabb.min[2] < minZ) minZ = aabb.min[2];
        if (aabb.max[0] > maxX) maxX = aabb.max[0];
        if (aabb.max[1] > maxY) maxY = aabb.max[1];
        if (aabb.max[2] > maxZ) maxZ = aabb.max[2];
    }
    return { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] };
}

/**
 * Exact 15-axis 3D OBB intersection check.
 * `contactSlop` (default `1e-4` = `0.1 mm`) allows flush resting contact without false positives.
 */
export function obbsOverlap3D(a: WorldOBB, b: WorldOBB, contactSlop = 1e-4): boolean {
    const d: Vec3Tuple = [b.center[0] - a.center[0], b.center[1] - a.center[1], b.center[2] - a.center[2]];

    const separatedOn = (axis: Vec3Tuple): boolean => {
        const ra = projectRadius(a, axis);
        const rb = projectRadius(b, axis);
        return Math.abs(dot3(d, axis)) >= ra + rb - contactSlop;
    };

    for (let i = 0; i < 3; i++) {
        if (separatedOn(a.axes[i]!)) return false;
    }
    for (let j = 0; j < 3; j++) {
        if (separatedOn(b.axes[j]!)) return false;
    }
    for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
            const c = cross3(a.axes[i]!, b.axes[j]!);
            const len = Math.hypot(c[0], c[1], c[2]);
            if (len <= 1e-8) continue;
            if (separatedOn([c[0] / len, c[1] / len, c[2] / len])) return false;
        }
    }
    return true;
}

/**
 * Build an exact 3D convex prism by extruding a planar convex polygon `baseVerts` (in piece-local space)
 * by `extrudeVec` (local vector from base face to cap face), transformed into world space by `pose`.
 */
export function extrudeConvexPrism(
    baseVertsLocal: readonly Vec3Tuple[],
    extrudeVecLocal: Vec3Tuple,
    pose: RigidPose3,
    label?: string,
): WorldConvexPrism {
    const n = baseVertsLocal.length;
    if (n < 3) throw new RangeError("extrudeConvexPrism requires at least 3 base vertices");
    const pq = quatNormalize(pose.quaternion);
    const toWorld = (p: Vec3Tuple): Vec3Tuple => add3(pose.position, quatRotateVec(pq, p));
    const extWorld = quatRotateVec(pq, extrudeVecLocal);

    const vertices: Vec3Tuple[] = [];
    for (let i = 0; i < n; i++) {
        const b = toWorld(baseVertsLocal[i]!);
        vertices.push(b);
        vertices.push(add3(b, extWorld));
    }

    const faceNormals: Vec3Tuple[] = [];
    const edgeDirs: Vec3Tuple[] = [];
    const extUnit = norm3(extWorld);
    if (extUnit) edgeDirs.push(extUnit);

    const capNormal = norm3(cross3(sub3(vertices[2]!, vertices[0]!), sub3(vertices[4]!, vertices[0]!)));
    if (capNormal) faceNormals.push(capNormal);

    for (let i = 0; i < n; i++) {
        const a = vertices[i * 2]!;
        const b = vertices[((i + 1) % n) * 2]!;
        const eDir = norm3(sub3(b, a));
        if (eDir) {
            edgeDirs.push(eDir);
            const sideN = norm3(cross3(eDir, extWorld));
            if (sideN) faceNormals.push(sideN);
        }
    }

    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (const v of vertices) {
        if (v[0] < minX) minX = v[0];
        if (v[1] < minY) minY = v[1];
        if (v[2] < minZ) minZ = v[2];
        if (v[0] > maxX) maxX = v[0];
        if (v[1] > maxY) maxY = v[1];
        if (v[2] > maxZ) maxZ = v[2];
    }

    return {
        vertices,
        faceNormals,
        edgeDirs,
        aabb: { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] },
        label,
    };
}

/**
 * Exact 3D Separating Axis Theorem intersection between a `WorldOBB` and a `WorldConvexPrism`.
 */
export function obbOverlapsConvexPrism3D(obb: WorldOBB, prism: WorldConvexPrism, contactSlop = 1e-4): boolean {
    const separatedOn = (axis: Vec3Tuple): boolean => {
        const cProj = dot3(obb.center, axis);
        const r = projectRadius(obb, axis);
        const aLo = cProj - r;
        const aHi = cProj + r;

        let bLo = Infinity;
        let bHi = -Infinity;
        for (const v of prism.vertices) {
            const p = dot3(v, axis);
            if (p < bLo) bLo = p;
            if (p > bHi) bHi = p;
        }
        return aHi <= bLo + contactSlop || bHi <= aLo + contactSlop;
    };

    for (let i = 0; i < 3; i++) {
        if (separatedOn(obb.axes[i]!)) return false;
    }
    for (const fn of prism.faceNormals) {
        if (separatedOn(fn)) return false;
    }
    for (let i = 0; i < 3; i++) {
        for (const ed of prism.edgeDirs) {
            const c = cross3(obb.axes[i]!, ed);
            const len = Math.hypot(c[0], c[1], c[2]);
            if (len <= 1e-8) continue;
            if (separatedOn([c[0] / len, c[1] / len, c[2] / len])) return false;
        }
    }
    return true;
}

export function localBoxToWorldOBB(box: LocalBox, itemPose: RigidPose3, fallbackLabel?: string): WorldOBB {
    const boxQuat: QuatTuple = box.rotation
        ? quatNormalize(box.rotation)
        : [0, 0, 0, 1];
    const worldPose = composeRigid(itemPose, {
        position: [box.center[0], box.center[1], box.center[2]],
        quaternion: boxQuat,
    });
    return {
        center: worldPose.position,
        axes: [
            quatRotateVec(worldPose.quaternion, [1, 0, 0]),
            quatRotateVec(worldPose.quaternion, [0, 1, 0]),
            quatRotateVec(worldPose.quaternion, [0, 0, 1]),
        ],
        halfExtents: [
            Math.max(0, box.size[0] * 0.5),
            Math.max(0, box.size[1] * 0.5),
            Math.max(0, box.size[2] * 0.5),
        ],
        label: box.label ?? fallbackLabel,
    };
}

/** Rigidly transform a pre-baked `{ solid, clearance }` spec to `pose` with zero joint kinematics at placement time. */
export function transformVolumeSpec(spec: PlaceableVolumeSpec, pose: RigidPose3): TransformedVolume {
    const solidBoxes = spec.solid.map((b) => localBoxToWorldOBB(b, pose, "solid"));
    const clearanceBoxes = (spec.clearance ?? []).map((b) => localBoxToWorldOBB(b, pose, "clearance"));
    return {
        solidBoxes,
        clearanceBoxes,
        solidAABB: unionAABBs(solidBoxes),
        totalAABB: unionAABBs([...solidBoxes, ...clearanceBoxes]),
    };
}

// ---------------------------------------------------------------------------
// Pre-baked `{ solid, clearance }` Volumes for Separate C12 Aperture Leaves
// ---------------------------------------------------------------------------

/**
 * Pure `{ solid, clearance }` envelopes for the 6 separate C12 operable aperture leaves,
 * sized uniformly to fit their N x N frame under `scale` (`moduleMeters`, default `3 m`).
 * `swingSign` (`1` = inward `+Z`, `-1` = outward `-Z`) orients the swept clearance zone.
 * For `LadderHatch` / `LadderHatchTriangle`, optional `dropHeightMeters` overrides the downward drop height
 * (defaults to one full story `moduleMeters`).
 */
export function apertureVolumeSpec(
    kind: AperturePieceKind,
    swingSign: 1 | -1 = 1,
    scale?: C12Scale,
    dropHeightMeters?: number,
): PlaceableVolumeSpec {
    const s = swingSign >= 0 ? 1 : -1;
    const { moduleMeters: N, scaleFactor: k } = resolveC12Scale(scale);
    switch (kind) {
        case "DoorLeaf":
            return {
                id: "c12:DoorLeaf",
                solid: [{ center: [0, 1.08 * k, 0], size: [0.92 * k, 2.12 * k, 0.05 * k], label: "door_leaf" }],
                clearance: [{ center: [0, 1.08 * k, 0.48 * k * s], size: [0.92 * k, 2.12 * k, 0.92 * k], label: "door_swing" }],
            };
        case "DoubleDoor":
            return {
                id: "c12:DoubleDoor",
                solid: [{ center: [0, 1.32 * k, 0], size: [2.56 * k, 2.60 * k, 0.05 * k], label: "double_door" }],
                clearance: [{ center: [0, 1.32 * k, 0.66 * k * s], size: [2.56 * k, 2.60 * k, 1.28 * k], label: "double_door_swing" }],
            };
        case "WindowLeaf":
            return {
                id: "c12:WindowLeaf",
                solid: [{ center: [0, 1.50 * k, 0], size: [1.18 * k, 1.12 * k, 0.04 * k], label: "window_shutter" }],
                clearance: [{ center: [0, 1.50 * k, 0.32 * k * s], size: [1.18 * k, 1.12 * k, 0.60 * k], label: "shutter_swing" }],
            };
        case "GarageDoor":
            return {
                id: "c12:GarageDoor",
                solid: [{ center: [0, 1.32 * k, 0], size: [2.62 * k, 2.62 * k, 0.08 * k], label: "garage_curtain" }],
                clearance: [{ center: [0, 2.52 * k, 1.15 * k * s], size: [2.62 * k, 0.22 * k, 2.30 * k], label: "garage_overhead_track" }],
            };
        case "LadderHatch":
        case "LadderHatchTriangle": {
            const w = (kind === "LadderHatch" ? 1.15 : 0.85) * k;
            const slabClear = 0.05 * k;
            const drop = Math.max(0.2 * k, (dropHeightMeters ?? N) - slabClear * 2);
            const dropCenterY = -(slabClear + drop * 0.5);
            const lidRise = w * 0.9;
            return {
                id: `c12:${kind}`,
                solid: [{ center: [0, 0.04 * k, 0], size: [w, 0.08 * k, w], label: "hatch_panel" }],
                clearance: [
                    { center: [0, dropCenterY, 0], size: [w * 0.85, drop, w * 0.85], label: "ladder_drop" },
                    { center: [0, 0.08 * k + lidRise * 0.5, 0], size: [w, lidRise, w], label: "hatch_lid_swing" },
                ],
            };
        }
    }
}

import * as THREE from "three";
import { type KhrImplicitShape, KhrValidationError } from "./types.js";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

export const SCALE_UNIFORM_TOL = 1e-6;

export function nearEqualScale(a: number, b: number): boolean {
    return Math.abs(a - b) <= SCALE_UNIFORM_TOL * Math.max(a, b);
}

/** @internal */
export function readFiniteVec3(val: unknown, fieldLabel: string): Vec3Tuple {
    if (!Array.isArray(val) || val.length !== 3 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 3-tuple`);
    }
    return [val[0], val[1], val[2]];
}

/** @internal */
export function readUnitQuat(val: unknown, fieldLabel: string): QuatTuple {
    if (!Array.isArray(val) || val.length !== 4 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 4-tuple`);
    }
    const norm = Math.hypot(val[0], val[1], val[2], val[3]);
    if (!(norm > 1e-6))
        throw new KhrValidationError(`Invalid ${fieldLabel}: zero-norm quaternion`);
    return [val[0] / norm, val[1] / norm, val[2] / norm, val[3] / norm];
}

/** Tapers and ellipsoids have no exact Rapier primitive. Use Rapier's convex hull of the end rings or spheres. */
export function roundHull(
    shape: Extract<KhrImplicitShape, { type: "sphere" | "capsule" | "cylinder" }>,
    scale = new THREE.Vector3(1, 1, 1),
): Float32Array {
    const points: number[] = [];
    function ring(radius: number, y: number) {
        for (let i = 0; i < 32; i++) {
            const angle = i * Math.PI / 16;
            points.push(scale.x * radius * Math.cos(angle), scale.y * y, scale.z * radius * Math.sin(angle));
        }
    }
    function sphere(radius: number, center: number) {
        for (let i = -8; i <= 8; i++) {
            const a = i * Math.PI / 16;
            ring(radius * Math.cos(a), center + radius * Math.sin(a));
        }
    }
    if (shape.type === "sphere") sphere(shape.radius, 0);
    else {
        const end = shape.type === "cylinder" ? ring : sphere;
        end(shape.radiusTop, shape.height / 2);
        end(shape.radiusBottom, -shape.height / 2);
    }
    return new Float32Array(points);
}

export interface TaperedCapsuleMassProps {
    volume: number;
    centerY: number;
    ixx: number;
    iyy: number;
}

export interface PrincipalMassProps extends TaperedCapsuleMassProps {
    izz: number;
}

interface SlabMoments {
    volume: number;
    centerY: number;
    jx: number;
    jy: number;
}

/**
 * Positive-polynomial spherical cap moments for a cap of radius `r`, cap thickness `hCap` measured
 * inward from its pole, and complementary thickness `q = 2*r - hCap >= 0`, centered at `sphereCenterY`.
 * `poleSign` is `-1` for a bottom-pole cap (`u in [-r, -r + hCap]`) and `+1` for a top-pole cap.
 */
function sphericalCapSlab(
    hCap: number,
    q: number,
    poleSign: -1 | 1,
    sphereCenterY: number,
): SlabMoments {
    const denom = 3 * q + hCap; // 2 * (3*r - hCap) > 0
    if (!(hCap > 0) || !(denom > 0)) return { volume: 0, centerY: sphereCenterY, jx: 0, jy: 0 };
    const h2 = hCap * hCap;
    const q2 = q * q;
    const volume = (Math.PI * h2 * denom) / 6;
    const centerY = sphereCenterY + (poleSign * 3 * q2) / (2 * denom);
    const jx = (Math.PI * h2 * hCap * (10 * q2 + 5 * q * hCap + h2)) / 120;
    const jy = (Math.PI * h2 * h2 * (10 * q2 + 8 * q * hCap + h2)) / (120 * denom);
    return { volume, centerY, jx, jy };
}

function conicalFrustumSlab(
    height: number,
    radiusBottom: number,
    radiusTop: number,
    midY: number,
): SlabMoments {
    const rb2 = radiusBottom * radiusBottom;
    const rt2 = radiusTop * radiusTop;
    const rSum2 = rb2 + radiusBottom * radiusTop + rt2;
    if (!(height > 0) || !(rSum2 > 0)) return { volume: 0, centerY: midY, jx: 0, jy: 0 };
    const volume = (Math.PI * height * rSum2) / 3;
    const centerY = midY + (height * (radiusTop - radiusBottom) * (radiusTop + radiusBottom)) / (4 * rSum2);
    const r4Sum =
        rb2 * rb2 +
        rb2 * radiusBottom * radiusTop +
        rb2 * rt2 +
        radiusBottom * rt2 * radiusTop +
        rt2 * rt2;
    const jx = (Math.PI * height * r4Sum) / 20;
    const jy =
        (Math.PI *
            height *
            height *
            height *
            (rb2 * rb2 +
                4 * rb2 * radiusBottom * radiusTop +
                10 * rb2 * rt2 +
                4 * radiusBottom * rt2 * radiusTop +
                rt2 * rt2)) /
        (80 * rSum2);
    return { volume, centerY, jx, jy };
}

function taperedCapsuleSecondMoments(
    height: number,
    radiusBottom: number,
    radiusTop: number,
): SlabMoments {
    const halfH = height * 0.5;
    const dr = radiusBottom - radiusTop;
    const absDr = Math.abs(dr);

    if (height <= absDr) {
        const r = Math.max(radiusBottom, radiusTop);
        const volume = (4 / 3) * Math.PI * r * r * r;
        const centerY = radiusBottom >= radiusTop ? -halfH : halfH;
        const j = 0.2 * volume * r * r;
        return { volume, centerY, jx: j, jy: j };
    }

    const hPlus = height + dr;
    const hMinus = height - dr;
    const sinT = dr / height;
    const cosT = Math.sqrt(hMinus * hPlus) / height;
    const frustumLen = (hMinus * hPlus) / height;
    const frustumMidY = 0.5 * (radiusBottom + radiusTop) * sinT;

    const bot =
        radiusBottom > 0
            ? sphericalCapSlab((radiusBottom * hPlus) / height, (radiusBottom * hMinus) / height, -1, -halfH)
            : undefined;
    const mid =
        frustumLen > 0
            ? conicalFrustumSlab(frustumLen, radiusBottom * cosT, radiusTop * cosT, frustumMidY)
            : undefined;
    const top =
        radiusTop > 0
            ? sphericalCapSlab((radiusTop * hMinus) / height, (radiusTop * hPlus) / height, 1, halfH)
            : undefined;

    let volume = 0;
    let weightedY = 0;
    let jx = 0;
    for (const s of [bot, mid, top]) {
        if (!s) continue;
        volume += s.volume;
        weightedY += s.volume * s.centerY;
        jx += s.jx;
    }
    const centerY = volume > 0 ? weightedY / volume : 0;
    let jy = 0;
    for (const s of [bot, mid, top]) {
        if (!s) continue;
        const dy = s.centerY - centerY;
        jy += s.jy + s.volume * dy * dy;
    }
    return { volume, centerY, jx, jy };
}

/**
 * Exact closed-form solid-of-revolution volume, Y-centroid, and central principal moments
 * of inertia (at unit density = 1 kg/m^3) for a KHR_implicit_shapes capsule (r_bottom, r_top, height).
 */
export function taperedCapsuleMassProperties(
    height: number,
    radiusBottom: number,
    radiusTop: number,
): TaperedCapsuleMassProps {
    const { volume, centerY, jx, jy } = taperedCapsuleSecondMoments(height, radiusBottom, radiusTop);
    return { volume, centerY, ixx: jy + jx, iyy: 2 * jx };
}

/**
 * Exact closed-form solid-of-revolution volume, Y-centroid, and central principal moments
 * of inertia (at unit density = 1 kg/m^3) for a flat-ended conical frustum (`KHR_implicit_shapes`
 * tapered `cylinder` with `radiusBottom`, `radiusTop`, `height`).
 */
export function taperedCylinderMassProperties(
    height: number,
    radiusBottom: number,
    radiusTop: number,
): TaperedCapsuleMassProps {
    const { volume, centerY, jx, jy } = conicalFrustumSlab(height, radiusBottom, radiusTop, 0);
    return { volume, centerY, ixx: jy + jx, iyy: 2 * jx };
}

/**
 * Exact closed-form volume, Y-centroid, and central principal moments of inertia `(ixx, iyy, izz)`
 * (at unit density = 1 kg/m^3) for any anisotropically scaled `sphere`, `cylinder`, or `capsule`
 * implicit shape (`diag(sx, sy, sz)` image of the unscaled solid of revolution).
 */
export function roundHullMassProperties(
    shape: Extract<KhrImplicitShape, { type: "sphere" | "capsule" | "cylinder" }>,
    sx = 1,
    sy = 1,
    sz = 1,
): PrincipalMassProps {
    const ax = Math.abs(sx), ay = Math.abs(sy), az = Math.abs(sz);
    if (shape.type === "sphere") {
        const a = ax * shape.radius, b = ay * shape.radius, c = az * shape.radius;
        const volume = (4 / 3) * Math.PI * a * b * c;
        const k = 0.2 * volume;
        return {
            volume,
            centerY: 0,
            ixx: k * (b * b + c * c),
            iyy: k * (a * a + c * c),
            izz: k * (a * a + b * b),
        };
    }
    if (shape.type === "cylinder") {
        const base = conicalFrustumSlab(shape.height, shape.radiusBottom, shape.radiusTop, 0);
        const det = ax * ay * az;
        const jx = det * ax * ax * base.jx;
        const jy = det * ay * ay * base.jy;
        const jz = det * az * az * base.jx;
        return {
            volume: det * base.volume,
            centerY: ay * base.centerY,
            ixx: jy + jz,
            iyy: jx + jz,
            izz: jy + jx,
        };
    }
    const base = taperedCapsuleSecondMoments(shape.height, shape.radiusBottom, shape.radiusTop);
    const det = ax * ay * az;
    const jx = det * ax * ax * base.jx;
    const jy = det * ay * ay * base.jy;
    const jz = det * az * az * base.jx;
    return {
        volume: det * base.volume,
        centerY: ay * base.centerY,
        ixx: jy + jz,
        iyy: jx + jz,
        izz: jy + jx,
    };
}

export type TaperedCapsuleParts =
    | { kind: "ball"; radius: number; y: number; massProps: TaperedCapsuleMassProps }
    | { kind: "capsule"; halfHeight: number; radius: number; massProps: TaperedCapsuleMassProps }
    | {
        kind: "tapered";
        ball: { radius: number; y: number };
        cone: { halfHeight: number; baseRadius: number; borderRadius: number; y: number; flipX: boolean };
        massProps: TaperedCapsuleMassProps;
    };

/**
 * Zero-facet analytical decomposition of a KHR_implicit_shapes tapered capsule into
 * one `BallCollider(r_big)` and one internally tangent `RoundConeCollider(halfH_core, R_core, r_small)`
 * (or sharp `ConeCollider` when `borderRadius === 0`), paired with exact closed-form
 * solid-of-revolution mass properties.
 */
export function decomposeTaperedCapsule(
    height: number,
    radiusBottom: number,
    radiusTop: number,
): TaperedCapsuleParts {
    const halfH = height * 0.5;
    const dr = radiusBottom - radiusTop;
    const massProps = taperedCapsuleMassProperties(height, radiusBottom, radiusTop);

    if (Math.abs(dr) <= 1e-6 * Math.max(radiusBottom, radiusTop)) {
        return { kind: "capsule", halfHeight: halfH, radius: (radiusBottom + radiusTop) * 0.5, massProps };
    }
    if (height <= Math.abs(dr)) {
        return radiusBottom >= radiusTop
            ? { kind: "ball", radius: radiusBottom, y: -halfH, massProps }
            : { kind: "ball", radius: radiusTop, y: halfH, massProps };
    }

    const bottomBigger = radiusBottom > radiusTop;
    const rBig = bottomBigger ? radiusBottom : radiusTop;
    const rSmall = bottomBigger ? radiusTop : radiusBottom;
    const dR = rBig - rSmall;
    const cosT = Math.sqrt(Math.max(0, (height - dR) * (height + dR))) / height;

    const halfHCore = ((height - dR) * (height + dR)) / (2 * height);
    const rCore = dR * cosT;

    return {
        kind: "tapered",
        ball: {
            radius: rBig,
            y: bottomBigger ? -halfH : halfH,
        },
        cone: {
            halfHeight: halfHCore,
            baseRadius: rCore,
            borderRadius: rSmall,
            y: bottomBigger ? halfH - halfHCore : -halfH + halfHCore,
            flipX: !bottomBigger,
        },
        massProps,
    };
}

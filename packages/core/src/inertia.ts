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

const _scaleRotMat4 = new THREE.Matrix4();

/**
 * Diagonalizes a symmetric 3x3 inertia tensor `[i00, i11, i22, i01, i02, i12]` into principal
 * moments `inertiaDiagonal` and `SO(3)` `inertiaOrientation` quaternion `[x, y, z, w]`.
 */
export function diagonalizeSymmetricInertia(
    i00: number,
    i11: number,
    i22: number,
    i01: number,
    i02: number,
    i12: number,
): { inertiaDiagonal: Vec3Tuple; inertiaOrientation: QuatTuple } {
    let a00 = i00, a11 = i11, a22 = i22;
    let a01 = i01, a02 = i02, a12 = i12;
    const trace = a00 + a11 + a22;
    const tol = 1e-15 * Math.max(1, Math.abs(trace));
    if (Math.abs(a01) + Math.abs(a02) + Math.abs(a12) <= tol) {
        return {
            inertiaDiagonal: [Math.max(0, a00), Math.max(0, a11), Math.max(0, a22)],
            inertiaOrientation: [0, 0, 0, 1],
        };
    }
    let v00 = 1, v01 = 0, v02 = 0;
    let v10 = 0, v11 = 1, v12 = 0;
    let v20 = 0, v21 = 0, v22 = 1;
    for (let sweep = 0; sweep < 10; sweep++) {
        if (Math.abs(a01) + Math.abs(a02) + Math.abs(a12) <= tol) break;
        if (Math.abs(a01) > tol * 0.1) {
            const tau = (a11 - a00) / (2 * a01);
            const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
            const c = 1 / Math.hypot(1, t);
            const s = t * c;
            const n00 = a00 - t * a01, n11 = a11 + t * a01;
            const n02 = c * a02 - s * a12, n12 = s * a02 + c * a12;
            a00 = n00; a11 = n11; a01 = 0; a02 = n02; a12 = n12;
            let t0 = c * v00 - s * v01, t1 = s * v00 + c * v01; v00 = t0; v01 = t1;
            t0 = c * v10 - s * v11; t1 = s * v10 + c * v11; v10 = t0; v11 = t1;
            t0 = c * v20 - s * v21; t1 = s * v20 + c * v21; v20 = t0; v21 = t1;
        }
        if (Math.abs(a02) > tol * 0.1) {
            const tau = (a22 - a00) / (2 * a02);
            const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
            const c = 1 / Math.hypot(1, t);
            const s = t * c;
            const n00 = a00 - t * a02, n22 = a22 + t * a02;
            const n01 = c * a01 - s * a12, n12 = s * a01 + c * a12;
            a00 = n00; a22 = n22; a02 = 0; a01 = n01; a12 = n12;
            let t0 = c * v00 - s * v02, t2 = s * v00 + c * v02; v00 = t0; v02 = t2;
            t0 = c * v10 - s * v12; t2 = s * v10 + c * v12; v10 = t0; v12 = t2;
            t0 = c * v20 - s * v22; t2 = s * v20 + c * v22; v20 = t0; v22 = t2;
        }
        if (Math.abs(a12) > tol * 0.1) {
            const tau = (a22 - a11) / (2 * a12);
            const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
            const c = 1 / Math.hypot(1, t);
            const s = t * c;
            const n11 = a11 - t * a12, n22 = a22 + t * a12;
            const n01 = c * a01 - s * a02, n02 = s * a01 + c * a02;
            a11 = n11; a22 = n22; a12 = 0; a01 = n01; a02 = n02;
            let t1 = c * v01 - s * v02, t2 = s * v01 + c * v02; v01 = t1; v02 = t2;
            t1 = c * v11 - s * v12; t2 = s * v11 + c * v12; v11 = t1; v12 = t2;
            t1 = c * v21 - s * v22; t2 = s * v21 + c * v22; v21 = t1; v22 = t2;
        }
    }
    _scaleRotMat4.set(
        v00, v01, v02, 0,
        v10, v11, v12, 0,
        v20, v21, v22, 0,
        0, 0, 0, 1,
    );
    const q = new THREE.Quaternion().setFromRotationMatrix(_scaleRotMat4).normalize();
    return {
        inertiaDiagonal: [Math.max(0, a00), Math.max(0, a11), Math.max(0, a22)],
        inertiaOrientation: [q.x, q.y, q.z, q.w],
    };
}

/**
 * Scales principal inertia `(ix, iy, iz)` oriented by `frame` under node scale-squared `(sx2, sy2, sz2)`,
 * writing the resulting principal moments into `outInertia` and principal frame into `frame`.
 */
export function scalePrincipalInertia(
    ix: number,
    iy: number,
    iz: number,
    sx2: number,
    sy2: number,
    sz2: number,
    frame: THREE.Quaternion,
    outInertia: THREE.Vector3,
): void {
    const mx = Math.max(0, 0.5 * (iy + iz - ix));
    const my = Math.max(0, 0.5 * (iz + ix - iy));
    const mz = Math.max(0, 0.5 * (ix + iy - iz));
    if (Math.abs(sx2 - sy2) <= 1e-12 * (sx2 + sy2) && Math.abs(sx2 - sz2) <= 1e-12 * (sx2 + sz2)) {
        const s2 = (sx2 + sy2 + sz2) / 3;
        outInertia.set((my + mz) * s2, (mz + mx) * s2, (mx + my) * s2);
        return;
    }
    _scaleRotMat4.makeRotationFromQuaternion(frame);
    const e = _scaleRotMat4.elements;
    const r00 = e[0], r10 = e[1], r20 = e[2];
    const r01 = e[4], r11 = e[5], r21 = e[6];
    const r02 = e[8], r12 = e[9], r22 = e[10];
    const s00 = sx2 * (mx * r00 * r00 + my * r01 * r01 + mz * r02 * r02);
    const s11 = sy2 * (mx * r10 * r10 + my * r11 * r11 + mz * r12 * r12);
    const s22 = sz2 * (mx * r20 * r20 + my * r21 * r21 + mz * r22 * r22);
    const sxy = Math.sqrt(sx2 * sy2);
    const sxz = Math.sqrt(sx2 * sz2);
    const syz = Math.sqrt(sy2 * sz2);
    const s01 = sxy * (mx * r00 * r10 + my * r01 * r11 + mz * r02 * r12);
    const s02 = sxz * (mx * r00 * r20 + my * r01 * r21 + mz * r02 * r22);
    const s12 = syz * (mx * r10 * r20 + my * r11 * r21 + mz * r12 * r22);
    const { inertiaDiagonal, inertiaOrientation } = diagonalizeSymmetricInertia(
        s11 + s22,
        s00 + s22,
        s00 + s11,
        -s01,
        -s02,
        -s12,
    );
    frame.set(...inertiaOrientation);
    outInertia.set(...inertiaDiagonal);
}

/**
 * Exact closed-form divergence-theorem volume, centroid, and central principal inertia
 * `(inertiaDiagonal, inertiaOrientation)` for a closed triangle mesh (`positions` flat xyz,
 * `indices` flat triangle triples) at `densityKgM3`.
 */
export function polyhedronMassProperties(
    positions: ArrayLike<number>,
    indices: ArrayLike<number>,
    densityKgM3 = 1,
): {
    volume: number;
    mass: number;
    centerOfMass: Vec3Tuple;
    inertiaDiagonal: Vec3Tuple;
    inertiaOrientation: QuatTuple;
} {
    let vol6 = 0;
    let cx24 = 0, cy24 = 0, cz24 = 0;
    let xx60 = 0, yy60 = 0, zz60 = 0;
    let xy120 = 0, xz120 = 0, yz120 = 0;

    for (let t = 0; t + 2 < indices.length; t += 3) {
        const ia = indices[t]! * 3, ib = indices[t + 1]! * 3, ic = indices[t + 2]! * 3;
        const ax = positions[ia]!, ay = positions[ia + 1]!, az = positions[ia + 2]!;
        const bx = positions[ib]!, by = positions[ib + 1]!, bz = positions[ib + 2]!;
        const cx = positions[ic]!, cy = positions[ic + 1]!, cz = positions[ic + 2]!;
        const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
        vol6 += det;
        const sx = ax + bx + cx;
        const sy = ay + by + cy;
        const sz = az + bz + cz;
        cx24 += det * sx;
        cy24 += det * sy;
        cz24 += det * sz;
        xx60 += det * (ax * ax + bx * bx + cx * cx + ax * bx + bx * cx + cx * ax);
        yy60 += det * (ay * ay + by * by + cy * cy + ay * by + by * cy + cy * ay);
        zz60 += det * (az * az + bz * bz + cz * cz + az * bz + bz * cz + cz * az);
        xy120 += det * (ax * sy + bx * sy + cx * sy + ax * ay + bx * by + cx * cy);
        xz120 += det * (ax * sz + bx * sz + cx * sz + ax * az + bx * bz + cx * cz);
        yz120 += det * (ay * sz + by * sz + cy * sz + ay * az + by * bz + cy * cz);
    }

    const sign = vol6 < 0 ? -1 : 1;
    const volume = (vol6 * sign) / 6;
    if (!(volume > 1e-18)) {
        return {
            volume: 0,
            mass: 0,
            centerOfMass: [0, 0, 0],
            inertiaDiagonal: [0, 0, 0],
            inertiaOrientation: [0, 0, 0, 1],
        };
    }
    const comX = cx24 / (4 * vol6);
    const comY = cy24 / (4 * vol6);
    const comZ = cz24 / (4 * vol6);
    const mass = volume * densityKgM3;

    // Origin second moments J_pq = rho * int (p * q) dV, shifted to centerOfMass via Steiner:
    const jxx = densityKgM3 * ((xx60 * sign) / 60 - volume * comX * comX);
    const jyy = densityKgM3 * ((yy60 * sign) / 60 - volume * comY * comY);
    const jzz = densityKgM3 * ((zz60 * sign) / 60 - volume * comZ * comZ);
    const jxy = densityKgM3 * ((xy120 * sign) / 120 - volume * comX * comY);
    const jxz = densityKgM3 * ((xz120 * sign) / 120 - volume * comX * comZ);
    const jyz = densityKgM3 * ((yz120 * sign) / 120 - volume * comY * comZ);

    const { inertiaDiagonal, inertiaOrientation } = diagonalizeSymmetricInertia(
        jyy + jzz,
        jxx + jzz,
        jxx + jyy,
        -jxy,
        -jxz,
        -jyz,
    );
    return {
        volume,
        mass,
        centerOfMass: [comX, comY, comZ],
        inertiaDiagonal,
        inertiaOrientation,
    };
}

export interface RigidPartMassProps {
    mass: number;
    centerOfMass: readonly [number, number, number];
    inertiaDiagonal: readonly [number, number, number];
    inertiaOrientation?: readonly [number, number, number, number];
}

/**
 * Parallel-axis (Steiner) composition of N rigid parts' central principal inertia tensors
 * in a common body coordinate frame into `{ mass, centerOfMass, inertiaDiagonal, inertiaOrientation }`.
 */
export function combineRigidMassProperties(parts: readonly RigidPartMassProps[]): {
    mass: number;
    centerOfMass: Vec3Tuple;
    inertiaDiagonal: Vec3Tuple;
    inertiaOrientation: QuatTuple;
} {
    let totalMass = 0;
    let wx = 0, wy = 0, wz = 0;
    for (const p of parts) {
        if (!(p.mass > 0)) continue;
        totalMass += p.mass;
        wx += p.mass * p.centerOfMass[0];
        wy += p.mass * p.centerOfMass[1];
        wz += p.mass * p.centerOfMass[2];
    }
    if (!(totalMass > 0)) {
        return {
            mass: 0,
            centerOfMass: [0, 0, 0],
            inertiaDiagonal: [0, 0, 0],
            inertiaOrientation: [0, 0, 0, 1],
        };
    }
    const cx = wx / totalMass;
    const cy = wy / totalMass;
    const cz = wz / totalMass;

    let i00 = 0, i11 = 0, i22 = 0;
    let i01 = 0, i02 = 0, i12 = 0;
    const q = new THREE.Quaternion();
    for (const p of parts) {
        if (!(p.mass > 0)) continue;
        const [ix, iy, iz] = p.inertiaDiagonal;
        if (p.inertiaOrientation) {
            q.set(p.inertiaOrientation[0], p.inertiaOrientation[1], p.inertiaOrientation[2], p.inertiaOrientation[3]).normalize();
        } else {
            q.set(0, 0, 0, 1);
        }
        _scaleRotMat4.makeRotationFromQuaternion(q);
        const e = _scaleRotMat4.elements;
        const r00 = e[0], r10 = e[1], r20 = e[2];
        const r01 = e[4], r11 = e[5], r21 = e[6];
        const r02 = e[8], r12 = e[9], r22 = e[10];
        // R * diag(ix, iy, iz) * R^T
        i00 += ix * r00 * r00 + iy * r01 * r01 + iz * r02 * r02;
        i11 += ix * r10 * r10 + iy * r11 * r11 + iz * r12 * r12;
        i22 += ix * r20 * r20 + iy * r21 * r21 + iz * r22 * r22;
        i01 += ix * r00 * r10 + iy * r01 * r11 + iz * r02 * r12;
        i02 += ix * r00 * r20 + iy * r01 * r21 + iz * r02 * r22;
        i12 += ix * r10 * r20 + iy * r11 * r21 + iz * r12 * r22;

        // Parallel-axis shift m * (|d|^2 I_3 - d d^T)
        const dx = p.centerOfMass[0] - cx;
        const dy = p.centerOfMass[1] - cy;
        const dz = p.centerOfMass[2] - cz;
        i00 += p.mass * (dy * dy + dz * dz);
        i11 += p.mass * (dx * dx + dz * dz);
        i22 += p.mass * (dx * dx + dy * dy);
        i01 -= p.mass * dx * dy;
        i02 -= p.mass * dx * dz;
        i12 -= p.mass * dy * dz;
    }

    const { inertiaDiagonal, inertiaOrientation } = diagonalizeSymmetricInertia(i00, i11, i22, i01, i02, i12);
    return {
        mass: totalMass,
        centerOfMass: [cx, cy, cz],
        inertiaDiagonal,
        inertiaOrientation,
    };
}

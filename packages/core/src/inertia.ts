import * as THREE from "three";
import { type KhrBodySpec, type KhrColliderShape, KhrValidationError } from "./types.js";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

/**
 * Precision Contract across `@khr3/core` and `@khr3/r3f`:
 *
 * 1. Scale-axis snapping (`SCALE_UNIFORM_TOL = 1e-6`, ~8.4 f32 ULPs):
 *    glTF TRS matrix decomposition on rotated uniformly-scaled nodes introduces 1-3 f32 ULPs of per-axis
 *    jitter (e.g. `1.14e-7` relative in Khronos `MotionProperties.glb`). Scales within `1e-6` relative
 *    difference snap to analytical solids of revolution; larger anisotropy routes to `roundHull`.
 * 2. Collision surface geometry & query tolerances:
 *    - `box`, uniform `sphere`, uniform `capsule` (including tapered `Ball + RoundCone`), circular
 *      equal-radius `cylinder`, and sharp `cone` use analytical implicit colliders with zero polygon facets.
 *      Analytical solvers achieve `~1e-7` f32 relative precision on standard primitives and iterative
 *      support-map GJK/EPA (`~2e-4 m` ray/contact tolerance, `< 1e-6 m` SO(2) azimuth invariance) on `RoundCone`.
 *    - Flat-ended frustums (`cylinder` with `0 < r_bottom != r_top > 0`) and anisotropically scaled
 *      `sphere` / `cylinder` / `capsule` shapes fall back to 32-gon `roundHull` `ConvexHullCollider`
 *      (`0.48%` chord sagitta, `-0.64%` inscribed polygon volume).
 * 3. Continuous-solid mass properties (`volume`, `centerY`, `ixx`, `iyy`, `izz`):
 *    Computed in f64 closed-form positive-polynomial algebra for the intended smooth solid `diag(sx, sy, sz)(Omega_0)`
 *    under shear-free TRS collider transforms (`< 2e-15` f64 relative error against 256-bit rational/fixed-point
 *    and 3D volumetric references), then stored into solver f32 mass-property slots (`~1e-6` f32 relative).
 */
export const SCALE_UNIFORM_TOL = 1e-6;

export function nearEqualScale(a: number, b: number): boolean {
    return Math.abs(a - b) <= SCALE_UNIFORM_TOL * Math.max(a, b);
}

const _one = new THREE.Vector3(1, 1, 1);

function isUnitScalar(v: unknown): boolean {
    return typeof v === "number" && Number.isFinite(v) && Math.abs(v - 1) <= 1e-9;
}

/** @internal */
export function assertUnitScale(scale: unknown, owner: string): void {
    if (scale === undefined)
        return;
    let ok = false;
    if (typeof scale === "number")
        ok = isUnitScalar(scale);
    else if (Array.isArray(scale))
        ok = scale.length === 3 && scale.every(isUnitScalar);
    else if (typeof scale === "object" && scale && "x" in scale && "y" in scale && "z" in scale) {
        const v = scale as { x: unknown; y: unknown; z: unknown };
        ok = isUnitScalar(v.x) && isUnitScalar(v.y) && isUnitScalar(v.z);
    }
    if (!ok) {
        throw new KhrValidationError(
            `${owner}: scale must be 1 (got ${typeof scale === "number" && !Number.isFinite(scale) ? String(scale) : JSON.stringify(scale)}); bake scale into the .glb at import`,
        );
    }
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

/** @internal */
export function computeRelativePose(ownerObj: THREE.Object3D, childObj: THREE.Object3D): {
    localPosition: Vec3Tuple;
    localQuaternion: QuatTuple;
} {
    const ownerPos = ownerObj.getWorldPosition(new THREE.Vector3());
    const ownerInvQuat = ownerObj.getWorldQuaternion(new THREE.Quaternion()).invert();
    const pos = childObj.getWorldPosition(new THREE.Vector3()).sub(ownerPos).applyQuaternion(ownerInvQuat);
    const quat = ownerInvQuat.multiply(childObj.getWorldQuaternion(new THREE.Quaternion()));
    return {
        localPosition: [pos.x, pos.y, pos.z],
        localQuaternion: [quat.x, quat.y, quat.z, quat.w],
    };
}

/** @internal */
export function extractMeshColliderShape(targetObj: THREE.Object3D, meshNodeName: string, convexHull: boolean,
    meshOnly?: ReadonlySet<THREE.Object3D>): KhrColliderShape {
    targetObj.updateWorldMatrix(true, true);
    const invOwner = targetObj.matrixWorld.clone().invert();
    const rel = new THREE.Matrix4();
    const v = new THREE.Vector3();
    const verts: number[] = [];
    const indices: number[] = [];
    targetObj.traverse((child) => {
        const mesh = child as THREE.Mesh;
        if (!mesh.isMesh || !mesh.geometry)
            return;
        if (meshOnly && !meshOnly.has(mesh)) return;
        const posAttr = mesh.geometry.getAttribute("position");
        if (!posAttr || posAttr.count === 0)
            return;
        rel.multiplyMatrices(invOwner, mesh.matrixWorld);
        const base = verts.length / 3;
        for (let i = 0; i < posAttr.count; i++) {
            mesh.getVertexPosition(i, v).applyMatrix4(rel);
            if (!Number.isFinite(Math.fround(v.x)) || !Number.isFinite(Math.fround(v.y)) || !Number.isFinite(Math.fround(v.z))) {
                throw new KhrValidationError(`Non-finite vertex in collider mesh "${meshNodeName}"`);
            }
            verts.push(v.x, v.y, v.z);
        }
        const idx = mesh.geometry.getIndex();
        if (convexHull) return;
        const count = idx?.count ?? posAttr.count;
        if (count % 3 !== 0)
            throw new KhrValidationError(`Incomplete triangle in collider mesh "${meshNodeName}"`);
        for (let i = 0; i < count; i++) {
            const index = idx ? idx.getX(i) : i;
            if (!Number.isInteger(index) || index < 0 || index >= posAttr.count)
                throw new KhrValidationError(`Invalid index in collider mesh "${meshNodeName}"`);
            indices.push(base + index);
        }
    });
    if (verts.length < 9)
        throw new KhrValidationError(`Collider node "${meshNodeName}" has fewer than 3 vertices`);
    if (convexHull) {
        return { type: "convexHull", vertices: new Float32Array(verts), meshNodeName };
    }
    if (indices.length < 3)
        throw new KhrValidationError(`Trimesh node "${meshNodeName}" has fewer than 3 indices`);
    return { type: "trimesh", vertices: new Float32Array(verts), indices: new Uint32Array(indices), meshNodeName };
}

/** @internal */
export function bodyPoseMatrix(body: KhrBodySpec, target = new THREE.Matrix4()): THREE.Matrix4 {
    return target.compose(
        new THREE.Vector3().fromArray(body.localPosition),
        new THREE.Quaternion().fromArray(body.localQuaternion),
        _one,
    );
}

/** @internal */
export function isLiveRapierBody(
    world: { getRigidBody(handle: number): unknown },
    rb: { readonly handle: number } | null | undefined,
): boolean {
    if (!rb)
        return false;
    return world.getRigidBody(rb.handle) === rb;
}

/** Bake the node's scale into collision geometry once. Rapier bodies only carry rigid poses. */
/** @internal */
export function scaleColliderShape(shape: KhrColliderShape, node: THREE.Object3D): KhrColliderShape {
    const scale = node.getWorldScale(new THREE.Vector3());
    const [x, y, z] = scale.toArray().map(Math.abs);
    if (![x, y, z].every(n => Number.isFinite(n) && n > 0))
        throw new KhrValidationError(`Invalid collider scale on "${node.name}"`);
    switch (shape.type) {
        case "box":
            return { type: "box", size: [x * shape.size[0], y * shape.size[1], z * shape.size[2]] };
        case "plane":
            return { ...shape, sizeX: x * shape.sizeX, sizeZ: z * shape.sizeZ };
        case "convexHull":
        case "trimesh": {
            const vertices = new Float32Array(shape.vertices.length);
            for (let i = 0; i < shape.vertices.length; i += 3) {
                vertices[i] = shape.vertices[i] * scale.x;
                vertices[i + 1] = shape.vertices[i + 1] * scale.y;
                vertices[i + 2] = shape.vertices[i + 2] * scale.z;
            }
            if (!vertices.every(Number.isFinite))
                throw new KhrValidationError(`Scaled collider mesh "${node.name}" exceeds Float32 range`);
            if (shape.type === "trimesh" && scale.x * scale.y * scale.z < 0) {
                const indices = new Uint32Array(shape.indices.length);
                for (let i = 0; i + 2 < shape.indices.length; i += 3) {
                    indices[i] = shape.indices[i];
                    indices[i + 1] = shape.indices[i + 2];
                    indices[i + 2] = shape.indices[i + 1];
                }
                return { ...shape, vertices, indices };
            }
            return { ...shape, vertices };
        }
    }

    const circular = nearEqualScale(x, z);
    const uniform = circular && nearEqualScale(x, y);
    if (shape.type === "sphere" && uniform)
        return { type: "sphere", radius: x * shape.radius };
    if (shape.type !== "sphere" && (shape.type === "cylinder" ? circular : uniform))
        return { ...shape, height: y * shape.height, radiusTop: x * shape.radiusTop, radiusBottom: x * shape.radiusBottom };
    return { type: "convexHull", meshNodeName: node.name, vertices: roundHull(shape, scale) };
}

/** Tapers and ellipsoids have no exact Rapier primitive. Use Rapier's convex hull of the end rings or spheres. */
/** @internal */
export function roundHull(
    shape: Extract<KhrColliderShape, { type: "sphere" | "capsule" | "cylinder" }>,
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
    shape: Extract<KhrColliderShape, { type: "sphere" | "capsule" | "cylinder" }>,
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

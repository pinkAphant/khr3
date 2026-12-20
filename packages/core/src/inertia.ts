import * as THREE from "three";
import { type KhrBodySpec, type KhrColliderShape, KhrValidationError } from "./types.js";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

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
            const { vertices } = shape;
            for (let i = 0; i < vertices.length; i += 3) {
                vertices[i] *= scale.x;
                vertices[i + 1] *= scale.y;
                vertices[i + 2] *= scale.z;
            }
            if (!vertices.every(Number.isFinite))
                throw new KhrValidationError(`Scaled collider mesh "${node.name}" exceeds Float32 range`);
            return shape;
        }
    }

    const circular = Math.abs(x - z) <= 1e-6 * x;
    const uniform = circular && Math.abs(x - y) <= 1e-6 * x;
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

/**
 * Exact closed-form solid-of-revolution volume, Y-centroid, and central principal moments
 * of inertia (at unit density = 1 kg/m^3) for a KHR_implicit_shapes capsule (r_bottom, r_top, height).
 */
export function taperedCapsuleMassProperties(
    height: number,
    radiusBottom: number,
    radiusTop: number,
): TaperedCapsuleMassProps {
    const halfH = height * 0.5;
    const dr = radiusBottom - radiusTop;

    // Integrates R(u)^2 = c0 + c1*u + c2*u^2 over u in [a, b] with world y = y0 + u.
    let m0Total = 0;
    let y1Total = 0;
    let y2Total = 0;
    let r4Total = 0;
    const addSlice = (y0: number, a: number, b: number, c0: number, c1: number, c2: number): void => {
        if (b <= a) return;
        const p = (n: number) => (b ** n - a ** n) / n;
        const d1 = p(1), d2 = p(2), d3 = p(3), d4 = p(4), d5 = p(5);
        const m0 = c0 * d1 + c1 * d2 + c2 * d3;
        const m1 = c0 * d2 + c1 * d3 + c2 * d4;
        const m2 = c0 * d3 + c1 * d4 + c2 * d5;
        m0Total += m0;
        y1Total += y0 * m0 + m1;
        y2Total += y0 * y0 * m0 + 2 * y0 * m1 + m2;
        r4Total +=
            c0 * c0 * d1 +
            2 * c0 * c1 * d2 +
            (c1 * c1 + 2 * c0 * c2) * d3 +
            2 * c1 * c2 * d4 +
            c2 * c2 * d5;
    };

    if (height <= Math.abs(dr)) {
        const r = Math.max(radiusBottom, radiusTop);
        const yc = radiusBottom >= radiusTop ? -halfH : halfH;
        addSlice(yc, -r, r, r * r, 0, -1);
    } else {
        const sinT = dr / height;
        const cosT = Math.sqrt(Math.max(0, 1 - sinT * sinT));
        const y1 = -halfH + radiusBottom * sinT;
        const r1 = radiusBottom * cosT;
        const y2 = halfH + radiusTop * sinT;
        const r2 = radiusTop * cosT;

        if (radiusBottom > 0) {
            addSlice(-halfH, -radiusBottom, radiusBottom * sinT, radiusBottom * radiusBottom, 0, -1);
        }
        const L = y2 - y1;
        if (L > 0) {
            const slope = (r2 - r1) / L;
            addSlice(y1, 0, L, r1 * r1, 2 * r1 * slope, slope * slope);
        }
        if (radiusTop > 0) {
            addSlice(halfH, radiusTop * sinT, radiusTop, radiusTop * radiusTop, 0, -1);
        }
    }

    const volume = Math.PI * m0Total;
    const centerY = m0Total > 0 ? y1Total / m0Total : 0;
    const iyy = 0.5 * Math.PI * r4Total;
    const ixx = 0.5 * iyy + Math.PI * y2Total - volume * centerY * centerY;
    return { volume, centerY, ixx, iyy };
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

    if (Math.abs(dr) <= 1e-6 * Math.max(radiusBottom, radiusTop, 1)) {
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
    const sinT = (rBig - rSmall) / height;
    const cosT = Math.sqrt(Math.max(0, 1 - sinT * sinT));

    const halfHCore = 0.5 * height * cosT * cosT;
    const rCore = (rBig - rSmall) * cosT;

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

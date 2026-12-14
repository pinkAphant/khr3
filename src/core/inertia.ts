import * as THREE from "three";
import { type KhrBodySpec, type KhrColliderShape, KhrValidationError } from "./types.js";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

const SCALE_EPS = 1e-4;
const _wsScratch = new THREE.Vector3();
const _one = new THREE.Vector3(1, 1, 1);

function isUnitScalar(v: unknown): boolean {
    return typeof v === "number" && Number.isFinite(v) && Math.abs(v - 1) <= 1e-9;
}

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

export function readFiniteVec3(val: unknown, fieldLabel: string): Vec3Tuple {
    if (!Array.isArray(val) || val.length !== 3 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 3-tuple`);
    }
    return [val[0], val[1], val[2]];
}

export function readUnitQuat(val: unknown, fieldLabel: string): QuatTuple {
    if (!Array.isArray(val) || val.length !== 4 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 4-tuple`);
    }
    const norm = Math.hypot(val[0], val[1], val[2], val[3]);
    if (!(norm > 1e-6))
        throw new KhrValidationError(`Invalid ${fieldLabel}: zero-norm quaternion`);
    return [val[0] / norm, val[1] / norm, val[2] / norm, val[3] / norm];
}

export function assertIdentityWorldScale(obj: THREE.Object3D, nodeName: string): void {
    obj.getWorldScale(_wsScratch);
    if (
        !Number.isFinite(_wsScratch.x) || !Number.isFinite(_wsScratch.y) || !Number.isFinite(_wsScratch.z) ||
        Math.abs(_wsScratch.x - 1) > SCALE_EPS || Math.abs(_wsScratch.y - 1) > SCALE_EPS || Math.abs(_wsScratch.z - 1) > SCALE_EPS
    ) {
        throw new KhrValidationError(
            `Non-identity world scale [${_wsScratch.x.toFixed(4)}, ${_wsScratch.y.toFixed(4)}, ${_wsScratch.z.toFixed(4)}] on "${nodeName}"; bake scale=[1,1,1]`,
        );
    }
    const ls = obj.scale;
    if (
        !Number.isFinite(ls.x) || !Number.isFinite(ls.y) || !Number.isFinite(ls.z) ||
        Math.abs(ls.x - 1) > SCALE_EPS || Math.abs(ls.y - 1) > SCALE_EPS || Math.abs(ls.z - 1) > SCALE_EPS
    ) {
        throw new KhrValidationError(`Non-identity local scale [${ls.x.toFixed(4)}, ${ls.y.toFixed(4)}, ${ls.z.toFixed(4)}] on "${nodeName}"; bake scale=[1,1,1]`);
    }
}

export function assertSceneIdentityWorldScale(root: THREE.Object3D): void {
    root.updateMatrixWorld(true);
    root.traverse((child) => {
        assertIdentityWorldScale(child, child.name || (child === root ? "gltf.scene" : "unnamed_node"));
    });
}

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

export function extractMeshColliderShape(targetObj: THREE.Object3D, meshNodeName: string, convexHull: boolean): KhrColliderShape {
    assertIdentityWorldScale(targetObj, meshNodeName);
    const invOwner = targetObj.matrixWorld.clone().invert();
    const rel = new THREE.Matrix4();
    const v = new THREE.Vector3();
    const verts: number[] = [];
    const indices: number[] = [];
    targetObj.traverse((child) => {
        const mesh = child as THREE.Mesh;
        if (!mesh.isMesh || !mesh.geometry)
            return;
        assertIdentityWorldScale(mesh, mesh.name || meshNodeName);
        const posAttr = mesh.geometry.getAttribute("position");
        if (!posAttr || posAttr.count === 0)
            return;
        rel.multiplyMatrices(invOwner, mesh.matrixWorld);
        const base = verts.length / 3;
        for (let i = 0; i < posAttr.count; i++) {
            v.fromBufferAttribute(posAttr, i).applyMatrix4(rel);
            if (!Number.isFinite(v.x) || !Number.isFinite(v.y) || !Number.isFinite(v.z)) {
                throw new KhrValidationError(`Non-finite vertex in collider mesh "${meshNodeName}"`);
            }
            verts.push(v.x, v.y, v.z);
        }
        const idx = mesh.geometry.getIndex();
        if (idx) {
            for (let i = 0; i < idx.count; i++)
                indices.push(base + idx.getX(i));
        }
        else {
            for (let i = 0; i < posAttr.count; i++)
                indices.push(base + i);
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

export function computeAssemblyMassAndCom(bodies: readonly KhrBodySpec[]): {
    totalDynamicMass: number;
    centerOfMass: Vec3Tuple;
} {
    let totalDynamicMass = 0, mx = 0, my = 0, mz = 0;
    const q = new THREE.Quaternion();
    const c = new THREE.Vector3();
    for (const b of bodies) {
        if (b.isKinematic)
            continue;
        totalDynamicMass += b.mass;
        c.fromArray(b.centerOfMass).applyQuaternion(q.fromArray(b.localQuaternion));
        mx += (b.localPosition[0] + c.x) * b.mass;
        my += (b.localPosition[1] + c.y) * b.mass;
        mz += (b.localPosition[2] + c.z) * b.mass;
    }
    return {
        totalDynamicMass,
        centerOfMass: totalDynamicMass > 0 ? [mx / totalDynamicMass, my / totalDynamicMass, mz / totalDynamicMass] : [0, 0, 0],
    };
}

export function bodyPoseMatrix(body: KhrBodySpec, target = new THREE.Matrix4()): THREE.Matrix4 {
    return target.compose(
        new THREE.Vector3().fromArray(body.localPosition),
        new THREE.Quaternion().fromArray(body.localQuaternion),
        _one,
    );
}

export function isLiveRapierBody(
    world: { getRigidBody(handle: number): unknown },
    rb: { readonly handle: number } | null | undefined,
): boolean {
    if (!rb)
        return false;
    return world.getRigidBody(rb.handle) === rb;
}

export function isLiveRapierCollider(
    world: { getCollider(handle: number): unknown },
    col: { readonly handle: number } | null | undefined,
): boolean {
    if (!col)
        return false;
    return world.getCollider(col.handle) === col;
}

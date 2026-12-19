import * as THREE from "three";
import {
    KhrValidationError,
    type KhrColliderShape,
    type KhrCombineMode,
    type KhrJointSpec,
} from "@khr3/core";

export {
    KhrValidationError,
    PINNED_KHR_SPECS,
    type QuatTuple,
    type Vec3Tuple,
} from "@khr3/core";

export const COMBINE_MODES = new Set<KhrCombineMode>(["average", "minimum", "maximum", "multiply"]);
export const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);
export const isFiniteNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
export const isPosNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v > 0;
export const isNonNegNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v >= 0;

export function exportJointKind(
    kind: KhrJointSpec["kind"],
    nodeName: string,
): "revolute" | "prismatic" | "fixed" | "spherical" {
    if (kind === "generic") {
        throw new KhrValidationError(`exportKhrGlb: generic joint on "${nodeName}" is not a KHR joint kind`);
    }
    return kind;
}

export function optFiniteNum(v: unknown, label: string, nonNeg = false): number | undefined {
    if (v === undefined)
        return undefined;
    if (!isFiniteNum(v) || (nonNeg && v < 0)) {
        throw new KhrValidationError(`Invalid ${label}: expected finite number${nonNeg ? " >= 0" : ""}`);
    }
    return v;
}

export function computeRelativePose(ownerObj: THREE.Object3D, childObj: THREE.Object3D): {
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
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

export function extractMeshColliderShape(
    targetObj: THREE.Object3D,
    meshNodeName: string,
    convexHull: boolean,
    meshOnly?: ReadonlySet<THREE.Object3D>,
): KhrColliderShape {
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

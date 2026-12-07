import * as THREE from "three";
import { type KhrAssetBundle, KhrValidationError } from "./types.js";

export type SiSourceUnit = "m" | "cm" | "mm" | "dm" | "km" | "in" | "ft";
export type SiUnitConfidence = "explicit" | "exact";

export interface SiExtentRange {
    min: number;
    max: number;
}

export interface SiGateOptions {
    /**
     * When `true`, normalizes `root` (`[0,0,0]` pos/rot, `[1,1,1]` scale) and bakes all node scales
     * into geometry vertices & child positions while preserving child pivots. Defaults to `false`.
     */
    bake?: boolean;
    /**
     * When `true` alongside `bake`, translates `root`'s direct children (or single leaf mesh) so its
     * X/Z center sits at `0` and its bottom (`box.min.y`) sits at `y = 0`. Defaults to `true` when baking.
     */
    groundAndCenter?: boolean;
    /**
     * Explicit authored source unit (`mm`, `cm`, `dm`, `m`, `km`, `in`, `ft`). Applies its exact SI
     * multiplier with `unitConfidence: "explicit"` (implies `bake: true` unless `bake: false`).
     */
    sourceUnit?: SiSourceUnit;
    /**
     * When `true` on static unskinned hierarchies without sockets/joints/bones, bakes all descendant
     * node transforms into geometry vertices and resets every node to `[0,0,0]`/`[1,1,1]`. Defaults to `false`.
     */
    flattenHierarchy?: boolean;
    /**
     * Optional animation clips bound to `root`. Targeted nodes are treated as animated (subject to
     * shear/non-uniform scale rejection) and `.position` translation tracks are scaled on explicit SI bake.
     */
    animationClips?: readonly THREE.AnimationClip[];
}

export interface SiGateResult {
    valid: boolean;
    sizeM: [number, number, number];
    scaleApplied: number;
    worldScaleFactor: number;
    maxDescendantScaleBaked: number;
    detectedUnit: SiSourceUnit | null;
    unitConfidence: SiUnitConfidence;
    issues: string[];
}

const SCALE_TOLERANCE = 1e-4;
const SHEAR_TOLERANCE = 1e-5;
const NON_UNIFORM_TOLERANCE = 1e-4;

const SOURCE_UNIT_FACTORS: Readonly<Record<SiSourceUnit, number>> = {
    mm: 0.001,
    cm: 0.01,
    dm: 0.1,
    m: 1,
    km: 1000,
    in: 0.0254,
    ft: 0.3048,
};

function isObjRecord(v: unknown): v is Record<string, unknown> {
    return typeof v === "object" && v !== null && !Array.isArray(v);
}

function hasKhrJointMetadata(obj: THREE.Object3D): boolean {
    const ud = obj.userData as Record<string, unknown> | undefined;
    if (!ud)
        return false;
    if (ud.khrJoint !== undefined)
        return true;
    if (isObjRecord(ud.KHR_physics_rigid_bodies) && ud.KHR_physics_rigid_bodies.joint !== undefined)
        return true;
    if (isObjRecord(ud.gltfExtensions) && isObjRecord(ud.gltfExtensions.KHR_physics_rigid_bodies) && ud.gltfExtensions.KHR_physics_rigid_bodies.joint !== undefined)
        return true;
    return false;
}

function hasRotorMetadata(obj: THREE.Object3D): boolean {
    const ud = obj.userData as Record<string, unknown> | undefined;
    if (!ud)
        return false;
    if (ud.ecctrlWheel !== undefined || ud.ecctrlPropeller !== undefined)
        return true;
    if (ud.OMI_vehicle_wheel !== undefined || ud.OMI_vehicle_thruster !== undefined)
        return true;
    if (isObjRecord(ud.gltfExtensions) && (
        ud.gltfExtensions.OMI_vehicle_wheel !== undefined ||
        ud.gltfExtensions.OMI_vehicle_thruster !== undefined
    )) {
        return true;
    }
    return false;
}

function isArticulatedOrTaggedNode(obj: THREE.Object3D): boolean {
    if ((obj as THREE.SkinnedMesh).isSkinnedMesh || (obj as THREE.Bone).isBone)
        return true;
    if (/^(?:socket|ik|seat)_/i.test(obj.name) || /^seat$/i.test(obj.name))
        return true;
    if (hasRotorMetadata(obj) || hasKhrJointMetadata(obj))
        return true;
    const ud = obj.userData as Record<string, unknown> | undefined;
    if (ud && ud.khrBundle !== undefined)
        return true;
    const gltfExts = (ud?.gltfExtensions ?? null) as Record<string, unknown> | null;
    if (gltfExts && gltfExts.KHR_physics_rigid_bodies !== undefined)
        return true;
    return false;
}

function hasArticulatedOrTaggedSubtree(root: THREE.Object3D): boolean {
    let found = false;
    root.traverse((node) => {
        if (found)
            return;
        if (node !== root && isArticulatedOrTaggedNode(node))
            found = true;
    });
    return found;
}

function parseTrackTarget(trackName: string): { nodeName: string | undefined; propertyName: string } {
    try {
        const parsed = THREE.PropertyBinding.parseTrackName(trackName) as {
            nodeName?: string;
            propertyName?: string;
        };
        return {
            nodeName: parsed.nodeName,
            propertyName: parsed.propertyName ?? "",
        };
    }
    catch {
        const dotIdx = trackName.lastIndexOf(".");
        if (dotIdx <= 0) {
            return { nodeName: undefined, propertyName: dotIdx === 0 ? trackName.slice(1) : "" };
        }
        const pathPart = trackName.slice(0, dotIdx);
        const slashIdx = pathPart.lastIndexOf("/");
        return {
            nodeName: slashIdx >= 0 ? pathPart.slice(slashIdx + 1) : pathPart,
            propertyName: trackName.slice(dotIdx + 1),
        };
    }
}

function resolveTrackTargetNodes(root: THREE.Object3D, nodeName: string | undefined): THREE.Object3D[] {
    if (!nodeName)
        return [root];
    const matches: THREE.Object3D[] = [];
    const sanitized = THREE.PropertyBinding.sanitizeNodeName(nodeName);
    root.traverse((node) => {
        if (
            node.name === nodeName ||
            THREE.PropertyBinding.sanitizeNodeName(node.name) === sanitized ||
            node.uuid === nodeName
        ) {
            matches.push(node);
        }
    });
    if (matches.length === 0) {
        const fallback = THREE.PropertyBinding.findNode(root, nodeName) as THREE.Object3D | null;
        if (fallback && typeof (fallback as THREE.Object3D).traverse === "function")
            matches.push(fallback);
    }
    return matches;
}

function collectKinematicSensitiveNodes(
    root: THREE.Object3D,
    animationClips?: readonly THREE.AnimationClip[],
): Set<THREE.Object3D> {
    const sensitive = new Set<THREE.Object3D>();
    root.traverse((node) => {
        if ((node as THREE.Bone).isBone || (node as THREE.SkinnedMesh).isSkinnedMesh) {
            sensitive.add(node);
        }
        if ((node as THREE.SkinnedMesh).isSkinnedMesh && (node as THREE.SkinnedMesh).skeleton) {
            for (const bone of (node as THREE.SkinnedMesh).skeleton.bones) {
                if (bone)
                    sensitive.add(bone);
            }
        }
        if (hasKhrJointMetadata(node) || hasRotorMetadata(node)) {
            sensitive.add(node);
        }
        const bundle = (node.userData as Record<string, unknown> | undefined)?.khrBundle as KhrAssetBundle | undefined;
        if (bundle && Array.isArray(bundle.bodies)) {
            for (const body of bundle.bodies) {
                if (body?.joint && body.object)
                    sensitive.add(body.object);
            }
        }
    });

    if (animationClips) {
        for (const clip of animationClips) {
            for (const track of clip.tracks) {
                const { nodeName } = parseTrackTarget(track.name);
                for (const target of resolveTrackTargetNodes(root, nodeName))
                    sensitive.add(target);
            }
        }
    }
    return sensitive;
}

function measureMatrixShearAndNonUniformity(matrix: THREE.Matrix4): {
    sigma: number;
    nu: number;
    singular: boolean;
} {
    const e = matrix.elements;
    const c0x = e[0], c0y = e[1], c0z = e[2];
    const c1x = e[4], c1y = e[5], c1z = e[6];
    const c2x = e[8], c2y = e[9], c2z = e[10];

    const n0 = Math.hypot(c0x, c0y, c0z);
    const n1 = Math.hypot(c1x, c1y, c1z);
    const n2 = Math.hypot(c2x, c2y, c2z);
    if (
        !Number.isFinite(n0) || !Number.isFinite(n1) || !Number.isFinite(n2) ||
        Math.min(n0, n1, n2) <= 1e-12
    ) {
        return { sigma: Number.POSITIVE_INFINITY, nu: Number.POSITIVE_INFINITY, singular: true };
    }

    const s01 = Math.abs(c0x * c1x + c0y * c1y + c0z * c1z) / (n0 * n1);
    const s02 = Math.abs(c0x * c2x + c0y * c2y + c0z * c2z) / (n0 * n2);
    const s12 = Math.abs(c1x * c2x + c1y * c2y + c1z * c2z) / (n1 * n2);
    const sigma = Math.max(s01, s02, s12);
    const maxLen = Math.max(n0, n1, n2);
    const minLen = Math.min(n0, n1, n2);
    const nu = (maxLen - minLen) / maxLen;
    return { sigma, nu, singular: false };
}

function assertNoKinematicShearOrNonUniformScale(
    root: THREE.Object3D,
    sensitive: ReadonlySet<THREE.Object3D>,
): void {
    root.updateMatrixWorld(true);
    root.traverse((node) => {
        if (!sensitive.has(node))
            return;
        const { sigma, nu, singular } = measureMatrixShearAndNonUniformity(node.matrixWorld);
        const label = node.name || "unnamed";
        if (singular) {
            throw new KhrValidationError(
                `Node "${label}" has singular/zero world transform matrix affecting articulated/skinned/rotor/animated kinematics`,
            );
        }
        if (sigma > SHEAR_TOLERANCE) {
            throw new KhrValidationError(
                `Shear defect sigma=${sigma.toExponential(3)} (> ${SHEAR_TOLERANCE}) on articulated/skinned/rotor/animated node "${label}"`,
            );
        }
        if (nu > NON_UNIFORM_TOLERANCE) {
            throw new KhrValidationError(
                `Non-uniform world scale nu=${nu.toExponential(3)} (> ${NON_UNIFORM_TOLERANCE}) on articulated/skinned/rotor/animated node "${label}"`,
            );
        }
    });
}

function resolveExplicitUnit(
    maxExtent: number,
    range: SiExtentRange,
    sourceUnit?: SiSourceUnit,
): { factor: number; detectedUnit: SiSourceUnit | null; unitConfidence: SiUnitConfidence } {
    if (sourceUnit !== undefined) {
        if (!Object.hasOwn(SOURCE_UNIT_FACTORS, sourceUnit)) {
            throw new KhrValidationError(`Unsupported SI sourceUnit "${String(sourceUnit)}"`);
        }
        return {
            factor: SOURCE_UNIT_FACTORS[sourceUnit],
            detectedUnit: sourceUnit,
            unitConfidence: "explicit",
        };
    }
    const inRange =
        maxExtent > 0 &&
        range.max > 0 &&
        range.min <= range.max &&
        maxExtent >= range.min &&
        maxExtent <= range.max;
    return {
        factor: 1,
        detectedUnit: inRange ? "m" : null,
        unitConfidence: "exact",
    };
}

function measureMaxDescendantScale(root: THREE.Object3D): number {
    let worstDev = 0;
    let worstScale = 1;
    root.traverse((node) => {
        if (node === root)
            return;
        for (const s of [node.scale.x, node.scale.y, node.scale.z]) {
            const dev = Math.abs(s - 1);
            if (dev > worstDev) {
                worstDev = dev;
                worstScale = s;
            }
        }
    });
    return worstDev > SCALE_TOLERANCE ? worstScale : 1;
}

function flipGeometryWinding(geometry: THREE.BufferGeometry): void {
    const idx = geometry.getIndex();
    if (idx) {
        const arr = idx.array as Uint16Array | Uint32Array;
        for (let i = 0; i + 2 < arr.length; i += 3) {
            const tmp = arr[i + 1];
            arr[i + 1] = arr[i + 2];
            arr[i + 2] = tmp;
        }
        idx.needsUpdate = true;
        return;
    }
    for (const attr of Object.values(geometry.attributes)) {
        const itemSize = attr.itemSize;
        const arr = attr.array as Float32Array;
        const vertCount = attr.count;
        for (let v = 0; v + 2 < vertCount; v += 3) {
            const i1 = (v + 1) * itemSize;
            const i2 = (v + 2) * itemSize;
            for (let k = 0; k < itemSize; k++) {
                const tmp = arr[i1 + k];
                arr[i1 + k] = arr[i2 + k];
                arr[i2 + k] = tmp;
            }
        }
        attr.needsUpdate = true;
    }
}

function bakeMatrixIntoMeshGeometry(
    mesh: THREE.Mesh,
    matrix: THREE.Matrix4,
    clonedMap: Map<THREE.Mesh, THREE.BufferGeometry>,
): void {
    if (!mesh.geometry)
        return;
    let geo = clonedMap.get(mesh);
    if (!geo) {
        geo = mesh.geometry.clone();
        clonedMap.set(mesh, geo);
    }
    mesh.geometry = geo;

    const pos = geo.getAttribute("position");
    if (pos) {
        const v = new THREE.Vector3();
        for (let i = 0; i < pos.count; i++) {
            v.fromBufferAttribute(pos, i).applyMatrix4(matrix);
            pos.setXYZ(i, v.x, v.y, v.z);
        }
        pos.needsUpdate = true;
    }

    const nrm = geo.getAttribute("normal");
    if (nrm) {
        const nMat = new THREE.Matrix3().getNormalMatrix(matrix);
        const n = new THREE.Vector3();
        for (let i = 0; i < nrm.count; i++) {
            n.fromBufferAttribute(nrm, i).applyMatrix3(nMat);
            if (n.lengthSq() > 1e-12)
                n.normalize();
            nrm.setXYZ(i, n.x, n.y, n.z);
        }
        nrm.needsUpdate = true;
    }

    if (matrix.determinant() < 0)
        flipGeometryWinding(geo);

    if (!(mesh as THREE.SkinnedMesh).isSkinnedMesh) {
        geo.computeBoundingBox();
        geo.computeBoundingSphere();
    }
}

function resetNodeLocalTransform(node: THREE.Object3D): void {
    node.position.set(0, 0, 0);
    node.quaternion.set(0, 0, 0, 1);
    node.scale.set(1, 1, 1);
    node.updateMatrix();
}

interface SkinnedMeshSnapshot {
    mesh: THREE.SkinnedMesh;
    oldMeshWorld: THREE.Matrix4;
    oldBindMatrix: THREE.Matrix4;
    localBakeMatrix: THREE.Matrix4;
}

function isIdentityMatrix4(m: THREE.Matrix4, eps = 1e-7): boolean {
    const e = m.elements;
    return (
        Math.abs(e[0] - 1) <= eps && Math.abs(e[4]) <= eps && Math.abs(e[8]) <= eps && Math.abs(e[12]) <= eps &&
        Math.abs(e[1]) <= eps && Math.abs(e[5] - 1) <= eps && Math.abs(e[9]) <= eps && Math.abs(e[13]) <= eps &&
        Math.abs(e[2]) <= eps && Math.abs(e[6]) <= eps && Math.abs(e[10] - 1) <= eps && Math.abs(e[14]) <= eps &&
        Math.abs(e[3]) <= eps && Math.abs(e[7]) <= eps && Math.abs(e[11]) <= eps && Math.abs(e[15] - 1) <= eps
    );
}

function extractRigidMatrix4(worldOld: THREE.Matrix4): THREE.Matrix4 {
    const e = worldOld.elements;
    const c0 = new THREE.Vector3(e[0], e[1], e[2]);
    const c1 = new THREE.Vector3(e[4], e[5], e[6]);
    const c2 = new THREE.Vector3(e[8], e[9], e[10]);
    const det3 = c0.dot(new THREE.Vector3().crossVectors(c1, c2));
    if (det3 < 0)
        c0.negate();

    const e0 = c0.lengthSq() > 1e-18 ? c0.clone().normalize() : new THREE.Vector3(1, 0, 0);
    const u1 = c1.clone().addScaledVector(e0, -c1.dot(e0));
    let e1: THREE.Vector3;
    if (u1.lengthSq() > 1e-18) {
        e1 = u1.normalize();
    }
    else {
        const fallback = Math.abs(e0.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
        e1 = fallback.addScaledVector(e0, -fallback.dot(e0)).normalize();
    }
    const e2 = new THREE.Vector3().crossVectors(e0, e1).normalize();

    const out = new THREE.Matrix4().makeBasis(e0, e1, e2);
    out.setPosition(e[12], e[13], e[14]);
    return out;
}

function syncSkinnedMeshesAfterNormalize(
    snapshots: readonly SkinnedMeshSnapshot[],
    oldBoneInversesBySkeleton: ReadonlyMap<THREE.Skeleton, THREE.Matrix4[]>,
    tWorld: THREE.Matrix4,
    tPreWorld?: THREE.Matrix4,
    rootObj?: THREE.Object3D,
): void {
    if (snapshots.length === 0)
        return;
    const processedSkeletons = new Set<THREE.Skeleton>();
    const one = new THREE.Vector3(1, 1, 1);

    for (const snap of snapshots) {
        const { mesh, oldMeshWorld, oldBindMatrix, localBakeMatrix } = snap;
        const tForMesh = rootObj && mesh === rootObj && tPreWorld ? tPreWorld : tWorld;
        const sMeshInv = localBakeMatrix.clone().invert();
        const tBind = mesh.bindMode === THREE.AttachedBindMode
            ? tForMesh.clone().multiply(oldMeshWorld).multiply(oldBindMatrix.clone().invert())
            : tForMesh.clone();

        const skel = mesh.skeleton;
        if (skel && !processedSkeletons.has(skel)) {
            processedSkeletons.add(skel);
            const origInverses = oldBoneInversesBySkeleton.get(skel) ?? skel.boneInverses.map((m) => m.clone());
            const pos = new THREE.Vector3();
            const quat = new THREE.Quaternion();
            const scl = new THREE.Vector3();
            for (let j = 0; j < skel.boneInverses.length; j++) {
                const rawBoneBind = origInverses[j].clone().invert().premultiply(tWorld);
                const rigidBoneBind = extractRigidMatrix4(rawBoneBind);
                rigidBoneBind.decompose(pos, quat, scl);
                rigidBoneBind.compose(pos, quat.normalize(), one);
                skel.boneInverses[j].copy(rigidBoneBind).invert();
            }
        }

        mesh.bindMatrix.copy(tBind).multiply(oldBindMatrix).multiply(sMeshInv);
        mesh.bindMatrixInverse.copy(mesh.bindMatrix).invert();
        mesh.updateMatrixWorld(true);
        mesh.computeBoundingBox();
        mesh.computeBoundingSphere();
    }
}

function bakeStaticHierarchy(
    root: THREE.Object3D,
    uniformAutoScale: number,
    groundAndCenter: boolean,
): number {
    root.updateMatrixWorld(true);
    const invParent = root.parent ? root.parent.matrixWorld.clone().invert() : new THREE.Matrix4();
    const preScaleMat = new THREE.Matrix4().makeScale(uniformAutoScale, uniformAutoScale, uniformAutoScale);
    const clonedGeos = new Map<THREE.Mesh, THREE.BufferGeometry>();

    const leafScales: number[] = [];
    const worldScaleScratch = new THREE.Vector3();
    const nodeMatrices = new Map<THREE.Object3D, THREE.Matrix4>();
    root.traverse((node) => {
        const mesh = node as THREE.Mesh;
        if (mesh.isMesh && mesh.geometry) {
            mesh.getWorldScale(worldScaleScratch);
            leafScales.push(
                ((Math.abs(worldScaleScratch.x) + Math.abs(worldScaleScratch.y) + Math.abs(worldScaleScratch.z)) / 3) *
                    uniformAutoScale,
            );
            const m = new THREE.Matrix4().multiplyMatrices(preScaleMat, invParent).multiply(mesh.matrixWorld);
            nodeMatrices.set(mesh, m);
        }
    });

    for (const [node, mat] of nodeMatrices) {
        bakeMatrixIntoMeshGeometry(node as THREE.Mesh, mat, clonedGeos);
    }

    root.traverse((node) => {
        resetNodeLocalTransform(node);
    });
    root.updateMatrixWorld(true);

    if (groundAndCenter) {
        const bakedBox = new THREE.Box3().setFromObject(root);
        if (!bakedBox.isEmpty() && Number.isFinite(bakedBox.min.x)) {
            const centerX = 0.5 * (bakedBox.min.x + bakedBox.max.x);
            const centerZ = 0.5 * (bakedBox.min.z + bakedBox.max.z);
            const offsetMat = new THREE.Matrix4().makeTranslation(-centerX, -bakedBox.min.y, -centerZ);
            const seenGeos = new Set<THREE.BufferGeometry>();
            root.traverse((node) => {
                const mesh = node as THREE.Mesh;
                if (!mesh.isMesh || !mesh.geometry || seenGeos.has(mesh.geometry))
                    return;
                seenGeos.add(mesh.geometry);
                mesh.geometry.applyMatrix4(offsetMat);
                mesh.geometry.computeBoundingBox();
                mesh.geometry.computeBoundingSphere();
            });
            root.updateMatrixWorld(true);
        }
    }

    if (leafScales.length === 0)
        return uniformAutoScale;
    return leafScales.reduce((a, b) => a + b, 0) / leafScales.length;
}

function bakeNormalizedHierarchy(
    root: THREE.Object3D,
    uniformAutoScale: number,
    groundAndCenter: boolean,
): number {
    root.updateMatrixWorld(true);
    const parentWorld = root.parent ? root.parent.matrixWorld.clone() : new THREE.Matrix4();
    const invParentWorld = parentWorld.clone().invert();

    const oldBoneInversesBySkeleton = new Map<THREE.Skeleton, THREE.Matrix4[]>();
    const preSkinnedMeta = new Map<THREE.SkinnedMesh, { oldMeshWorld: THREE.Matrix4; oldBindMatrix: THREE.Matrix4 }>();
    root.traverse((node) => {
        const sm = node as THREE.SkinnedMesh;
        if (sm.isSkinnedMesh) {
            preSkinnedMeta.set(sm, {
                oldMeshWorld: sm.matrixWorld.clone(),
                oldBindMatrix: sm.bindMatrix.clone(),
            });
            if (sm.skeleton && !oldBoneInversesBySkeleton.has(sm.skeleton)) {
                oldBoneInversesBySkeleton.set(
                    sm.skeleton,
                    sm.skeleton.boneInverses.map((m) => m.clone()),
                );
            }
        }
    });

    const clonedGeos = new Map<THREE.Mesh, THREE.BufferGeometry>();
    const rootQuat = root.quaternion.clone().normalize();
    const rootPos = root.position.clone();
    const rootScale = root.scale.clone().multiplyScalar(uniformAutoScale);
    const sAutoMat = new THREE.Matrix4().makeScale(uniformAutoScale, uniformAutoScale, uniformAutoScale);
    const leafScales: number[] = [];
    const skinnedSnapshots: SkinnedMeshSnapshot[] = [];

    const isSingleRootLeafMesh =
        (root as THREE.Mesh).isMesh &&
        !(root as THREE.SkinnedMesh).isSkinnedMesh &&
        root.children.length === 0;

    if (isSingleRootLeafMesh) {
        leafScales.push((Math.abs(rootScale.x) + Math.abs(rootScale.y) + Math.abs(rootScale.z)) / 3);
        const leafMat = new THREE.Matrix4().compose(
            rootPos.clone().multiplyScalar(uniformAutoScale),
            rootQuat,
            rootScale,
        );
        if (!isIdentityMatrix4(leafMat)) {
            bakeMatrixIntoMeshGeometry(root as THREE.Mesh, leafMat, clonedGeos);
        }
        resetNodeLocalTransform(root);
        root.updateMatrixWorld(true);
    }
    else {
        const oldRootRelByNode = new Map<THREE.Object3D, THREE.Matrix4>();
        const newRootRelByNode = new Map<THREE.Object3D, THREE.Matrix4>();
        const worldScaleScratch = new THREE.Vector3();
        const preRootToOld = new THREE.Matrix4().multiplyMatrices(sAutoMat, invParentWorld);

        root.traverse((node) => {
            const wOld = new THREE.Matrix4().multiplyMatrices(preRootToOld, node.matrixWorld);
            oldRootRelByNode.set(node, wOld);
            if (node === root) {
                newRootRelByNode.set(node, new THREE.Matrix4());
            }
            else {
                newRootRelByNode.set(node, extractRigidMatrix4(wOld));
            }
            const mesh = node as THREE.Mesh;
            if ((mesh.isMesh && mesh.geometry) || (node as THREE.Bone).isBone) {
                node.getWorldScale(worldScaleScratch);
                leafScales.push(
                    ((Math.abs(worldScaleScratch.x) + Math.abs(worldScaleScratch.y) + Math.abs(worldScaleScratch.z)) / 3) *
                        uniformAutoScale,
                );
            }
        });

        const applyRigidTree = (node: THREE.Object3D): void => {
            if (node === root) {
                resetNodeLocalTransform(root);
            }
            else {
                const parentRigid = newRootRelByNode.get(node.parent!) ?? new THREE.Matrix4();
                const ownRigid = newRootRelByNode.get(node)!;
                const localRigid = parentRigid.clone().invert().multiply(ownRigid);
                const dummyScale = new THREE.Vector3();
                localRigid.decompose(node.position, node.quaternion, dummyScale);
                node.quaternion.normalize();
                node.scale.set(1, 1, 1);
                node.updateMatrix();
            }

            const mesh = node as THREE.Mesh;
            if (mesh.isMesh && mesh.geometry) {
                const wOld = oldRootRelByNode.get(node)!;
                const wNew = newRootRelByNode.get(node)!;
                const localBake = wNew.clone().invert().multiply(wOld);
                if (!isIdentityMatrix4(localBake)) {
                    bakeMatrixIntoMeshGeometry(mesh, localBake, clonedGeos);
                }
                if ((mesh as THREE.SkinnedMesh).isSkinnedMesh) {
                    const meta = preSkinnedMeta.get(mesh as THREE.SkinnedMesh);
                    if (meta) {
                        skinnedSnapshots.push({
                            mesh: mesh as THREE.SkinnedMesh,
                            oldMeshWorld: meta.oldMeshWorld,
                            oldBindMatrix: meta.oldBindMatrix,
                            localBakeMatrix: localBake,
                        });
                    }
                }
            }

            for (const child of node.children) {
                applyRigidTree(child);
            }
        };

        applyRigidTree(root);
        root.updateMatrixWorld(true);
    }

    const tPreWorld = new THREE.Matrix4().multiplyMatrices(parentWorld, sAutoMat).multiply(invParentWorld);
    syncSkinnedMeshesAfterNormalize(skinnedSnapshots, oldBoneInversesBySkeleton, tPreWorld, tPreWorld, root);

    if (groundAndCenter) {
        const bakedBox = new THREE.Box3().setFromObject(root);
        if (!bakedBox.isEmpty() && Number.isFinite(bakedBox.min.x)) {
            const cx = 0.5 * (bakedBox.min.x + bakedBox.max.x);
            const cz = 0.5 * (bakedBox.min.z + bakedBox.max.z);
            const minY = bakedBox.min.y;
            const offsetMat = new THREE.Matrix4().makeTranslation(-cx, -minY, -cz);
            if (isSingleRootLeafMesh || (root as THREE.SkinnedMesh).isSkinnedMesh) {
                bakeMatrixIntoMeshGeometry(root as THREE.Mesh, offsetMat, clonedGeos);
            }
            if (!isSingleRootLeafMesh) {
                for (const child of root.children) {
                    child.position.x -= cx;
                    child.position.y -= minY;
                    child.position.z -= cz;
                    child.updateMatrix();
                }
            }
            root.updateMatrixWorld(true);
            const tGroundLocal = new THREE.Matrix4().makeTranslation(-cx, -minY, -cz);
            const tWorld = new THREE.Matrix4()
                .multiplyMatrices(parentWorld, tGroundLocal)
                .multiply(sAutoMat)
                .multiply(invParentWorld);
            syncSkinnedMeshesAfterNormalize(skinnedSnapshots, oldBoneInversesBySkeleton, tWorld, tPreWorld, root);
        }
    }

    if (leafScales.length === 0)
        return ((Math.abs(rootScale.x) + Math.abs(rootScale.y) + Math.abs(rootScale.z)) / 3);
    return leafScales.reduce((a, b) => a + b, 0) / leafScales.length;
}

function scaleJointRecord(joint: Record<string, unknown>, scale: number): void {
    if (Math.abs(scale - 1) <= 1e-12)
        return;
    for (const key of ["anchor1", "anchor2"] as const) {
        const anchor = joint[key];
        if (Array.isArray(anchor) && anchor.length === 3 && anchor.every((n) => typeof n === "number" && Number.isFinite(n))) {
            anchor[0] *= scale;
            anchor[1] *= scale;
            anchor[2] *= scale;
        }
    }
    const isPrismatic = joint.kind === "prismatic";
    if (Array.isArray(joint.limits)) {
        if (
            isPrismatic &&
            joint.limits.length === 2 &&
            typeof joint.limits[0] === "number" &&
            typeof joint.limits[1] === "number"
        ) {
            joint.limits[0] *= scale;
            joint.limits[1] *= scale;
        }
        else {
            for (const entry of joint.limits) {
                if (isObjRecord(entry) && Array.isArray(entry.linearAxes)) {
                    if (typeof entry.min === "number" && Number.isFinite(entry.min))
                        entry.min *= scale;
                    if (typeof entry.max === "number" && Number.isFinite(entry.max))
                        entry.max *= scale;
                }
            }
        }
    }
    const scaleDrive = (d: unknown): void => {
        if (!isObjRecord(d))
            return;
        const isLinear = d.type === "linear" || (d.type === undefined && isPrismatic);
        if (!isLinear)
            return;
        if (typeof d.positionTarget === "number" && Number.isFinite(d.positionTarget))
            d.positionTarget *= scale;
        if (typeof d.velocityTarget === "number" && Number.isFinite(d.velocityTarget))
            d.velocityTarget *= scale;
    };
    scaleDrive(joint.drive);
    if (Array.isArray(joint.drives)) {
        for (const d of joint.drives)
            scaleDrive(d);
    }
}

function scaleKhrShapeDimensions(shape: Record<string, unknown>, scale: number): void {
    const type = shape.type;
    if (type === "box" && Array.isArray(shape.size) && shape.size.length === 3) {
        shape.size[0] *= scale;
        shape.size[1] *= scale;
        shape.size[2] *= scale;
    }
    else if (type === "sphere" && typeof shape.radius === "number") {
        shape.radius *= scale;
    }
    else if (type === "cylinder" || type === "capsule") {
        if (typeof shape.height === "number")
            shape.height *= scale;
        if (typeof shape.radiusTop === "number")
            shape.radiusTop *= scale;
        if (typeof shape.radiusBottom === "number")
            shape.radiusBottom *= scale;
    }
    else if (type === "plane") {
        if (typeof shape.sizeX === "number")
            shape.sizeX *= scale;
        if (typeof shape.sizeZ === "number")
            shape.sizeZ *= scale;
    }
    else if ((type === "convexHull" || type === "trimesh") && shape.vertices instanceof Float32Array) {
        const verts = shape.vertices;
        for (let i = 0; i < verts.length; i++)
            verts[i] *= scale;
    }
}

function scaleJointAndBundleMetadata(
    root: THREE.Object3D,
    uniformAutoScale: number,
    oldWorldScaleByNode: ReadonlyMap<THREE.Object3D, number>,
): void {
    root.traverse((node) => {
        const nodeOldScale = oldWorldScaleByNode.get(node) ?? 1;
        const effectiveScale = uniformAutoScale * nodeOldScale;
        const ud = node.userData as Record<string, unknown> | undefined;
        if (!ud)
            return;
        if (isObjRecord(ud.khrJoint))
            scaleJointRecord(ud.khrJoint, effectiveScale);
        if (isObjRecord(ud.KHR_physics_rigid_bodies) && isObjRecord(ud.KHR_physics_rigid_bodies.joint))
            scaleJointRecord(ud.KHR_physics_rigid_bodies.joint, effectiveScale);
        if (isObjRecord(ud.gltfExtensions) && isObjRecord(ud.gltfExtensions.KHR_physics_rigid_bodies) && isObjRecord(ud.gltfExtensions.KHR_physics_rigid_bodies.joint))
            scaleJointRecord(ud.gltfExtensions.KHR_physics_rigid_bodies.joint, effectiveScale);

        const bundle = ud.khrBundle as KhrAssetBundle | undefined;
        if (bundle && Array.isArray(bundle.bodies) && Math.abs(effectiveScale - 1) > 1e-12) {
            const scaleSq = effectiveScale * effectiveScale;
            for (const body of bundle.bodies) {
                body.localPosition[0] *= effectiveScale;
                body.localPosition[1] *= effectiveScale;
                body.localPosition[2] *= effectiveScale;
                body.centerOfMass[0] *= effectiveScale;
                body.centerOfMass[1] *= effectiveScale;
                body.centerOfMass[2] *= effectiveScale;
                body.inertiaDiagonal[0] *= scaleSq;
                body.inertiaDiagonal[1] *= scaleSq;
                body.inertiaDiagonal[2] *= scaleSq;
                if (body.joint)
                    scaleJointRecord(body.joint as unknown as Record<string, unknown>, effectiveScale);
                for (const col of body.colliders) {
                    col.localPosition[0] *= effectiveScale;
                    col.localPosition[1] *= effectiveScale;
                    col.localPosition[2] *= effectiveScale;
                    scaleKhrShapeDimensions(col.shape as unknown as Record<string, unknown>, effectiveScale);
                }
            }
            bundle.centerOfMass[0] *= effectiveScale;
            bundle.centerOfMass[1] *= effectiveScale;
            bundle.centerOfMass[2] *= effectiveScale;
        }
    });
}

function scaleAnimationClipsTranslationTracks(
    root: THREE.Object3D,
    animationClips: readonly THREE.AnimationClip[] | undefined,
    uniformAutoScale: number,
    oldWorldScaleByNode: ReadonlyMap<THREE.Object3D, number>,
): void {
    if (!animationClips || animationClips.length === 0)
        return;
    for (const clip of animationClips) {
        for (const track of clip.tracks) {
            const { nodeName, propertyName } = parseTrackTarget(track.name);
            if (propertyName !== "position")
                continue;
            const targets = resolveTrackTargetNodes(root, nodeName);
            const target = targets[0];
            const parentScale = target && target !== root && target.parent
                ? (oldWorldScaleByNode.get(target.parent) ?? 1)
                : (oldWorldScaleByNode.get(root) ?? 1);
            const factor = uniformAutoScale * parentScale;
            if (Math.abs(factor - 1) <= 1e-12)
                continue;
            const vals = track.values;
            for (let i = 0; i < vals.length; i++)
                vals[i] *= factor;
        }
    }
}

function validateMeshGeometry(mesh: THREE.Mesh, issues: string[]): void {
    const geo = mesh.geometry;
    if (!geo)
        return;
    const label = mesh.name || "unnamed";
    const pos = geo.getAttribute("position");
    if (!pos || pos.count === 0) {
        issues.push(`Mesh "${label}" is missing finite position vertices`);
        return;
    }

    for (let i = 0; i < pos.count; i++) {
        const x = pos.getX(i);
        const y = pos.getY(i);
        const z = pos.getZ(i);
        if (
            !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z) ||
            !Number.isFinite(Math.fround(x)) || !Number.isFinite(Math.fround(y)) || !Number.isFinite(Math.fround(z))
        ) {
            issues.push(`Mesh "${label}" contains non-finite or non-float32 vertex at index ${i}`);
            return;
        }
    }

    const idx = geo.getIndex();
    const triCount = idx ? Math.floor(idx.count / 3) : Math.floor(pos.count / 3);
    if (triCount < 1) {
        issues.push(`Mesh "${label}" has zero triangles`);
        return;
    }

    for (let t = 0; t < triCount; t++) {
        const i0 = idx ? idx.getX(t * 3) : t * 3;
        const i1 = idx ? idx.getX(t * 3 + 1) : t * 3 + 1;
        const i2 = idx ? idx.getX(t * 3 + 2) : t * 3 + 2;
        if (
            i0 < 0 || i1 < 0 || i2 < 0 ||
            i0 >= pos.count || i1 >= pos.count || i2 >= pos.count ||
            i0 === i1 || i1 === i2 || i2 === i0
        ) {
            issues.push(`Mesh "${label}" contains degenerate or out-of-bounds triangle ${t}`);
            return;
        }
        const ax = pos.getX(i0), ay = pos.getY(i0), az = pos.getZ(i0);
        const bx = pos.getX(i1), by = pos.getY(i1), bz = pos.getZ(i1);
        const cx = pos.getX(i2), cy = pos.getY(i2), cz = pos.getZ(i2);
        const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
        const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
        const e3x = cx - bx, e3y = cy - by, e3z = cz - bz;
        const l1Sq = e1x * e1x + e1y * e1y + e1z * e1z;
        const l2Sq = e2x * e2x + e2y * e2y + e2z * e2z;
        const l3Sq = e3x * e3x + e3y * e3y + e3z * e3z;
        const maxEdgeSq = Math.max(l1Sq, l2Sq, l3Sq);
        const nx = e1y * e2z - e1z * e2y;
        const ny = e1z * e2x - e1x * e2z;
        const nz = e1x * e2y - e1y * e2x;
        const crossSq = nx * nx + ny * ny + nz * nz;
        if (!(maxEdgeSq > 1e-24) || crossSq <= 1e-12 * maxEdgeSq * maxEdgeSq) {
            issues.push(`Mesh "${label}" contains degenerate triangle ${t}`);
            return;
        }
    }
}

function isBoxFinite(box: THREE.Box3): boolean {
    return (
        !box.isEmpty() &&
        Number.isFinite(box.min.x) && Number.isFinite(box.min.y) && Number.isFinite(box.min.z) &&
        Number.isFinite(box.max.x) && Number.isFinite(box.max.y) && Number.isFinite(box.max.z)
    );
}

function runExplicitSiGate(
    root: THREE.Object3D,
    expectedExtentM: SiExtentRange,
    uniformFactor: number,
    detectedUnit: SiSourceUnit | null,
    unitConfidence: SiUnitConfidence,
    shouldBake: boolean,
    options?: SiGateOptions,
): SiGateResult {
    const issues: string[] = [];
    if (
        !expectedExtentM ||
        !Number.isFinite(expectedExtentM.min) ||
        !Number.isFinite(expectedExtentM.max) ||
        expectedExtentM.min < 0 ||
        expectedExtentM.max <= 0 ||
        expectedExtentM.min > expectedExtentM.max
    ) {
        issues.push(
            `Invalid expectedExtentM range [${String(expectedExtentM?.min)}, ${String(expectedExtentM?.max)}]`,
        );
    }

    const sensitiveNodes = collectKinematicSensitiveNodes(root, options?.animationClips);
    assertNoKinematicShearOrNonUniformScale(root, sensitiveNodes);

    const initialBox = new THREE.Box3().setFromObject(root);
    if (!isBoxFinite(initialBox)) {
        issues.push("Asset has empty or non-finite bounding box");
        root.traverse((node) => {
            if ((node as THREE.Mesh).isMesh)
                validateMeshGeometry(node as THREE.Mesh, issues);
        });
        return {
            valid: false,
            sizeM: [0, 0, 0],
            scaleApplied: 1,
            worldScaleFactor: 1,
            maxDescendantScaleBaked: 1,
            detectedUnit,
            unitConfidence,
            issues,
        };
    }

    const initialSize = initialBox.getSize(new THREE.Vector3());
    const initialMax = Math.max(initialSize.x, initialSize.y, initialSize.z);
    const descendantScaleBefore = measureMaxDescendantScale(root);

    let scaleApplied = 1;
    let maxDescendantScaleBaked = 1;

    if (shouldBake) {
        const oldWorldScaleByNode = new Map<THREE.Object3D, number>();
        const ws = new THREE.Vector3();
        root.traverse((node) => {
            node.getWorldScale(ws);
            oldWorldScaleByNode.set(node, (Math.abs(ws.x) + Math.abs(ws.y) + Math.abs(ws.z)) / 3);
        });

        const groundAndCenter = options?.groundAndCenter ?? true;
        maxDescendantScaleBaked = descendantScaleBefore;

        if (
            options?.flattenHierarchy &&
            !isArticulatedOrTaggedNode(root) &&
            !hasArticulatedOrTaggedSubtree(root) &&
            (!options.animationClips || options.animationClips.length === 0)
        ) {
            scaleApplied = bakeStaticHierarchy(root, uniformFactor, groundAndCenter);
        }
        else {
            scaleApplied = bakeNormalizedHierarchy(root, uniformFactor, groundAndCenter);
        }

        scaleJointAndBundleMetadata(root, uniformFactor, oldWorldScaleByNode);
        scaleAnimationClipsTranslationTracks(root, options?.animationClips, uniformFactor, oldWorldScaleByNode);
    }

    root.updateMatrixWorld(true);
    assertNoKinematicShearOrNonUniformScale(root, sensitiveNodes);

    const finalBox = new THREE.Box3().setFromObject(root);
    if (!isBoxFinite(finalBox)) {
        issues.push("Asset has empty or non-finite bounding box after normalization");
        return {
            valid: false,
            sizeM: [0, 0, 0],
            scaleApplied,
            worldScaleFactor: 1,
            maxDescendantScaleBaked,
            detectedUnit,
            unitConfidence,
            issues,
        };
    }

    const finalSize = finalBox.getSize(new THREE.Vector3());
    const sizeM: [number, number, number] = [finalSize.x, finalSize.y, finalSize.z];
    const maxExtent = Math.max(sizeM[0], sizeM[1], sizeM[2]);
    const worldScaleFactor = initialMax > 0 ? maxExtent / initialMax : 1;

    if (!(maxExtent > 0)) {
        issues.push("Asset has zero spatial extent");
    }
    else if (
        Number.isFinite(expectedExtentM.min) &&
        Number.isFinite(expectedExtentM.max) &&
        expectedExtentM.min <= expectedExtentM.max &&
        (maxExtent < expectedExtentM.min || maxExtent > expectedExtentM.max)
    ) {
        issues.push(
            `Max SI extent ${maxExtent.toFixed(4)} m is outside expected range [${expectedExtentM.min}, ${expectedExtentM.max}] m`,
        );
    }

    const worldScaleScratch = new THREE.Vector3();
    root.traverse((node) => {
        const label = node.name || "unnamed";
        const ls = node.scale;
        if (
            !Number.isFinite(ls.x) || !Number.isFinite(ls.y) || !Number.isFinite(ls.z) ||
            Math.abs(ls.x - 1) > SCALE_TOLERANCE ||
            Math.abs(ls.y - 1) > SCALE_TOLERANCE ||
            Math.abs(ls.z - 1) > SCALE_TOLERANCE
        ) {
            issues.push(
                `Non-unit local scale [${ls.x.toFixed(4)}, ${ls.y.toFixed(4)}, ${ls.z.toFixed(4)}] on node "${label}"`,
            );
            return;
        }
        node.getWorldScale(worldScaleScratch);
        if (
            !Number.isFinite(worldScaleScratch.x) ||
            !Number.isFinite(worldScaleScratch.y) ||
            !Number.isFinite(worldScaleScratch.z) ||
            Math.abs(worldScaleScratch.x - 1) > SCALE_TOLERANCE ||
            Math.abs(worldScaleScratch.y - 1) > SCALE_TOLERANCE ||
            Math.abs(worldScaleScratch.z - 1) > SCALE_TOLERANCE
        ) {
            issues.push(
                `Non-unit world scale [${worldScaleScratch.x.toFixed(4)}, ${worldScaleScratch.y.toFixed(4)}, ${worldScaleScratch.z.toFixed(4)}] on node "${label}"`,
            );
            return;
        }
        const { sigma, nu, singular } = measureMatrixShearAndNonUniformity(node.matrixWorld);
        if (singular || sigma > SHEAR_TOLERANCE || nu > NON_UNIFORM_TOLERANCE) {
            issues.push(
                `World matrix shear/non-uniformity (sigma=${sigma.toExponential(2)}, nu=${nu.toExponential(2)}) on node "${label}"`,
            );
        }
        if ((node as THREE.Mesh).isMesh) {
            validateMeshGeometry(node as THREE.Mesh, issues);
        }
    });

    return {
        valid: issues.length === 0,
        sizeM,
        scaleApplied,
        worldScaleFactor,
        maxDescendantScaleBaked,
        detectedUnit,
        unitConfidence,
        issues,
    };
}

/**
 * Inspects world `Box3` dimensions in SI metres (`1.0 = 1 m`, `+Y` up, `+Z` forward) against
 * `expectedExtentM`, optionally normalizes `root` (`[0,0,0]` pos/rot, `[1,1,1]` scale) and bakes
 * explicit `sourceUnit` and descendant scales into geometry vertices & child positions while preserving
 * pivots, sockets, joint anchors/limits, animation translation tracks, and `SkinnedMesh` bind matrices.
 */
export function inspectAndNormalizeSiAsset(
    root: THREE.Object3D,
    expectedExtentM: SiExtentRange,
    options?: SiGateOptions,
): SiGateResult {
    root.updateMatrixWorld(true);
    const initialBox = new THREE.Box3().setFromObject(root);
    const initialMax = isBoxFinite(initialBox)
        ? Math.max(...initialBox.getSize(new THREE.Vector3()).toArray())
        : 0;
    const { factor, detectedUnit, unitConfidence } = resolveExplicitUnit(
        initialMax,
        expectedExtentM,
        options?.sourceUnit,
    );
    const shouldBake = Boolean(
        options?.bake ||
        (options?.sourceUnit !== undefined && options?.bake !== false),
    );
    return runExplicitSiGate(
        root,
        expectedExtentM,
        shouldBake ? factor : 1,
        detectedUnit,
        unitConfidence,
        shouldBake,
        options,
    );
}

const UNBOUNDED_SI_EXTENT: SiExtentRange = { min: 0, max: Number.MAX_VALUE };

/** Validates an already-authored SI scene without mutating node transforms or geometry. */
export function validateSiScene(
    root: THREE.Object3D,
    expectedExtentM: SiExtentRange = UNBOUNDED_SI_EXTENT,
    options?: Pick<SiGateOptions, "animationClips">,
): SiGateResult {
    return inspectAndNormalizeSiAsset(root, expectedExtentM, {
        bake: false,
        ...(options?.animationClips ? { animationClips: options.animationClips } : {}),
    });
}

/**
 * Bakes an explicit SI source unit (`mm`, `cm`, `dm`, `m`, `km`, `in`, `ft`) or positive scalar scale
 * factor into geometry vertices and child positions, leaving every node with unit scale `[1, 1, 1]`.
 */
export function bakeExplicitSiTransform(
    root: THREE.Object3D,
    sourceUnitOrScale: SiSourceUnit | number,
    options?: Omit<SiGateOptions, "bake" | "sourceUnit">,
): SiGateResult {
    if (typeof sourceUnitOrScale === "string") {
        return inspectAndNormalizeSiAsset(
            root,
            UNBOUNDED_SI_EXTENT,
            { ...options, bake: true, sourceUnit: sourceUnitOrScale },
        );
    }
    if (!Number.isFinite(sourceUnitOrScale) || sourceUnitOrScale <= 0) {
        throw new KhrValidationError(
            `bakeExplicitSiTransform: expected positive finite scale factor, got ${String(sourceUnitOrScale)}`,
        );
    }
    return runExplicitSiGate(
        root,
        UNBOUNDED_SI_EXTENT,
        sourceUnitOrScale,
        null,
        "explicit",
        true,
        options,
    );
}

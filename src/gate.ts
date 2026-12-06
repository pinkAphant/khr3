import * as THREE from "three";

export type SiSourceUnit = "m" | "cm" | "mm" | "dm" | "km" | "in" | "ft";
export type SiUnitConfidence = "explicit" | "exact" | "metric-heuristic" | "imperial-heuristic" | "clamped";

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
     * When `true`, scales the asset into `[expectedExtentM.min, expectedExtentM.max]` if its max
     * dimension falls outside that range (implies `bake: true`). Defaults to `false`.
     */
    autoScale?: boolean;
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

const SOURCE_UNIT_FACTORS: Readonly<Record<SiSourceUnit, number>> = {
    mm: 0.001,
    cm: 0.01,
    dm: 0.1,
    m: 1,
    km: 1000,
    in: 0.0254,
    ft: 0.3048,
};

const METRIC_CANDIDATES: ReadonlyArray<{ unit: SiSourceUnit | null; factor: number }> = [
    { unit: "mm", factor: 1e-3 },
    { unit: "cm", factor: 1e-2 },
    { unit: "dm", factor: 1e-1 },
    { unit: null, factor: 10 },
    { unit: null, factor: 100 },
    { unit: "km", factor: 1e3 },
];

const IMPERIAL_CANDIDATES: ReadonlyArray<{ unit: SiSourceUnit; factor: number }> = [
    { unit: "in", factor: 0.0254 },
    { unit: "ft", factor: 0.3048 },
];

function isArticulatedOrTaggedNode(obj: THREE.Object3D): boolean {
    if ((obj as THREE.SkinnedMesh).isSkinnedMesh || (obj as THREE.Bone).isBone)
        return true;
    if (/^(?:socket|ik|seat)_/i.test(obj.name) || /^seat$/i.test(obj.name))
        return true;
    const ud = obj.userData as Record<string, unknown> | undefined;
    if (ud && (ud.ecctrlWheel !== undefined || ud.ecctrlPropeller !== undefined || ud.khrBundle !== undefined))
        return true;
    const gltfExts = (ud?.gltfExtensions ?? null) as Record<string, unknown> | null;
    if (gltfExts && (
        gltfExts.KHR_physics_rigid_bodies !== undefined ||
        gltfExts.OMI_vehicle_wheel !== undefined ||
        gltfExts.OMI_vehicle_thruster !== undefined
    )) {
        return true;
    }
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

function resolveAutoScale(
    maxExtent: number,
    range: SiExtentRange,
    sourceUnit?: SiSourceUnit,
): { factor: number; detectedUnit: SiSourceUnit | null; unitConfidence: SiUnitConfidence } {
    if (sourceUnit) {
        return {
            factor: SOURCE_UNIT_FACTORS[sourceUnit],
            detectedUnit: sourceUnit,
            unitConfidence: "explicit",
        };
    }
    if (!(maxExtent > 0) || !(range.max > 0) || range.min > range.max) {
        return { factor: 1, detectedUnit: null, unitConfidence: "exact" };
    }
    if (maxExtent >= range.min && maxExtent <= range.max) {
        return { factor: 1, detectedUnit: "m", unitConfidence: "exact" };
    }
    const mid = 0.5 * (range.min + range.max);
    let bestMetric: { unit: SiSourceUnit | null; factor: number; dist: number } | null = null;
    for (const cand of METRIC_CANDIDATES) {
        const scaled = maxExtent * cand.factor;
        if (scaled >= range.min && scaled <= range.max) {
            const dist = Math.abs(scaled - mid);
            if (!bestMetric || dist < bestMetric.dist)
                bestMetric = { unit: cand.unit, factor: cand.factor, dist };
        }
    }
    if (bestMetric) {
        return {
            factor: bestMetric.factor,
            detectedUnit: bestMetric.unit,
            unitConfidence: "metric-heuristic",
        };
    }
    let bestImperial: { unit: SiSourceUnit; factor: number; dist: number } | null = null;
    for (const cand of IMPERIAL_CANDIDATES) {
        const scaled = maxExtent * cand.factor;
        if (scaled >= range.min && scaled <= range.max) {
            const dist = Math.abs(scaled - mid);
            if (!bestImperial || dist < bestImperial.dist)
                bestImperial = { unit: cand.unit, factor: cand.factor, dist };
        }
    }
    if (bestImperial) {
        return {
            factor: bestImperial.factor,
            detectedUnit: bestImperial.unit,
            unitConfidence: "imperial-heuristic",
        };
    }
    return {
        factor: mid / maxExtent,
        detectedUnit: null,
        unitConfidence: "clamped",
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
): void {
    if (snapshots.length === 0)
        return;
    const processedSkeletons = new Set<THREE.Skeleton>();
    const one = new THREE.Vector3(1, 1, 1);

    for (const snap of snapshots) {
        const { mesh, oldMeshWorld, oldBindMatrix, localBakeMatrix } = snap;
        const sMeshInv = localBakeMatrix.clone().invert();
        const tBind = mesh.bindMode === THREE.AttachedBindMode
            ? tWorld.clone().multiply(oldMeshWorld).multiply(oldBindMatrix.clone().invert())
            : tWorld.clone();

        const skel = mesh.skeleton;
        if (skel && !processedSkeletons.has(skel)) {
            processedSkeletons.add(skel);
            const origInverses = oldBoneInversesBySkeleton.get(skel) ?? skel.boneInverses.map((m) => m.clone());
            const pos = new THREE.Vector3();
            const quat = new THREE.Quaternion();
            const scl = new THREE.Vector3();
            for (let j = 0; j < skel.boneInverses.length; j++) {
                const rawBoneBind = origInverses[j].clone().invert().premultiply(tBind);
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
    syncSkinnedMeshesAfterNormalize(skinnedSnapshots, oldBoneInversesBySkeleton, tPreWorld);

    if (groundAndCenter) {
        const bakedBox = new THREE.Box3().setFromObject(root);
        if (!bakedBox.isEmpty() && Number.isFinite(bakedBox.min.x)) {
            const cx = 0.5 * (bakedBox.min.x + bakedBox.max.x);
            const cz = 0.5 * (bakedBox.min.z + bakedBox.max.z);
            const minY = bakedBox.min.y;
            if (isSingleRootLeafMesh) {
                const offsetMat = new THREE.Matrix4().makeTranslation(-cx, -minY, -cz);
                (root as THREE.Mesh).geometry.applyMatrix4(offsetMat);
                (root as THREE.Mesh).geometry.computeBoundingBox();
                (root as THREE.Mesh).geometry.computeBoundingSphere();
            }
            else {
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
            syncSkinnedMeshesAfterNormalize(skinnedSnapshots, oldBoneInversesBySkeleton, tWorld);
        }
    }

    if (leafScales.length === 0)
        return ((Math.abs(rootScale.x) + Math.abs(rootScale.y) + Math.abs(rootScale.z)) / 3);
    return leafScales.reduce((a, b) => a + b, 0) / leafScales.length;
}

function isBoxFinite(box: THREE.Box3): boolean {
    return (
        !box.isEmpty() &&
        Number.isFinite(box.min.x) && Number.isFinite(box.min.y) && Number.isFinite(box.min.z) &&
        Number.isFinite(box.max.x) && Number.isFinite(box.max.y) && Number.isFinite(box.max.z)
    );
}

/**
 * Inspects world `Box3` dimensions in SI metres (`1.0 = 1 m`, `+Y` up, `+Z` forward) against
 * `expectedExtentM`, optionally normalizes `root` (`[0,0,0]` pos/rot, `[1,1,1]` scale) and bakes
 * descendant scales into geometry vertices & child positions while preserving pivots, sockets,
 * and `SkinnedMesh` bind matrices, and returns validation diagnostics with no visual reference geometry.
 */
export function inspectAndNormalizeSiAsset(
    root: THREE.Object3D,
    expectedExtentM: SiExtentRange,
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

    root.updateMatrixWorld(true);
    const initialBox = new THREE.Box3().setFromObject(root);
    if (!isBoxFinite(initialBox)) {
        issues.push("Asset has empty or non-finite bounding box");
        return {
            valid: false,
            sizeM: [0, 0, 0],
            scaleApplied: 1,
            worldScaleFactor: 1,
            maxDescendantScaleBaked: 1,
            detectedUnit: options?.sourceUnit ?? null,
            unitConfidence: options?.sourceUnit ? "explicit" : "exact",
            issues,
        };
    }

    const initialSize = initialBox.getSize(new THREE.Vector3());
    const initialMax = Math.max(initialSize.x, initialSize.y, initialSize.z);
    const descendantScaleBefore = measureMaxDescendantScale(root);
    const shouldBake = Boolean(
        options?.bake ||
        options?.autoScale ||
        (options?.sourceUnit !== undefined && options?.bake !== false),
    );

    let scaleApplied = 1;
    let maxDescendantScaleBaked = 1;
    let detectedUnit: SiSourceUnit | null = options?.sourceUnit ?? (initialMax >= expectedExtentM.min && initialMax <= expectedExtentM.max ? "m" : null);
    let unitConfidence: SiUnitConfidence = options?.sourceUnit ? "explicit" : "exact";

    if (shouldBake) {
        let autoFactor = 1;
        if (options?.sourceUnit || options?.autoScale) {
            const resolved = resolveAutoScale(initialMax, expectedExtentM, options?.sourceUnit);
            autoFactor = resolved.factor;
            detectedUnit = resolved.detectedUnit;
            unitConfidence = resolved.unitConfidence;
        }
        const groundAndCenter = options?.groundAndCenter ?? true;
        maxDescendantScaleBaked = descendantScaleBefore;

        if (options?.flattenHierarchy && !isArticulatedOrTaggedNode(root) && !hasArticulatedOrTaggedSubtree(root)) {
            scaleApplied = bakeStaticHierarchy(root, autoFactor, groundAndCenter);
        }
        else {
            scaleApplied = bakeNormalizedHierarchy(root, autoFactor, groundAndCenter);
        }
    }

    root.updateMatrixWorld(true);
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
        const ls = node.scale;
        if (
            !Number.isFinite(ls.x) || !Number.isFinite(ls.y) || !Number.isFinite(ls.z) ||
            Math.abs(ls.x - 1) > SCALE_TOLERANCE ||
            Math.abs(ls.y - 1) > SCALE_TOLERANCE ||
            Math.abs(ls.z - 1) > SCALE_TOLERANCE
        ) {
            issues.push(
                `Non-unit local scale [${ls.x.toFixed(4)}, ${ls.y.toFixed(4)}, ${ls.z.toFixed(4)}] on node "${node.name || "unnamed"}"`,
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
                `Non-unit world scale [${worldScaleScratch.x.toFixed(4)}, ${worldScaleScratch.y.toFixed(4)}, ${worldScaleScratch.z.toFixed(4)}] on node "${node.name || "unnamed"}"`,
            );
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

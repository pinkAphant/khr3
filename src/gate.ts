import * as THREE from "three";

export interface SiExtentRange {
    min: number;
    max: number;
}

export interface SiGateOptions {
    /**
     * When `true`, bakes root transform and node scales into geometry vertices so exported nodes
     * have exact `[0, 0, 0]` position/rotation and `[1, 1, 1]` scale. Defaults to `false`.
     */
    bake?: boolean;
    /**
     * When `true` alongside `bake`, translates baked geometry so its X/Z center sits at `0`
     * and its bottom (`box.min.y`) sits at `y = 0` (`+Y` up, `+Z` forward). Defaults to `true` when `bake` is `true`.
     */
    groundAndCenter?: boolean;
    /**
     * When `true`, uniformly scales the asset into `[expectedExtentM.min, expectedExtentM.max]` if its
     * max dimension falls outside that range (implies `bake: true`). Defaults to `false`.
     */
    autoScale?: boolean;
}

export interface SiGateResult {
    valid: boolean;
    sizeM: [number, number, number];
    scaleApplied: number;
    issues: string[];
}

const SCALE_TOLERANCE = 1e-4;
const UNIT_CANDIDATE_SCALES = [1e-3, 1e-2, 1e-1, 1, 10, 100, 1000, 0.0254, 0.3048] as const;

function isArticulatedOrTaggedNode(obj: THREE.Object3D): boolean {
    if ((obj as THREE.SkinnedMesh).isSkinnedMesh)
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

function pickSiScaleFactor(maxExtent: number, range: SiExtentRange): number {
    if (!(maxExtent > 0) || !(range.max > 0) || range.min > range.max)
        return 1;
    if (maxExtent >= range.min && maxExtent <= range.max)
        return 1;
    const mid = 0.5 * (range.min + range.max);
    let bestCandidate: number | null = null;
    let bestDist = Infinity;
    for (const k of UNIT_CANDIDATE_SCALES) {
        const scaled = maxExtent * k;
        if (scaled >= range.min && scaled <= range.max) {
            const dist = Math.abs(scaled - mid);
            if (dist < bestDist) {
                bestDist = dist;
                bestCandidate = k;
            }
        }
    }
    return bestCandidate ?? mid / maxExtent;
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
    clonedMap: Map<THREE.BufferGeometry, THREE.BufferGeometry>,
): void {
    if (!mesh.geometry)
        return;
    let geo = clonedMap.get(mesh.geometry);
    if (!geo) {
        geo = mesh.geometry.clone();
        clonedMap.set(mesh.geometry, geo);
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

    geo.computeBoundingBox();
    geo.computeBoundingSphere();
}

function resetNodeLocalTransform(node: THREE.Object3D): void {
    node.position.set(0, 0, 0);
    node.quaternion.set(0, 0, 0, 1);
    node.scale.set(1, 1, 1);
    node.updateMatrix();
}

function bakeStaticHierarchy(
    root: THREE.Object3D,
    uniformAutoScale: number,
    groundAndCenter: boolean,
): void {
    root.updateMatrixWorld(true);
    const invParent = root.parent ? root.parent.matrixWorld.clone().invert() : new THREE.Matrix4();
    const preScaleMat = new THREE.Matrix4().makeScale(uniformAutoScale, uniformAutoScale, uniformAutoScale);
    const clonedGeos = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();

    const nodeMatrices = new Map<THREE.Object3D, THREE.Matrix4>();
    root.traverse((node) => {
        const mesh = node as THREE.Mesh;
        if (mesh.isMesh && mesh.geometry) {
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
}

function bakeArticulatedHierarchy(
    root: THREE.Object3D,
    uniformAutoScale: number,
    groundAndCenter: boolean,
): void {
    const clonedGeos = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
    const rootQuat = root.quaternion.clone().normalize();
    const rootPos = root.position.clone();
    const rootScale = root.scale.clone().multiplyScalar(uniformAutoScale);

    const propagateNode = (node: THREE.Object3D, parentScale: THREE.Vector3): void => {
        if (node !== root) {
            node.position.multiply(parentScale);
        }
        const localScale = node === root ? rootScale : node.scale.clone();
        const combinedScale = localScale.clone().multiply(parentScale);
        const mesh = node as THREE.Mesh;
        if (mesh.isMesh && mesh.geometry && !(mesh as THREE.SkinnedMesh).isSkinnedMesh) {
            if (
                Math.abs(combinedScale.x - 1) > 1e-7 ||
                Math.abs(combinedScale.y - 1) > 1e-7 ||
                Math.abs(combinedScale.z - 1) > 1e-7
            ) {
                bakeMatrixIntoMeshGeometry(
                    mesh,
                    new THREE.Matrix4().makeScale(combinedScale.x, combinedScale.y, combinedScale.z),
                    clonedGeos,
                );
            }
        }
        node.scale.set(1, 1, 1);
        node.updateMatrix();
        for (const child of node.children) {
            propagateNode(child, combinedScale);
        }
    };

    propagateNode(root, new THREE.Vector3(1, 1, 1));

    const rootOffsetMat = new THREE.Matrix4().compose(
        rootPos.clone().multiplyScalar(uniformAutoScale),
        rootQuat,
        new THREE.Vector3(1, 1, 1),
    );
    if ((root as THREE.Mesh).isMesh && (root as THREE.Mesh).geometry) {
        bakeMatrixIntoMeshGeometry(root as THREE.Mesh, rootOffsetMat, clonedGeos);
    }
    else {
        for (const child of root.children) {
            child.updateMatrix();
            const nextMat = new THREE.Matrix4().multiplyMatrices(rootOffsetMat, child.matrix);
            const scl = new THREE.Vector3();
            nextMat.decompose(child.position, child.quaternion, scl);
            child.scale.set(1, 1, 1);
            child.updateMatrix();
        }
    }
    resetNodeLocalTransform(root);
    root.updateMatrixWorld(true);

    if (groundAndCenter) {
        const bakedBox = new THREE.Box3().setFromObject(root);
        if (!bakedBox.isEmpty() && Number.isFinite(bakedBox.min.x)) {
            const cx = 0.5 * (bakedBox.min.x + bakedBox.max.x);
            const cz = 0.5 * (bakedBox.min.z + bakedBox.max.z);
            const minY = bakedBox.min.y;
            if ((root as THREE.Mesh).isMesh && (root as THREE.Mesh).geometry) {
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

/**
 * Inspects world `Box3` dimensions in SI metres (`1.0 = 1 m`, `+Y` up, `+Z` forward) against
 * `expectedExtentM`, optionally bakes root/node scales and offsets into geometry vertices so exported
 * nodes have `[0, 0, 0]` pos/rot and `[1, 1, 1]` scale, and returns validation diagnostics with no
 * visual reference geometry.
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
        return { valid: false, sizeM: [0, 0, 0], scaleApplied: 1, issues };
    }

    const initialSize = initialBox.getSize(new THREE.Vector3());
    let scaleApplied = 1;
    const shouldBake = Boolean(options?.bake || options?.autoScale);

    if (shouldBake) {
        const origRootAvgScale =
            (Math.abs(root.scale.x) + Math.abs(root.scale.y) + Math.abs(root.scale.z)) / 3;
        const initialMax = Math.max(initialSize.x, initialSize.y, initialSize.z);
        const autoFactor = options?.autoScale ? pickSiScaleFactor(initialMax, expectedExtentM) : 1;
        const groundAndCenter = options?.groundAndCenter ?? true;

        if (hasArticulatedOrTaggedSubtree(root)) {
            bakeArticulatedHierarchy(root, autoFactor, groundAndCenter);
        }
        else {
            bakeStaticHierarchy(root, autoFactor, groundAndCenter);
        }
        scaleApplied = origRootAvgScale * autoFactor;
    }

    root.updateMatrixWorld(true);
    const finalBox = new THREE.Box3().setFromObject(root);
    if (!isBoxFinite(finalBox)) {
        issues.push("Asset has empty or non-finite bounding box after normalization");
        return { valid: false, sizeM: [0, 0, 0], scaleApplied, issues };
    }

    const finalSize = finalBox.getSize(new THREE.Vector3());
    const sizeM: [number, number, number] = [finalSize.x, finalSize.y, finalSize.z];
    const maxExtent = Math.max(sizeM[0], sizeM[1], sizeM[2]);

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
        issues,
    };
}

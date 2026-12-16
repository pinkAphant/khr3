import * as THREE from "three";
import { type KhrAssetBundle, KhrValidationError } from "./types.js";

const mountedScenes = new WeakSet<THREE.Object3D>();
const clonedScenes = new WeakSet<THREE.Object3D>();
const disposedScenes = new WeakSet<THREE.Object3D>();
const templateByClone = new WeakMap<THREE.Object3D, THREE.Object3D>();
const clonesByTemplate = new WeakMap<THREE.Object3D, Set<THREE.Object3D>>();
const subtreeRestorersByScene = new WeakMap<THREE.Object3D, Set<() => () => void>>();
const resourceRefCounts = new WeakMap<object, number>();
const bundleTrackedResources = new WeakMap<THREE.Object3D, Set<object>>();

function findSceneRoot(obj: THREE.Object3D): THREE.Object3D {
    let cur: THREE.Object3D = obj;
    while (cur.parent)
        cur = cur.parent;
    return cur;
}

export function registerMountedSubtree(ownerScene: THREE.Object3D, restoreForClone: () => () => void): () => void {
    let set = subtreeRestorersByScene.get(ownerScene);
    if (!set) {
        set = new Set();
        subtreeRestorersByScene.set(ownerScene, set);
    }
    set.add(restoreForClone);
    return () => {
        set?.delete(restoreForClone);
    };
}

export function claimBundleMount(bundle: KhrAssetBundle, ownerComponent: string): void {
    if (disposedScenes.has(bundle.scene)) {
        throw new KhrValidationError(`${ownerComponent}: KhrAssetBundle "${bundle.scene.name || bundle.scene.uuid}" has already been disposed`);
    }
    if (mountedScenes.has(bundle.scene)) {
        throw new KhrValidationError(
            `${ownerComponent}: KhrAssetBundle "${bundle.scene.name || bundle.scene.uuid}" is already mounted; call cloneKhrBundle(template) per concurrent instance`,
        );
    }
    mountedScenes.add(bundle.scene);
}

export function releaseBundleMount(bundle: KhrAssetBundle): void {
    mountedScenes.delete(bundle.scene);
}

function remapNode(srcRoot: THREE.Object3D, node: THREE.Object3D, dstRoot: THREE.Object3D): THREE.Object3D {
    if (node === srcRoot)
        return dstRoot;
    const path: number[] = [];
    let cur: THREE.Object3D | null = node;
    while (cur && cur !== srcRoot) {
        const parent: THREE.Object3D | null = cur.parent;
        if (!parent)
            throw new KhrValidationError(`cloneKhrBundle: body node "${node.name}" is detached from bundle.scene`);
        const idx = parent.children.indexOf(cur);
        if (idx < 0)
            throw new KhrValidationError(`cloneKhrBundle: child index missing for "${node.name}"`);
        path.push(idx);
        cur = parent;
    }
    let out = dstRoot;
    for (let i = path.length - 1; i >= 0; i--)
        out = out.children[path[i]];
    return out;
}

function detachMountedSubtrees(root: THREE.Object3D): () => void {
    const scopedSet = subtreeRestorersByScene.get(root);
    const restorers = scopedSet ? [...scopedSet] : [];
    const reattach: Array<() => void> = [];
    const reattachAll = (): void => {
        let firstError: unknown;
        for (let i = reattach.length - 1; i >= 0; i--) {
            try {
                reattach[i]();
            }
            catch (error) {
                firstError ??= error;
            }
        }
        if (firstError !== undefined)
            throw firstError;
    };
    try {
        for (let i = restorers.length - 1; i >= 0; i--)
            reattach.push(restorers[i]());
    }
    catch (error) {
        try {
            reattachAll();
        }
        catch {
            // Preserve the restorer failure that interrupted detachment.
        }
        throw error;
    }
    return reattachAll;
}

/**
 * Returns a structural `Object3D` clone with any mounted `MountSubtreeSlot`
 * subtrees restored synchronously when `root` is currently mounted, or `root` itself otherwise.
 */
export function snapshotSceneWithMountedSubtrees(root: THREE.Object3D): THREE.Object3D {
    const scopedSet = subtreeRestorersByScene.get(root);
    if (!scopedSet || scopedSet.size === 0)
        return root;
    const reattach = detachMountedSubtrees(root);
    try {
        const cloned = root.clone(true);
        preserveSourceUuids(root, cloned);
        rebindClonedLightTargets(root, cloned);
        rebindClonedSkeletons(root, cloned);
        return cloned;
    }
    finally {
        reattach();
    }
}

function preserveSourceUuids(srcRoot: THREE.Object3D, dstRoot: THREE.Object3D): void {
    dstRoot.uuid = srcRoot.uuid;
    for (let i = 0; i < srcRoot.children.length; i++)
        preserveSourceUuids(srcRoot.children[i], dstRoot.children[i]);
}

function rebindClonedLightTargets(srcRoot: THREE.Object3D, dstRoot: THREE.Object3D): void {
    srcRoot.traverse((srcNode) => {
        const isSpot = (srcNode as THREE.SpotLight).isSpotLight === true;
        const isDir = (srcNode as THREE.DirectionalLight).isDirectionalLight === true;
        if (!isSpot && !isDir)
            return;
        const srcLight = srcNode as THREE.SpotLight | THREE.DirectionalLight;
        if (!srcLight.target)
            return;
        // Only rebind when the source light's target lives inside srcRoot (e.g. KHR_lights_punctual).
        let cur: THREE.Object3D | null = srcLight.target;
        while (cur && cur !== srcRoot)
            cur = cur.parent;
        if (cur !== srcRoot)
            return;
        const dstLight = remapNode(srcRoot, srcLight, dstRoot) as THREE.SpotLight | THREE.DirectionalLight;
        dstLight.target = remapNode(srcRoot, srcLight.target, dstRoot);
    });
}

function isDescendantOrSelf(root: THREE.Object3D, candidate: THREE.Object3D): boolean {
    let cur: THREE.Object3D | null = candidate;
    while (cur) {
        if (cur === root)
            return true;
        cur = cur.parent;
    }
    return false;
}

function rebindClonedSkeletons(srcRoot: THREE.Object3D, dstRoot: THREE.Object3D): void {
    const clonedSkeletons = new Map<THREE.Skeleton, THREE.Skeleton>();
    srcRoot.traverse((srcNode) => {
        const srcSkinned = srcNode as THREE.SkinnedMesh;
        if (!srcSkinned.isSkinnedMesh || !srcSkinned.skeleton)
            return;
        const dstSkinned = remapNode(srcRoot, srcSkinned, dstRoot) as THREE.SkinnedMesh;
        let dstSkeleton = clonedSkeletons.get(srcSkinned.skeleton);
        if (!dstSkeleton) {
            const remappedBones = srcSkinned.skeleton.bones.map((bone) =>
                isDescendantOrSelf(srcRoot, bone) ? (remapNode(srcRoot, bone, dstRoot) as THREE.Bone) : bone,
            );
            const clonedInverses = srcSkinned.skeleton.boneInverses.map((m) => m.clone());
            dstSkeleton = new THREE.Skeleton(remappedBones, clonedInverses);
            clonedSkeletons.set(srcSkinned.skeleton, dstSkeleton);
        }
        dstSkinned.bind(dstSkeleton, srcSkinned.bindMatrix.clone());
    });
}

function collectGpuResources(roots: readonly THREE.Object3D[]): Set<object> {
    const resources = new Set<object>();
    const visitedValues = new WeakSet<object>();
    const collectTextures = (value: unknown): void => {
        if (!value || typeof value !== "object")
            return;
        if ((value as THREE.Texture).isTexture) {
            resources.add(value);
            return;
        }
        if (visitedValues.has(value))
            return;
        visitedValues.add(value);
        if (Array.isArray(value)) {
            for (const entry of value)
                collectTextures(entry);
            return;
        }
        const proto = Object.getPrototypeOf(value);
        if (proto === Object.prototype || proto === null) {
            for (const entry of Object.values(value))
                collectTextures(entry);
        }
    };
    for (const root of roots) {
        root.traverse((child) => {
            const mesh = child as THREE.Mesh;
            if (mesh.geometry)
                resources.add(mesh.geometry);
            const matList = Array.isArray(mesh.material) ? mesh.material : mesh.material ? [mesh.material] : [];
            for (const mat of matList) {
                if (!resources.has(mat)) {
                    for (const value of Object.values(mat))
                        collectTextures(value);
                    resources.add(mat);
                }
            }
            const skinned = child as THREE.SkinnedMesh;
            if (skinned.isSkinnedMesh && skinned.skeleton)
                resources.add(skinned.skeleton);
        });
    }
    return resources;
}

function registerBundleResources(bundle: KhrAssetBundle): void {
    if (bundleTrackedResources.has(bundle.scene) || disposedScenes.has(bundle.scene))
        return;
    const resources = collectGpuResources([bundle.scene]);
    bundleTrackedResources.set(bundle.scene, resources);
    for (const res of resources)
        resourceRefCounts.set(res, (resourceRefCounts.get(res) ?? 0) + 1);
}

function releaseBundleResources(scene: THREE.Object3D, currentRoots: readonly THREE.Object3D[]): void {
    const tracked = bundleTrackedResources.get(scene);
    bundleTrackedResources.delete(scene);
    const candidates = new Set<object>();
    if (tracked) {
        for (const res of tracked) {
            const next = Math.max(0, (resourceRefCounts.get(res) ?? 0) - 1);
            if (next === 0)
                resourceRefCounts.delete(res);
            else
                resourceRefCounts.set(res, next);
            candidates.add(res);
        }
    }
    for (const res of collectGpuResources(currentRoots)) {
        if (!tracked?.has(res))
            candidates.add(res);
    }
    for (const res of candidates) {
        if ((resourceRefCounts.get(res) ?? 0) === 0)
            (res as { dispose?: () => void }).dispose?.();
    }
}

/**
 * Clones a parsed `KhrAssetBundle` in O(nodes) while sharing GPU `BufferGeometry` / `Material` buffers
 * and Rapier `Float32Array` collider vertices. Only restores subtrees belonging to `bundle.scene`.
 */
export function cloneKhrBundle(bundle: KhrAssetBundle): KhrAssetBundle {
    if (disposedScenes.has(bundle.scene)) {
        throw new KhrValidationError(`cloneKhrBundle: cannot clone disposed KhrAssetBundle "${bundle.scene.name || bundle.scene.uuid}"`);
    }
    registerBundleResources(bundle);
    const reattach = detachMountedSubtrees(bundle.scene);

    try {
        const scene = bundle.scene.clone(true);
        rebindClonedLightTargets(bundle.scene, scene);
        rebindClonedSkeletons(bundle.scene, scene);
        clonedScenes.add(scene);
        const template = templateByClone.get(bundle.scene) ?? bundle.scene;
        templateByClone.set(scene, template);
        let clones = clonesByTemplate.get(template);
        if (!clones) {
            clones = new Set();
            clonesByTemplate.set(template, clones);
        }
        clones.add(scene);
        const cloned: KhrAssetBundle = {
            scene,
            bodies: bundle.bodies.map((b) => {
                const drives = b.joint ? b.joint.drives.map((d) => ({ ...d })) : [];
                const driveIdx = b.joint?.drive ? b.joint.drives.indexOf(b.joint.drive) : -1;
                return {
                    ...b,
                    ...(b.centerOfMass ? { centerOfMass: [...b.centerOfMass] as typeof b.centerOfMass } : {}),
                    ...(b.inertiaDiagonal ? { inertiaDiagonal: [...b.inertiaDiagonal] as typeof b.inertiaDiagonal } : {}),
                    ...(b.inertiaOrientation ? { inertiaOrientation: [...b.inertiaOrientation] as typeof b.inertiaOrientation } : {}),
                    ...(b.linearVelocity ? { linearVelocity: [...b.linearVelocity] } : {}),
                    ...(b.angularVelocity ? { angularVelocity: [...b.angularVelocity] } : {}),
                    localPosition: [...b.localPosition],
                    localQuaternion: [...b.localQuaternion],
                    colliders: b.colliders.map((c) => ({
                        ...c,
                        shape: c.shape.type === "box" ? { ...c.shape, size: [...c.shape.size] } : { ...c.shape },
                        localPosition: [...c.localPosition],
                        localQuaternion: [...c.localQuaternion],
                    })),
                    joint: b.joint
                        ? {
                            ...b.joint,
                            axis: [...b.joint.axis],
                            limits: b.joint.limits ? [...b.joint.limits] : null,
                            drive: driveIdx >= 0 ? drives[driveIdx] : (b.joint.drive ? { ...b.joint.drive } : null),
                            drives,
                            anchor1: [...b.joint.anchor1],
                            anchor2: [...b.joint.anchor2],
                        }
                        : null,
                    object: remapNode(bundle.scene, b.object, scene),
                };
            }),
            ...(bundle.triggers
                ? {
                    triggers: bundle.triggers.map((t) => ({
                        ...t,
                        shape: t.shape.type === "box" ? { ...t.shape, size: [...t.shape.size] } : { ...t.shape },
                        localPosition: [...t.localPosition],
                        localQuaternion: [...t.localQuaternion],
                        object: remapNode(bundle.scene, t.object, scene),
                    })),
                }
                : {}),
        };
        registerBundleResources(cloned);
        return cloned;
    }
    finally {
        reattach();
    }
}

export function disposeSceneGpuResources(roots: readonly THREE.Object3D[]): void {
    for (const res of collectGpuResources(roots))
        (res as { dispose?: () => void }).dispose?.();
}

/**
 * Releases mount ownership and decrements shared GPU resource refcounts.
 * Shared template GPU resources are disposed only once the template and every
 * live clone referencing them have been disposed.
 */
export function disposeKhrBundle(bundle: KhrAssetBundle, options?: { disposeTemplate?: boolean }): void {
    mountedScenes.delete(bundle.scene);
    if (!disposedScenes.has(bundle.scene)) {
        disposedScenes.add(bundle.scene);
        releaseBundleResources(bundle.scene, [bundle.scene]);
    }

    if (clonedScenes.has(bundle.scene)) {
        const template = templateByClone.get(bundle.scene);
        if (template) {
            clonesByTemplate.get(template)?.delete(bundle.scene);
            if (options?.disposeTemplate && !disposedScenes.has(template)) {
                mountedScenes.delete(template);
                disposedScenes.add(template);
                releaseBundleResources(template, [template]);
            }
        }
    }
}

export interface SubtreeOrigin {
    ownerScene: THREE.Object3D;
    origParent: THREE.Object3D | null;
    origIndex: number;
    origOrder: ReadonlyMap<THREE.Object3D, number> | null;
    origPos: THREE.Vector3;
    origQuat: THREE.Quaternion;
    origScale: THREE.Vector3;
    worldScale: THREE.Vector3;
}

export function captureSubtreeOrigins(objects: readonly THREE.Object3D[], explicitScene?: THREE.Object3D): Map<THREE.Object3D, SubtreeOrigin> {
    const parentOrders = new Map<THREE.Object3D, Map<THREE.Object3D, number>>();
    const origins = new Map<THREE.Object3D, SubtreeOrigin>();
    for (const obj of objects) {
        const ownerScene = explicitScene ?? findSceneRoot(obj);
        const origParent = obj.parent;
        let origOrder: ReadonlyMap<THREE.Object3D, number> | null = null;
        let origIndex = -1;
        if (origParent) {
            let order = parentOrders.get(origParent);
            if (!order) {
                order = new Map<THREE.Object3D, number>();
                origParent.children.forEach((child, idx) => order!.set(child, idx));
                parentOrders.set(origParent, order);
            }
            origOrder = order;
            origIndex = order.get(obj) ?? origParent.children.indexOf(obj);
        }
        origins.set(obj, {
            ownerScene,
            origParent,
            origIndex,
            origOrder,
            origPos: obj.position.clone(),
            origQuat: obj.quaternion.clone(),
            origScale: obj.scale.clone(),
            worldScale: obj.getWorldScale(new THREE.Vector3()),
        });
    }
    return origins;
}

export function restoreSubtreeOrigin(object: THREE.Object3D, snap: SubtreeOrigin): void {
    object.position.copy(snap.origPos);
    object.quaternion.copy(snap.origQuat);
    object.scale.copy(snap.origScale);
    const { origParent, origIndex, origOrder } = snap;
    if (!origParent)
        return;
    if (object.parent && object.parent !== origParent)
        object.parent.remove(object);
    const existingIdx = origParent.children.indexOf(object);
    if (existingIdx >= 0)
        origParent.children.splice(existingIdx, 1);

    let insertAt = origParent.children.length;
    if (origOrder && origOrder.size > 0) {
        for (let i = 0; i < origParent.children.length; i++) {
            if ((origOrder.get(origParent.children[i]) ?? Infinity) > origIndex) {
                insertAt = i;
                break;
            }
        }
    }
    else if (origIndex >= 0) {
        insertAt = Math.min(origIndex, origParent.children.length);
    }
    object.parent = origParent;
    origParent.children.splice(insertAt, 0, object);
}

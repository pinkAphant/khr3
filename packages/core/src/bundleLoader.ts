import * as THREE from "three";
import { isObj, type RawGltfJson, validateGlbHeader, decodeShape, decodePhysicsMaterial, readCollisionFilters, decodeJointConstraints, validateColliderGeometryRef, type KhrTriggerDefRef, validateTriggerDef, decodeMotion, scanGlbChunks, assertSupportedAssetVersion, validateDocument } from "./glb.js";
import { ensureHeadlessFileReader } from "./fileReader.js";
import { DRACOLoader } from "three/examples/jsm/loaders/DRACOLoader.js";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { KTX2Loader } from "three/examples/jsm/loaders/KTX2Loader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import { KhrValidationError, type KhrImplicitShape } from "./schema.js";
import { compileSceneGraph, createKhrLoaderPlugin, readScene } from "./scene.js";
import { KHR_BUNDLE_USERDATA_KEY, type KhrColliderShape, type KhrTriggerSpec, type KhrJointSpec, type KhrBodySpec, type KhrAssetBundle, computeRelativePose, extractMeshColliderShape, scaleColliderShape } from "./bundleTypes.js";
import { disposeSceneGpuResources } from "./resources.js";

export const DEFAULT_DRACO_DECODER_PATH = "https://www.gstatic.com/draco/versioned/decoders/1.5.7/";
export const DEFAULT_KTX2_TRANSCODER_PATH = "/basis/";

export interface LoadKhrGlbOptions {
    loader?: GLTFLoader;
    dracoDecoderPath?: string | false;
    ktx2TranscoderPath?: string | false;
    ktx2Loader?: KTX2Loader | false;
}

export interface UseKhrGlbOptions {
    extendLoader?: (loader: GLTFLoader) => void;
    cacheKey?: string;
    dracoDecoderPath?: string | false;
    ktx2TranscoderPath?: string | false;
}

const dracoLoadersByPath = new Map<string, DRACOLoader>();
const ktx2LoadersByPath = new Map<string, KTX2Loader>();
const readyKtx2Loaders = new WeakSet<KTX2Loader>();
const decoderConfiguredLoaders = new WeakSet<GLTFLoader>();

export function isHeadlessTextureEnv(): boolean {
    return typeof document === "undefined" && (typeof createImageBitmap === "undefined" || typeof self === "undefined");
}

export function hasKtx2SupportDetection(path = DEFAULT_KTX2_TRANSCODER_PATH): boolean {
    const loader = ktx2LoadersByPath.get(path.endsWith("/") ? path : `${path}/`);
    return !!loader && readyKtx2Loaders.has(loader);
}

export function getSharedDracoLoader(decoderPath = DEFAULT_DRACO_DECODER_PATH): DRACOLoader {
    let draco = dracoLoadersByPath.get(decoderPath);
    if (!draco) {
        draco = new DRACOLoader();
        draco.setDecoderPath(decoderPath);
        dracoLoadersByPath.set(decoderPath, draco);
    }
    return draco;
}

export type Ktx2CompatibleRenderer = THREE.WebGLRenderer | import("three/webgpu").WebGPURenderer;

export function getSharedKtx2Loader(transcoderPath = DEFAULT_KTX2_TRANSCODER_PATH, renderer?: Ktx2CompatibleRenderer): KTX2Loader {
    const normalized = transcoderPath.endsWith("/") ? transcoderPath : `${transcoderPath}/`;
    let ktx2 = ktx2LoadersByPath.get(normalized);
    if (!ktx2) {
        ktx2 = new KTX2Loader();
        ktx2.setTranscoderPath(normalized);
        ktx2LoadersByPath.set(normalized, ktx2);
    }
    if (renderer) {
        ktx2.detectSupport(renderer);
        readyKtx2Loaders.add(ktx2);
    }
    return ktx2;
}

export function configureSharedKtx2Renderer(renderer: Ktx2CompatibleRenderer, transcoderPath = DEFAULT_KTX2_TRANSCODER_PATH): KTX2Loader {
    return getSharedKtx2Loader(transcoderPath, renderer);
}

export function attachStandardGltfDecoders(
    loader: GLTFLoader,
    dracoDecoderPath?: string | false,
    ktx2TranscoderPath?: string | false,
    ktx2Loader?: KTX2Loader | false,
): void {
    if (!decoderConfiguredLoaders.has(loader)) {
        decoderConfiguredLoaders.add(loader);
        try {
            loader.setMeshoptDecoder(MeshoptDecoder);
        } catch {
            // Optional in runtimes without WebAssembly support
        }
    }
    if (dracoDecoderPath !== false && (dracoDecoderPath !== undefined || typeof Worker !== "undefined")) {
        loader.setDRACOLoader(getSharedDracoLoader(dracoDecoderPath ?? DEFAULT_DRACO_DECODER_PATH));
    }
    if (ktx2Loader) {
        loader.setKTX2Loader(ktx2Loader);
    } else if (ktx2Loader !== false && ktx2TranscoderPath !== false && !isHeadlessTextureEnv() && typeof Worker !== "undefined") {
        loader.setKTX2Loader(getSharedKtx2Loader(ktx2TranscoderPath ?? DEFAULT_KTX2_TRANSCODER_PATH));
    }
}

function reqArr<T>(val: unknown, label: string): T[] {
    if (val === undefined) return [];
    if (!Array.isArray(val)) throw new KhrValidationError(`${label} must be an array`);
    return val as T[];
}

type RawNode = NonNullable<RawGltfJson["nodes"]>[number];

type BundleGraph = GLTF | ReturnType<typeof compileSceneGraph>;

/** Resolve an authored assembly with the same joint frames and collider
 * ownership rules as binary GLB loading. A group acts as the asset frame. */
export function compileKhrBundle(
    root: THREE.Group | THREE.Scene,
    specs: readonly import("./schema.js").KhrExportNodeSpec[] = [],
    extras?: Record<string, unknown>,
): KhrAssetBundle {
    const graph = compileSceneGraph(root, specs, extras);
    const bundle = extractKhrBundleFromGltf(graph);
    // Authoring uses one index per constraint. GLB definition indices can
    // be shared by several instances with identical limits and drives.
    bundle.joints?.forEach((joint, index) => { joint.index = index; });
    const group = graph.scene.children[0];
    if ((root as THREE.Group).isGroup && (group as THREE.Group)?.isGroup &&
        group.position.lengthSq() === 0 && group.scale.equals(new THREE.Vector3(1, 1, 1)) &&
        group.quaternion.equals(new THREE.Quaternion()) && !bundle.bodies.some(b => b.object === group)) {
        group.removeFromParent();
        group.userData = { ...group.userData, ...graph.scene.userData };
        group.animations = graph.animations;
        bundle.scene = group as THREE.Group;
    }
    // This is a semantic graph, not a serialized GLB with buffer views.
    delete bundle.json;
    return bundle;
}

function buildNodeGraphLookup(
    gltf: BundleGraph,
    rawNodes: NonNullable<RawGltfJson["nodes"]>,
    rawGltf: RawGltfJson | undefined,
    unattachedMeshes?: ReadonlyMap<number, THREE.Object3D>,
) {
    const parentIdx = new Int32Array(rawNodes.length).fill(-1);
    for (let i = 0; i < rawNodes.length; i++) {
        const node = rawNodes[i];
        if (!isObj(node)) throw new KhrValidationError(`GLTF node[${i}] must be an object`);
        const label = typeof node.name === "string" && node.name.length > 0 ? node.name : String(i);
        if (node.children !== undefined) {
            if (!Array.isArray(node.children)) throw new KhrValidationError(`GLTF node "${label}" children must be an array`);
            for (const c of node.children) {
                if (typeof c !== "number" || !Number.isInteger(c) || c < 0 || c >= rawNodes.length) {
                    throw new KhrValidationError(`GLTF node "${label}" has out-of-bounds child index ${String(c)}`);
                }
            }
        }
    }
    let sceneRoots: number[] | undefined;
    const inActiveScene = new Set<number>();
    if (Array.isArray(rawGltf?.scenes)) {
        const sceneIdx = rawGltf.scene ?? 0;
        const sceneDef = rawGltf.scenes[sceneIdx];
        if (!isObj(sceneDef)) throw new KhrValidationError(`GLTF scene[${sceneIdx}] must be an object`);
        if (sceneDef.nodes !== undefined && !Array.isArray(sceneDef.nodes)) {
            throw new KhrValidationError(`GLTF scene[${sceneIdx}].nodes must be an array`);
        }
        sceneRoots = (sceneDef.nodes ?? []).map((n, pos) => {
            if (typeof n !== "number" || !Number.isInteger(n) || n < 0 || n >= rawNodes.length) {
                throw new KhrValidationError(`GLTF scene[${sceneIdx}].nodes[${pos}] has invalid node index ${String(n)}`);
            }
            return n;
        });
        const stack = [...sceneRoots];
        while (stack.length > 0) {
            const cur = stack.pop()!;
            if (inActiveScene.has(cur)) continue;
            inActiveScene.add(cur);
            const children = rawNodes[cur]?.children;
            if (children) for (const c of children) stack.push(c);
        }
    } else {
        for (let i = 0; i < rawNodes.length; i++) inActiveScene.add(i);
    }

    const rootSet = sceneRoots ? new Set(sceneRoots) : undefined;
    for (const i of inActiveScene) {
        const children = rawNodes[i]?.children;
        if (children) {
            for (const c of children) {
                if (parentIdx[c] !== -1 || rootSet?.has(c)) {
                    const label = typeof rawNodes[c]?.name === "string" && rawNodes[c]!.name!.length > 0 ? rawNodes[c]!.name! : String(c);
                    throw new KhrValidationError(`GLTF node "${label}" has multiple parents in active scene`);
                }
                for (let anc = i; anc !== -1; anc = parentIdx[anc]!) {
                    if (anc === c) {
                        const label = typeof rawNodes[c]?.name === "string" && rawNodes[c]!.name!.length > 0 ? rawNodes[c]!.name! : String(c);
                        throw new KhrValidationError(`GLTF node "${label}" has cyclic parent in active scene`);
                    }
                }
                parentIdx[c] = i;
            }
        }
    }

    const usedNames = new Set<string>();
    const nodeNames = new Array<string>(rawNodes.length);
    const assignName = (idx: number, dedupe: boolean): void => {
        const rawName = rawNodes[idx]?.name;
        let name = typeof rawName === "string" && rawName.length > 0 ? rawName : `node_${idx}`;
        if (dedupe) {
            if (usedNames.has(name)) name = `${name}_${idx}`;
            while (usedNames.has(name)) name = `${name}_`;
            usedNames.add(name);
        }
        nodeNames[idx] = name;
    };
    for (let i = 0; i < rawNodes.length; i++) if (inActiveScene.has(i)) assignName(i, true);
    for (let i = 0; i < rawNodes.length; i++) if (!inActiveScene.has(i)) assignName(i, false);

    const byNodeIdx = new Map<number, THREE.Object3D>();
    const byMeshIdx = new Map<number, THREE.Object3D>();
    const byName = new Map<string, THREE.Object3D>();
    gltf.scene.traverse((obj) => {
        const assoc = gltf.parser?.associations?.get(obj) as { nodes?: number; meshes?: number } | undefined;
        const nIdx = assoc?.nodes;
        if (typeof nIdx === "number" && inActiveScene.has(nIdx) && !byNodeIdx.has(nIdx)) byNodeIdx.set(nIdx, obj);
        const mIdx = assoc?.meshes;
        if (typeof mIdx === "number" && !byMeshIdx.has(mIdx)) byMeshIdx.set(mIdx, obj);
        if (obj.name && !byName.has(obj.name)) byName.set(obj.name, obj);
    });

    const resolveObj = (idx: number): THREE.Object3D | undefined => {
        if (idx < 0 || idx >= rawNodes.length || !inActiveScene.has(idx)) return undefined;
        const hit = byNodeIdx.get(idx);
        if (hit) return hit;
        const name = nodeNames[idx]!;
        const sanitized = THREE.PropertyBinding.sanitizeNodeName(name);
        return byName.get(name) ?? byName.get(sanitized) ?? gltf.scene.getObjectByName(name);
    };

    const resolveMeshObj = (meshIdx: number): THREE.Object3D | undefined => {
        const mesh = unattachedMeshes?.get(meshIdx) ?? byMeshIdx.get(meshIdx);
        if (mesh) return mesh;
        for (let i = 0; i < rawNodes.length; i++) {
            if (rawNodes[i]?.mesh === meshIdx) {
                const nodeObj = resolveObj(i);
                if (nodeObj) return nodeObj;
            }
        }
        return undefined;
    };

    return { parentIdx, nodeNames, resolveObj, resolveMeshObj, nodeObjects: new Set(byNodeIdx.values()) };
}

function findOwnerBodyIdx(idx: number, parentIdx: Int32Array, rawNodes: readonly RawNode[]): number {
    for (let p = parentIdx[idx]!; p !== -1; p = parentIdx[p]!) {
        if (rawNodes[p]?.extensions?.KHR_physics_rigid_bodies?.motion) return p;
    }
    return -1;
}

type GeometryRef = ReturnType<typeof validateColliderGeometryRef>;

function resolveGeometryShape(
    ref: GeometryRef,
    ownerName: string,
    label: "collider" | "trigger",
    shapes: readonly KhrImplicitShape[],
    rawNodes: readonly RawNode[],
    rawMeshes: readonly Record<string, unknown>[],
    nodeNames: readonly string[],
    resolveObj: (idx: number) => THREE.Object3D | undefined,
    resolveMeshObj: (meshIdx: number) => THREE.Object3D | undefined,
    nodeObjects: Set<THREE.Object3D>,
): KhrColliderShape {
    if (ref.kind === "implicit") return shapes[ref.shape]!;
    if (ref.node !== undefined) {
        if (ref.mesh !== undefined) {
            const targetNodeMesh = rawNodes[ref.node]?.mesh;
            if (targetNodeMesh !== undefined && targetNodeMesh !== ref.mesh) {
                throw new KhrValidationError(
                    `Node "${ownerName}" ${label}.geometry.node (${ref.node}) mesh (${String(targetNodeMesh)}) does not match ${label}.geometry.mesh (${ref.mesh})`,
                );
            }
        }
        const target = resolveObj(ref.node);
        const meshName = nodeNames[ref.node] ?? `node_${ref.node}`;
        if (!target) throw new KhrValidationError(`Node "${ownerName}" references missing mesh node "${meshName}"`);
        return extractMeshColliderShape(target, meshName, ref.convexHull, undefined, ref);
    }
    const meshIdx = ref.mesh!;
    const meshTarget = resolveMeshObj(meshIdx);
    const meshDef = rawMeshes[meshIdx];
    const meshName = typeof meshDef?.name === "string" && meshDef.name.length > 0 ? meshDef.name : `mesh_${meshIdx}`;
    if (!meshTarget) throw new KhrValidationError(`Node "${ownerName}" references missing mesh "${meshName}" (${meshIdx})`);
    const primitives = new Set([meshTarget, ...meshTarget.children.filter((c) => !nodeObjects.has(c))]);
    return extractMeshColliderShape(meshTarget, meshName, ref.convexHull, primitives, ref);
}

function orientTree(bodies: KhrBodySpec[], links: KhrJointSpec[], diagnostics: string[]): void {
    const byName = new Map(bodies.map((b) => [b.nodeName, b]));
    const adjacent = new Map(bodies.map((b) => [b.nodeName, new Set<KhrJointSpec>()]));
    const incoming = new Set<string>();
    for (const j of links) {
        adjacent.get(j.nodeName)!.add(j);
        adjacent.get(j.connectedNodeName)!.add(j);
        incoming.add(j.nodeName);
    }
    const visited = new Set<string>();
    const used = new Set<KhrJointSpec>();
    const rank = (b: KhrBodySpec) => (!b.hasExplicitMotion ? 0 : b.isKinematic ? 1 : incoming.has(b.nodeName) ? 3 : 2);
    for (const root of [...bodies].sort((a, b) => rank(a) - rank(b))) {
        if (visited.has(root.nodeName)) continue;
        visited.add(root.nodeName);
        const queue = [root.nodeName];
        for (const parent of queue) {
            for (const j of adjacent.get(parent)!) {
                if (used.has(j)) continue;
                used.add(j);
                const reverse = parent === j.nodeName;
                const child = reverse ? j.connectedNodeName : j.nodeName;
                if (visited.has(child)) {
                    diagnostics.push(`Joint graph cycle at "${child}"`);
                    continue;
                }
                visited.add(child);
                queue.push(child);
                byName.get(child)!.joint = reverse
                    ? {
                          ...j,
                          nodeName: child,
                          connectedNodeName: parent,
                          anchor1: j.anchor2,
                          anchor2: j.anchor1,
                          frame1: j.frame2,
                          frame2: j.frame1,
                          axis: [-j.axis[0], -j.axis[1], -j.axis[2]],
                      }
                    : j;
            }
        }
    }
}

const _nodePos = new THREE.Vector3();
const _nodeQuat = new THREE.Quaternion();

export function extractKhrBundleFromGltf(
    gltf: BundleGraph,
    unattachedMeshes?: ReadonlyMap<number, THREE.Object3D>,
): KhrAssetBundle {
    if (!gltf.scene) throw new KhrValidationError("GLTF asset has no active scene");
    gltf.scene.updateMatrixWorld(true);
    const json = gltf.parser?.json as RawGltfJson | undefined;
    if (!json) throw new KhrValidationError("GLTFParser is missing parsed JSON");
    assertSupportedAssetVersion(json);
    if (json.extensions !== undefined && !isObj(json.extensions)) {
        throw new KhrValidationError("glTF extensions must be an object");
    }

    const khrPhys = json.extensions?.KHR_physics_rigid_bodies;
    if (khrPhys !== undefined && !isObj(khrPhys)) {
        throw new KhrValidationError("KHR_physics_rigid_bodies extension must be an object");
    }
    const khrShapes = json.extensions?.KHR_implicit_shapes;
    if (khrShapes !== undefined && !isObj(khrShapes)) {
        throw new KhrValidationError("KHR_implicit_shapes extension must be an object");
    }
    const shapes = reqArr<Record<string, unknown>>(khrShapes?.shapes, "KHR_implicit_shapes.shapes").map((s, i) => decodeShape(s, i));
    const materials = reqArr<Record<string, unknown>>(khrPhys?.physicsMaterials, "KHR_physics_rigid_bodies.physicsMaterials");
    const collisionFilters = readCollisionFilters(reqArr<Record<string, unknown>>(khrPhys?.collisionFilters, "KHR_physics_rigid_bodies.collisionFilters"));
    const joints = reqArr<Record<string, unknown>>(khrPhys?.physicsJoints, "KHR_physics_rigid_bodies.physicsJoints");
    const rawNodes = reqArr<RawNode>(json.nodes, "glTF nodes");
    const rawMeshes = reqArr<Record<string, unknown>>(json.meshes, "glTF meshes");

    const { parentIdx, nodeNames, resolveObj, resolveMeshObj, nodeObjects } = buildNodeGraphLookup(gltf, rawNodes, json, unattachedMeshes);
    const bodies: KhrBodySpec[] = [];
    const diagnostics: string[] = [];
    const links: KhrJointSpec[] = [];
    const ownerOf = (i: number) => {
        if (rawNodes[i]?.extensions?.KHR_physics_rigid_bodies?.motion !== undefined) return i;
        const ancestor = findOwnerBodyIdx(i, parentIdx, rawNodes);
        return ancestor === -1 ? i : ancestor;
    };
    const references = new Set<number>();
    for (const [i, node] of rawNodes.entries()) {
        const j = node.extensions?.KHR_physics_rigid_bodies?.joint;
        if (isObj(j) && resolveObj(i) && typeof j.connectedNode === "number" && rawNodes[j.connectedNode]) {
            references.add(ownerOf(i));
            references.add(ownerOf(j.connectedNode));
        }
    }
    const bodyByIdx = new Map<number, KhrBodySpec>();

    for (let i = 0; i < rawNodes.length; i++) {
        const raw = rawNodes[i]!;
        const name = nodeNames[i]!;
        const obj = resolveObj(i);
        if (!obj) continue;
        const phys = raw.extensions?.KHR_physics_rigid_bodies ?? {};
        if (!isObj(phys)) throw new KhrValidationError(`Invalid physics on "${name}"`);
        if (phys.motion === undefined && phys.collider === undefined && !references.has(i)) continue;
        if (ownerOf(i) !== i) continue;
        const motion = decodeMotion(phys.motion === undefined ? {} : phys.motion, phys.motion !== undefined, name);
        obj.getWorldPosition(_nodePos);
        obj.getWorldQuaternion(_nodeQuat);
        const spec: KhrBodySpec = {
            nodeName: name,
            ...motion,
            localPosition: [_nodePos.x, _nodePos.y, _nodePos.z],
            localQuaternion: [_nodeQuat.x, _nodeQuat.y, _nodeQuat.z, _nodeQuat.w],
            colliders: [],
            joint: null,
            object: obj,
        };
        bodies.push(spec);
        bodyByIdx.set(i, spec);
    }

    for (const [i, node] of rawNodes.entries()) {
        const j = node.extensions?.KHR_physics_rigid_bodies?.joint;
        const first = resolveObj(i);
        if (j === undefined || !first) continue;
        if (
            !isObj(j) ||
            typeof j.connectedNode !== "number" ||
            !Number.isInteger(j.connectedNode) ||
            typeof j.joint !== "number" ||
            !Number.isInteger(j.joint) ||
            (j.enableCollision !== undefined && typeof j.enableCollision !== "boolean")
        ) {
            throw new KhrValidationError(`Invalid joint on "${nodeNames[i]}"`);
        }
        const second = resolveObj(j.connectedNode);
        if (!second) throw new KhrValidationError(`Missing connectedNode on "${nodeNames[i]}"`);
        const parent = bodyByIdx.get(ownerOf(i))!;
        const child = bodyByIdx.get(ownerOf(j.connectedNode))!;
        const definition = joints[j.joint];
        const decoded = decodeJointConstraints(definition, j.joint, nodeNames[i]!);
        const p = computeRelativePose(parent.object, first);
        const c = computeRelativePose(child.object, second);
        if (decoded.softAxes.length) {
            diagnostics.push(`${nodeNames[i]}: Rapier leaves soft limits inactive on axes ${decoded.softAxes.join(", ")}`);
        }
        if (decoded.unsupported) diagnostics.push(`${nodeNames[i]}: ${decoded.unsupported}`);
        links.push({
            ...decoded,
            drive: decoded.drives[0] ?? null,
            definition,
            index: j.joint,
            nodeName: child.nodeName,
            connectedNodeName: parent.nodeName,
            attachmentNodeNames: [nodeNames[i]!, nodeNames[j.connectedNode]!],
            anchor1: p.localPosition,
            frame1: p.localQuaternion,
            anchor2: c.localPosition,
            frame2: c.localQuaternion,
            enableCollision: Boolean(j.enableCollision),
        });
    }
    orientTree(bodies, links, diagnostics);

    for (let i = 0; i < rawNodes.length; i++) {
        const rawCol = rawNodes[i]!.extensions?.KHR_physics_rigid_bodies?.collider;
        if (rawCol === undefined) continue;
        const obj = resolveObj(i);
        if (!obj) continue;
        const ownerIdx = bodyByIdx.has(i) ? i : findOwnerBodyIdx(i, parentIdx, rawNodes);
        const owner = bodyByIdx.get(ownerIdx);
        if (!owner) continue;
        if (!isObj(rawCol)) throw new KhrValidationError(`Node "${nodeNames[i]}" has invalid collider (expected object)`);
        const ref = validateColliderGeometryRef(rawCol.geometry, nodeNames[i]!, shapes.length, rawNodes.length, rawMeshes.length);
        const shape = resolveGeometryShape(ref, nodeNames[i]!, "collider", shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj, nodeObjects);
        const colDef = rawCol as { physicsMaterial?: unknown; collisionFilter?: unknown };
        const rel =
            ownerIdx === i
                ? { localPosition: [0, 0, 0] as [number, number, number], localQuaternion: [0, 0, 0, 1] as [number, number, number, number] }
                : computeRelativePose(owner.object, obj);
        const mat = decodePhysicsMaterial(materials, colDef.physicsMaterial, nodeNames[i]!);
        let filter: number | undefined;
        if (colDef.collisionFilter !== undefined) {
            if (
                typeof colDef.collisionFilter !== "number" ||
                !Number.isInteger(colDef.collisionFilter) ||
                colDef.collisionFilter < 0 ||
                colDef.collisionFilter >= collisionFilters.length
            ) {
                throw new KhrValidationError(`Node "${nodeNames[i]}" references out-of-bounds collisionFilter ${String(colDef.collisionFilter)}`);
            }
            filter = colDef.collisionFilter;
        }
        const density = obj.userData.cadDensityKgM3;
        owner.colliders.push({
            ...(typeof density === "number" && density >= 0 && Number.isFinite(density) ? {density} : {}),
            shape: scaleColliderShape(shape, obj),
            localPosition: rel.localPosition,
            localQuaternion: rel.localQuaternion,
            ...mat,
            ...(filter === undefined ? {} : { collisionFilter: filter }),
        });
    }

    const triggerRefs = new Map<number, KhrTriggerDefRef>();
    for (let i = 0; i < rawNodes.length; i++) {
        const phys = rawNodes[i]!.extensions?.KHR_physics_rigid_bodies;
        if (!isObj(phys) || phys.trigger === undefined || !resolveObj(i)) continue;
        triggerRefs.set(i, validateTriggerDef(phys.trigger, i, nodeNames[i]!, rawNodes, parentIdx, shapes.length, rawMeshes.length, collisionFilters.length));
    }
    const motionOwnerIdx = (idx: number): number =>
        isObj(rawNodes[idx]?.extensions?.KHR_physics_rigid_bodies?.motion) ? idx : findOwnerBodyIdx(idx, parentIdx, rawNodes);
    const triggers: KhrTriggerSpec[] = [];
    for (const [idx, ref] of triggerRefs) {
        if (ref.kind !== "geometry") continue;
        const ownerIdx = motionOwnerIdx(idx);
        if (ownerIdx !== -1 && !bodyByIdx.has(ownerIdx)) continue;
        const obj = resolveObj(idx)!;
        let pose: { localPosition: [number, number, number]; localQuaternion: [number, number, number, number] };
        if (ownerIdx === idx) {
            pose = { localPosition: [0, 0, 0], localQuaternion: [0, 0, 0, 1] };
        } else if (ownerIdx === -1) {
            obj.getWorldPosition(_nodePos);
            obj.getWorldQuaternion(_nodeQuat);
            pose = {
                localPosition: [_nodePos.x, _nodePos.y, _nodePos.z],
                localQuaternion: [_nodeQuat.x, _nodeQuat.y, _nodeQuat.z, _nodeQuat.w],
            };
        } else {
            pose = computeRelativePose(bodyByIdx.get(ownerIdx)!.object, obj);
        }
        triggers.push({
            nodeName: nodeNames[idx]!,
            ownerBodyNodeName: ownerIdx === -1 ? null : bodyByIdx.get(ownerIdx)!.nodeName,
            shape: scaleColliderShape(
                resolveGeometryShape(ref.geometry, nodeNames[idx]!, "trigger", shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj, nodeObjects),
                obj,
            ),
            ...(ref.collisionFilter === undefined ? {} : { collisionFilter: ref.collisionFilter }),
            ...pose,
            object: obj,
        });
    }

    // Keep proxy nodes exportable while excluding their surfaces from rendering.
    const hidden = new THREE.MeshBasicMaterial({ visible: false });
    gltf.scene.traverse((obj) => {
        const data = obj.userData;
        if (data.khrColliderOnly === true || data.colliderOnly === true || data.kolmoColliderOnly === true) {
            obj.traverse(child => {
                if ((child as THREE.Mesh).isMesh) (child as THREE.Mesh).material = hidden;
            });
        }
    });
    gltf.scene.animations = gltf.animations ?? [];

    return {
        scene: gltf.scene,
        json,
        ...(collisionFilters.length > 0 ? { collisionFilters } : {}),
        joints: links,
        diagnostics,
        bodies,
        triggers,
    };
}

/**
 * GLTFLoader plugin backed directly by `@khr3/core`'s `createKhrLoaderPlugin`
 * (populating `gltf.userData.khr` via `readScene` and handling headless textures)
 * while also populating `gltf.userData.khrBundle` (`KhrAssetBundle`).
 */
export function createKhrGltfPlugin(): (parser: GLTFParser) => GLTFLoaderPlugin {
    return (parser: GLTFParser): GLTFLoaderPlugin => {
        const corePlugin = createKhrLoaderPlugin({ headlessTextures: isHeadlessTextureEnv() })(parser);
        return {
            name: "KHR_physics_rigid_bodies",
            ...(corePlugin.beforeRoot ? { beforeRoot: () => corePlugin.beforeRoot!() } : {}),
            ...(corePlugin.loadTexture ? { loadTexture: (idx: number) => corePlugin.loadTexture!(idx) } : {}),
            afterRoot(gltf: GLTF): Promise<void> | null {
                // The typed bundle is sufficient for most consumers. Only parse
                // the compact scene projection if requested by another plugin.
                Object.defineProperty(gltf.userData, "khr", {
                    configurable: true, enumerable: true,
                    get() {
                        const value = readScene(gltf, "embedded glTF");
                        Object.defineProperty(gltf.userData, "khr", { value, writable: true, configurable: true, enumerable: true });
                        return value;
                    }
                });
                const json = gltf.parser?.json as RawGltfJson | undefined;
                const neededMeshes = new Set<number>();
                if (json && Array.isArray(json.nodes) && Array.isArray(json.meshes)) {
                    const attachedMeshes = new Set<number>();
                    gltf.scene?.traverse((obj) => {
                        const assoc = gltf.parser?.associations?.get(obj) as { meshes?: number } | undefined;
                        if (typeof assoc?.meshes === "number") attachedMeshes.add(assoc.meshes);
                    });
                    for (const node of json.nodes) {
                        const phys = node?.extensions?.KHR_physics_rigid_bodies as
                            | Record<string, { geometry?: { node?: unknown; mesh?: unknown } } | undefined>
                            | undefined;
                        for (const geo of [phys?.collider, phys?.trigger]) {
                            const m = geo?.geometry?.mesh;
                            if (
                                geo?.geometry?.node === undefined &&
                                typeof m === "number" &&
                                Number.isInteger(m) &&
                                m >= 0 &&
                                m < json.meshes.length &&
                                !attachedMeshes.has(m)
                            ) {
                                neededMeshes.add(m);
                            }
                        }
                    }
                }
                const finalize = (unattached?: ReadonlyMap<number, THREE.Object3D>): void => {
                    try {
                        gltf.userData[KHR_BUNDLE_USERDATA_KEY] = extractKhrBundleFromGltf(gltf, unattached);
                    } catch (error) {
                        disposeSceneGpuResources([gltf.scene]);
                        throw error;
                    }
                };
                if (neededMeshes.size === 0) {
                    finalize();
                    return null;
                }
                return Promise.all(
                    [...neededMeshes].map(async (mIdx) => [mIdx, (await gltf.parser.getDependency("mesh", mIdx)) as THREE.Object3D] as const),
                ).then((entries) => {
                    finalize(new Map(entries));
                });
            },
        };
    };
}

export async function loadKhrGlb(source: ArrayBuffer | ArrayBufferView, options?: LoadKhrGlbOptions): Promise<KhrAssetBundle> {
    ensureHeadlessFileReader();
    const buf =
        source instanceof ArrayBuffer
            ? source
            : source.byteOffset === 0 && source.byteLength === source.buffer.byteLength && source.buffer instanceof ArrayBuffer
              ? source.buffer
              : (source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength) as ArrayBuffer);
    const { issues, binChunkLength } = scanGlbChunks(buf, validateGlbHeader(buf));
    if (issues.length) throw new KhrValidationError(issues.join("; "));
    const loader = options?.loader ?? new GLTFLoader();
    if (!options?.loader || options?.dracoDecoderPath !== undefined || options?.ktx2TranscoderPath !== undefined || options?.ktx2Loader !== undefined) {
        attachStandardGltfDecoders(loader, options?.dracoDecoderPath, options?.ktx2TranscoderPath, options?.ktx2Loader);
    }
    const createPlugin = createKhrGltfPlugin();
    const plugin = (parser: GLTFParser) => {
        const report = validateDocument(parser.json as RawGltfJson, binChunkLength);
        if (!report.valid) throw new KhrValidationError(report.issues.join("; "));
        return createPlugin(parser);
    };
    try {
        let pending: Promise<GLTF>;
        loader.register(plugin);
        try {
            pending = loader.parseAsync(buf, "");
        } finally {
            loader.unregister(plugin);
        }
        const gltf = await pending;
        const bundle = gltf.userData[KHR_BUNDLE_USERDATA_KEY] as KhrAssetBundle | undefined;
        if (!bundle) throw new KhrValidationError("Missing parsed KHR bundle on GLTF userData");
        return bundle;
    } catch (error) {
        if (error instanceof KhrValidationError) throw error;
        throw new KhrValidationError(error instanceof Error ? error.message : "Failed to parse GLB");
    }
}

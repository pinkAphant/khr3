import * as THREE from "three";
import { DRACOLoader } from "three/examples/jsm/loaders/DRACOLoader.js";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { KTX2Loader } from "three/examples/jsm/loaders/KTX2Loader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import { decodeJointConstraints, decodeMotion, decodePhysicsMaterial, decodeShape, readCollisionFilters } from "./glb.js";
import { disposeSceneGpuResources } from "./clone.js";
import { type KhrTriggerDefRef, type RawGltfJson, validateColliderGeometryRef, validateGlbHeader, validateTriggerDef } from "./glb.js";
import {
    scaleColliderShape,
    computeRelativePose,
    extractMeshColliderShape,
} from "./inertia.js";
import {
    isObj,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrJointSpec,
    type KhrColliderShape,
    type KhrImplicitShape,
    type KhrTriggerSpec,
    KhrValidationError,
    type LoadKhrGlbOptions,
} from "./types.js";

export const KHR_BUNDLE_USERDATA_KEY = "khrBundle";
export const DEFAULT_DRACO_DECODER_PATH = "https://www.gstatic.com/draco/versioned/decoders/1.5.7/";
export const DEFAULT_KTX2_TRANSCODER_PATH = "/basis/";

const dracoLoadersByPath = new Map<string, DRACOLoader>();
const ktx2LoadersByPath = new Map<string, KTX2Loader>();
const decoderConfiguredLoaders = new WeakSet<GLTFLoader>();

export function getSharedDracoLoader(decoderPath = DEFAULT_DRACO_DECODER_PATH): DRACOLoader {
    let draco = dracoLoadersByPath.get(decoderPath);
    if (!draco) {
        draco = new DRACOLoader();
        draco.setDecoderPath(decoderPath);
        dracoLoadersByPath.set(decoderPath, draco);
    }
    return draco;
}

function autoProbeWebGlKtx2Support(ktx2: KTX2Loader): void {
    const internal = ktx2 as unknown as { workerConfig: Record<string, boolean> | null };
    if (internal.workerConfig !== null || typeof document === "undefined")
        return;
    try {
        const canvas = document.createElement("canvas");
        canvas.width = 1;
        canvas.height = 1;
        const gl = canvas.getContext("webgl2") || canvas.getContext("webgl");
        if (!gl)
            return;
        const astc = gl.getExtension("WEBGL_compressed_texture_astc") as { getSupportedProfiles?: () => string[] } | null;
        internal.workerConfig = {
            astcSupported: Boolean(astc),
            astcHDRSupported: Boolean(astc?.getSupportedProfiles?.().includes("hdr")),
            etc1Supported: Boolean(gl.getExtension("WEBGL_compressed_texture_etc1")),
            etc2Supported: Boolean(gl.getExtension("WEBGL_compressed_texture_etc")),
            dxtSupported: Boolean(gl.getExtension("WEBGL_compressed_texture_s3tc")),
            bptcSupported: Boolean(gl.getExtension("EXT_texture_compression_bptc")),
            pvrtcSupported: Boolean(
                gl.getExtension("WEBGL_compressed_texture_pvrtc") ||
                gl.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc"),
            ),
        };
        gl.getExtension("WEBGL_lose_context")?.loseContext();
    }
    catch {
        // Defer support detection until `configureSharedKtx2Renderer(renderer)` is called.
    }
}

export function getSharedKtx2Loader(transcoderPath = DEFAULT_KTX2_TRANSCODER_PATH, renderer?: THREE.WebGLRenderer): KTX2Loader {
    const normalized = transcoderPath.endsWith("/") ? transcoderPath : `${transcoderPath}/`;
    let ktx2 = ktx2LoadersByPath.get(normalized);
    if (!ktx2) {
        ktx2 = new KTX2Loader();
        ktx2.setTranscoderPath(normalized);
        ktx2LoadersByPath.set(normalized, ktx2);
    }
    if (renderer) {
        ktx2.detectSupport(renderer);
    }
    else {
        autoProbeWebGlKtx2Support(ktx2);
    }
    return ktx2;
}

export function configureSharedKtx2Renderer(renderer: THREE.WebGLRenderer, transcoderPath = DEFAULT_KTX2_TRANSCODER_PATH): KTX2Loader {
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
        }
        catch {
            // Optional in runtimes without WebAssembly support
        }
    }
    if (dracoDecoderPath !== false && (dracoDecoderPath !== undefined || typeof Worker !== "undefined")) {
        loader.setDRACOLoader(getSharedDracoLoader(dracoDecoderPath ?? DEFAULT_DRACO_DECODER_PATH));
    }
    if (ktx2Loader) {
        loader.setKTX2Loader(ktx2Loader);
    }
    else if (
        ktx2Loader !== false &&
        ktx2TranscoderPath !== false &&
        !isHeadlessTextureEnv() &&
        typeof Worker !== "undefined"
    ) {
        loader.setKTX2Loader(getSharedKtx2Loader(ktx2TranscoderPath ?? DEFAULT_KTX2_TRANSCODER_PATH));
    }
}

const HEADLESS_TEXTURE_EXT_NAMES = ["EXT_texture_webp", "EXT_texture_avif", "KHR_texture_basisu"] as const;
const _nodePos = new THREE.Vector3();
const _nodeQuat = new THREE.Quaternion();

export function isHeadlessTextureEnv(): boolean {
    return typeof document === "undefined" && (typeof createImageBitmap === "undefined" || typeof self === "undefined");
}

function stubTextureInParser(parser: GLTFParser, textureIndex: number): Promise<THREE.Texture> {
    const tex = new THREE.Texture();
    tex.flipY = false;
    parser.associations.set(tex, { textures: textureIndex } as never);
    return Promise.resolve(tex);
}

function patchHeadlessTexturePlugins(parser: GLTFParser): void {
    const plugins = parser.plugins;
    if (!plugins)
        return;
    for (const extName of HEADLESS_TEXTURE_EXT_NAMES) {
        const existing = plugins[extName];
        if (!existing)
            continue;
        existing.loadTexture = (textureIndex: number): Promise<THREE.Texture> | null => {
            const textureDef = (parser.json as { textures?: Array<{ extensions?: Record<string, unknown> }> } | undefined)?.textures?.[textureIndex];
            if (!textureDef?.extensions?.[extName])
                return null;
            return stubTextureInParser(parser, textureIndex);
        };
    }
}

export function createHeadlessTexturePlugin(): (parser: GLTFParser) => GLTFLoaderPlugin {
    return (parser: GLTFParser): GLTFLoaderPlugin => ({
        name: "khr3_headless_texture",
        beforeRoot(): Promise<void> | null {
            patchHeadlessTexturePlugins(parser);
            return null;
        },
        loadTexture: (textureIndex: number): Promise<THREE.Texture> => stubTextureInParser(parser, textureIndex),
    });
}

function reqArr<T>(val: unknown, label: string): T[] {
    if (val === undefined)
        return [];
    if (!Array.isArray(val))
        throw new KhrValidationError(`${label} must be an array`);
    return val as T[];
}

type RawNode = NonNullable<RawGltfJson["nodes"]>[number];

function buildNodeGraphLookup(
    gltf: GLTF,
    rawNodes: NonNullable<RawGltfJson["nodes"]>,
    rawGltf: RawGltfJson | undefined,
    unattachedMeshes?: ReadonlyMap<number, THREE.Object3D>,
): {
    parentIdx: Int32Array;
    nodeNames: string[];
    resolveObj: (idx: number) => THREE.Object3D | undefined;
    resolveMeshObj: (meshIdx: number) => THREE.Object3D | undefined;
} {
    const parentIdx = new Int32Array(rawNodes.length).fill(-1);
    for (let i = 0; i < rawNodes.length; i++) {
        const node = rawNodes[i];
        if (!isObj(node))
            throw new KhrValidationError(`GLTF node[${i}] must be an object`);
        const label = typeof node.name === "string" && node.name.length > 0 ? node.name : String(i);
        if (node.children !== undefined) {
            if (!Array.isArray(node.children))
                throw new KhrValidationError(`GLTF node "${label}" children must be an array`);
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
        if (!isObj(sceneDef))
            throw new KhrValidationError(`GLTF scene[${sceneIdx}] must be an object`);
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
            if (inActiveScene.has(cur))
                continue;
            inActiveScene.add(cur);
            const children = rawNodes[cur].children;
            if (children)
                for (const c of children) stack.push(c);
        }
    }
    else {
        for (let i = 0; i < rawNodes.length; i++)
            inActiveScene.add(i);
    }

    const rootSet = sceneRoots ? new Set(sceneRoots) : undefined;
    for (const i of inActiveScene) {
        const children = rawNodes[i].children;
        if (children) {
            for (const c of children) {
                if (parentIdx[c] !== -1 || rootSet?.has(c)) {
                    const label = typeof rawNodes[c].name === "string" && rawNodes[c].name!.length > 0 ? rawNodes[c].name! : String(c);
                    throw new KhrValidationError(`GLTF node "${label}" has multiple parents in active scene`);
                }
                for (let anc = i; anc !== -1; anc = parentIdx[anc]) {
                    if (anc === c) {
                        const label = typeof rawNodes[c].name === "string" && rawNodes[c].name!.length > 0 ? rawNodes[c].name! : String(c);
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
        const rawName = rawNodes[idx].name;
        let name = typeof rawName === "string" && rawName.length > 0 ? rawName : `node_${idx}`;
        if (dedupe) {
            if (usedNames.has(name))
                name = `${name}_${idx}`;
            while (usedNames.has(name))
                name = `${name}_`;
            usedNames.add(name);
        }
        nodeNames[idx] = name;
    };
    for (let i = 0; i < rawNodes.length; i++)
        if (inActiveScene.has(i)) assignName(i, true);
    for (let i = 0; i < rawNodes.length; i++)
        if (!inActiveScene.has(i)) assignName(i, false);

    const byNodeIdx = new Map<number, THREE.Object3D>();
    const byMeshIdx = new Map<number, THREE.Object3D>();
    const byName = new Map<string, THREE.Object3D>();
    gltf.scene.traverse((obj) => {
        const assoc = gltf.parser?.associations?.get(obj) as { nodes?: number; meshes?: number } | undefined;
        const nIdx = assoc?.nodes;
        if (typeof nIdx === "number" && inActiveScene.has(nIdx) && !byNodeIdx.has(nIdx))
            byNodeIdx.set(nIdx, obj);
        const mIdx = assoc?.meshes;
        if (typeof mIdx === "number" && !byMeshIdx.has(mIdx))
            byMeshIdx.set(mIdx, obj);
        if (obj.name && !byName.has(obj.name))
            byName.set(obj.name, obj);
    });

    const resolveObj = (idx: number): THREE.Object3D | undefined => {
        if (idx < 0 || idx >= rawNodes.length || !inActiveScene.has(idx))
            return undefined;
        const hit = byNodeIdx.get(idx);
        if (hit)
            return hit;
        const name = nodeNames[idx];
        const sanitized = THREE.PropertyBinding.sanitizeNodeName(name);
        return byName.get(name) ?? byName.get(sanitized) ?? gltf.scene.getObjectByName(name);
    };

    const resolveMeshObj = (meshIdx: number): THREE.Object3D | undefined => {
        const unattached = unattachedMeshes?.get(meshIdx);
        if (unattached)
            return unattached;
        for (let i = 0; i < rawNodes.length; i++) {
            if (rawNodes[i].mesh === meshIdx) {
                const nodeObj = resolveObj(i);
                if (nodeObj)
                    return nodeObj;
            }
        }
        return byMeshIdx.get(meshIdx);
    };

    return {
        parentIdx,
        nodeNames,
        resolveObj,
        resolveMeshObj,
    };
}

function findOwnerBodyIdx(idx: number, parentIdx: Int32Array, rawNodes: readonly RawNode[]): number {
    for (let p = parentIdx[idx]; p !== -1; p = parentIdx[p]) {
        if (rawNodes[p].extensions?.KHR_physics_rigid_bodies?.motion)
            return p;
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
): KhrColliderShape {
    if (ref.kind === "implicit") {
        return shapes[ref.shape];
    }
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
        if (!target)
            throw new KhrValidationError(`Node "${ownerName}" references missing mesh node "${meshName}"`);
        return extractMeshColliderShape(target, meshName, ref.convexHull);
    }
    const meshIdx = ref.mesh!;
    const meshTarget = resolveMeshObj(meshIdx);
    const meshDef = rawMeshes[meshIdx];
    const meshName = typeof meshDef?.name === "string" && meshDef.name.length > 0 ? meshDef.name : `mesh_${meshIdx}`;
    if (!meshTarget)
        throw new KhrValidationError(`Node "${ownerName}" references missing mesh "${meshName}" (${meshIdx})`);
    meshTarget.updateMatrixWorld(true);
    return extractMeshColliderShape(meshTarget, meshName, ref.convexHull);
}

function resolveColliderShape(
    col: unknown,
    ownerName: string,
    shapes: readonly KhrImplicitShape[],
    rawNodes: readonly RawNode[],
    rawMeshes: readonly Record<string, unknown>[],
    nodeNames: readonly string[],
    resolveObj: (idx: number) => THREE.Object3D | undefined,
    resolveMeshObj: (meshIdx: number) => THREE.Object3D | undefined,
): KhrColliderShape {
    if (!isObj(col))
        throw new KhrValidationError(`Node "${ownerName}" has invalid collider (expected object)`);
    const ref = validateColliderGeometryRef(col.geometry, ownerName, shapes.length, rawNodes.length, rawMeshes.length);
    return resolveGeometryShape(ref, ownerName, "collider", shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj);
}

// Native joints need a parent before a child. Orient a spanning forest while
// retaining the full, original list (including loops) for asset consumers.
function orientTree(bodies: KhrBodySpec[], links: KhrJointSpec[], diagnostics: string[]) {
    const byName = new Map(bodies.map(b => [b.nodeName, b]));
    const adjacent = new Map(bodies.map(b => [b.nodeName, new Set<KhrJointSpec>()]));
    const incoming = new Set<string>();
    for (const j of links) {
        adjacent.get(j.nodeName)!.add(j);
        adjacent.get(j.connectedNodeName)!.add(j);
        incoming.add(j.nodeName);
    }
    const visited = new Set<string>();
    const used = new Set<KhrJointSpec>();
    const rank = (b: KhrBodySpec) => !b.hasExplicitMotion ? 0 : b.isKinematic ? 1 : incoming.has(b.nodeName) ? 3 : 2;
    for (const root of [...bodies].sort((a, b) => rank(a) - rank(b))) {
        if (visited.has(root.nodeName)) continue;
        visited.add(root.nodeName);
        const queue = [root.nodeName];
        for (const parent of queue) for (const j of adjacent.get(parent)!) {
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
            byName.get(child)!.joint = reverse ? {
                ...j, nodeName: child, connectedNodeName: parent,
                anchor1: j.anchor2, anchor2: j.anchor1, frame1: j.frame2, frame2: j.frame1,
                axis: [-j.axis[0], -j.axis[1], -j.axis[2]],
            } : j;
        }
    }
}

export function extractKhrBundleFromGltf(
    gltf: GLTF,
    unattachedMeshes?: ReadonlyMap<number, THREE.Object3D>,
): KhrAssetBundle {
    if (!gltf.scene)
        throw new KhrValidationError("GLTF asset has no active scene");
    gltf.scene.updateMatrixWorld(true);
    const json = gltf.parser?.json as RawGltfJson | undefined;
    if (!json)
        throw new KhrValidationError("GLTFParser is missing parsed JSON");
    if (json.extensions !== undefined && !isObj(json.extensions))
        throw new KhrValidationError("glTF extensions must be an object");

    const khrPhys = json.extensions?.KHR_physics_rigid_bodies;
    if (khrPhys !== undefined && !isObj(khrPhys))
        throw new KhrValidationError("KHR_physics_rigid_bodies extension must be an object");
    const khrShapes = json.extensions?.KHR_implicit_shapes;
    if (khrShapes !== undefined && !isObj(khrShapes))
        throw new KhrValidationError("KHR_implicit_shapes extension must be an object");
    const shapes = reqArr<Record<string, unknown>>(khrShapes?.shapes, "KHR_implicit_shapes.shapes").map((s, i) => decodeShape(s, i));
    const materials = reqArr<Record<string, unknown>>(khrPhys?.physicsMaterials, "KHR_physics_rigid_bodies.physicsMaterials");
    const collisionFilters = readCollisionFilters(reqArr<Record<string, unknown>>(khrPhys?.collisionFilters, "KHR_physics_rigid_bodies.collisionFilters"));
    const joints = reqArr<Record<string, unknown>>(khrPhys?.physicsJoints, "KHR_physics_rigid_bodies.physicsJoints");
    const rawNodes = reqArr<RawNode>(json.nodes, "glTF nodes");
    const rawMeshes = reqArr<Record<string, unknown>>(json.meshes, "glTF meshes");

    const { parentIdx, nodeNames, resolveObj, resolveMeshObj } = buildNodeGraphLookup(gltf, rawNodes, json, unattachedMeshes);
    const bodies: KhrBodySpec[] = [];
    const diagnostics: string[] = [];
    const links: KhrJointSpec[] = [];
    const ownerOf = (i: number) => {
        if (rawNodes[i].extensions?.KHR_physics_rigid_bodies?.motion !== undefined) return i;
        const ancestor = findOwnerBodyIdx(i, parentIdx, rawNodes);
        return ancestor === -1 ? i : ancestor;
    };
    // A bare attachment without a motion ancestor represents a fixed reference.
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
        const raw = rawNodes[i];
        const name = nodeNames[i];
        const obj = resolveObj(i);
        if (!obj)
            continue;
        const phys = raw.extensions?.KHR_physics_rigid_bodies ?? {};
        if (!isObj(phys)) throw new KhrValidationError(`Invalid physics on "${name}"`);
        if (phys.motion === undefined && phys.collider === undefined && !references.has(i)) continue;
        if (ownerOf(i) !== i) continue;
        const motion = decodeMotion(
            (phys.motion ?? {}) as Record<string, unknown>,
            phys.motion !== undefined,
            name,
        );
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
        if (!isObj(j) || typeof j.connectedNode !== "number" || !Number.isInteger(j.connectedNode) ||
            typeof j.joint !== "number" || !Number.isInteger(j.joint) ||
            (j.enableCollision !== undefined && typeof j.enableCollision !== "boolean"))
            throw new KhrValidationError(`Invalid joint on "${nodeNames[i]}"`);
        const second = resolveObj(j.connectedNode);
        if (!second) throw new KhrValidationError(`Missing connectedNode on "${nodeNames[i]}"`);
        const a = bodyByIdx.get(ownerOf(i))!, b = bodyByIdx.get(ownerOf(j.connectedNode))!;
        const definition = joints[j.joint];
        const decoded = decodeJointConstraints(definition, j.joint, nodeNames[i]);
        // Older geometry.node files linked motion origins directly, using the
        // initial pose as zero travel. Keep that convention confined to those files.
        const collider = node.extensions?.KHR_physics_rigid_bodies?.collider;
        const legacy = first === a.object && second === b.object && isObj(collider) &&
            isObj(collider.geometry) && collider.geometry.node !== undefined;
        if (legacy) diagnostics.push(`${a.nodeName}: legacy geometry.node body link uses initial pose as joint zero`);
        const parent = legacy ? b : a, child = legacy ? a : b;
        const p = computeRelativePose(parent.object, first);
        const c = computeRelativePose(child.object, legacy ? first : second);
        if (decoded.unsupported) diagnostics.push(`${nodeNames[i]}: ${decoded.unsupported}`);
        links.push({
            ...decoded, definition, index: j.joint, nodeName: child.nodeName, connectedNodeName: parent.nodeName,
            attachmentNodeNames: [nodeNames[i], nodeNames[j.connectedNode]],
            anchor1: p.localPosition, frame1: p.localQuaternion,
            anchor2: c.localPosition, frame2: c.localQuaternion, enableCollision: Boolean(j.enableCollision),
        });
    }
    orientTree(bodies, links, diagnostics);

    for (let i = 0; i < rawNodes.length; i++) {
        const rawCol = rawNodes[i].extensions?.KHR_physics_rigid_bodies?.collider;
        if (rawCol === undefined)
            continue;
        const obj = resolveObj(i);
        if (!obj)
            continue;
        const ownerIdx = bodyByIdx.has(i) ? i : findOwnerBodyIdx(i, parentIdx, rawNodes);
        const owner = bodyByIdx.get(ownerIdx);
        if (!owner)
            continue;
        const shape = resolveColliderShape(rawCol, nodeNames[i], shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj);
        const colDef = rawCol as { physicsMaterial?: unknown; collisionFilter?: unknown };
        const rel = ownerIdx === i
            ? { localPosition: [0, 0, 0] as [number, number, number], localQuaternion: [0, 0, 0, 1] as [number, number, number, number] }
            : computeRelativePose(owner.object, obj);
        const mat = decodePhysicsMaterial(materials, colDef.physicsMaterial, nodeNames[i]);
        let filter: number | undefined;
        if (colDef.collisionFilter !== undefined) {
            if (typeof colDef.collisionFilter !== "number" || !Number.isInteger(colDef.collisionFilter) ||
                colDef.collisionFilter < 0 || colDef.collisionFilter >= collisionFilters.length) {
                throw new KhrValidationError(`Node "${nodeNames[i]}" references out-of-bounds collisionFilter ${String(colDef.collisionFilter)}`);
            }
            filter = colDef.collisionFilter;
        }
        owner.colliders.push({
            shape: scaleColliderShape(shape, obj),
            localPosition: rel.localPosition,
            localQuaternion: rel.localQuaternion,
            ...mat,
            ...(filter === undefined ? {} : { collisionFilter: filter }),
        });
    }

    const triggerRefs = new Map<number, KhrTriggerDefRef>();
    for (let i = 0; i < rawNodes.length; i++) {
        const phys = rawNodes[i].extensions?.KHR_physics_rigid_bodies;
        if (!isObj(phys) || phys.trigger === undefined || !resolveObj(i))
            continue;
        triggerRefs.set(i, validateTriggerDef(phys.trigger, i, nodeNames[i], rawNodes, parentIdx, shapes.length, rawMeshes.length, collisionFilters.length));
    }
    const motionOwnerIdx = (idx: number): number =>
        isObj(rawNodes[idx].extensions?.KHR_physics_rigid_bodies?.motion) ? idx : findOwnerBodyIdx(idx, parentIdx, rawNodes);
    const triggers: KhrTriggerSpec[] = [];
    for (const [idx, ref] of triggerRefs) {
        if (ref.kind !== "geometry")
            continue;
        const ownerIdx = motionOwnerIdx(idx);
        if (ownerIdx !== -1 && !bodyByIdx.has(ownerIdx))
            continue;
        const obj = resolveObj(idx)!;
        let pose: { localPosition: [number, number, number]; localQuaternion: [number, number, number, number] };
        if (ownerIdx === idx) {
            pose = { localPosition: [0, 0, 0], localQuaternion: [0, 0, 0, 1] };
        }
        else if (ownerIdx === -1) {
            obj.getWorldPosition(_nodePos);
            obj.getWorldQuaternion(_nodeQuat);
            pose = { localPosition: [_nodePos.x, _nodePos.y, _nodePos.z], localQuaternion: [_nodeQuat.x, _nodeQuat.y, _nodeQuat.z, _nodeQuat.w] };
        }
        else {
            pose = computeRelativePose(bodyByIdx.get(ownerIdx)!.object, obj);
        }
        triggers.push({
            nodeName: nodeNames[idx],
            ownerBodyNodeName: ownerIdx === -1 ? null : bodyByIdx.get(ownerIdx)!.nodeName,
            shape: scaleColliderShape(resolveGeometryShape(ref.geometry, nodeNames[idx], "trigger", shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj), obj),
            ...(ref.collisionFilter === undefined ? {} : { collisionFilter: ref.collisionFilter }),
            ...pose,
            object: obj,
        });
    }

    return {
        scene: gltf.scene,
        json, collisionFilters, joints: links, diagnostics,
        bodies,
        triggers,
    };
}

export function createKhrGltfPlugin(): (parser: GLTFParser) => GLTFLoaderPlugin {
    return (parser: GLTFParser): GLTFLoaderPlugin => {
        const headless = isHeadlessTextureEnv();
        return {
            name: "KHR_physics_rigid_bodies",
            ...(headless
                ? {
                    beforeRoot(): Promise<void> | null {
                        patchHeadlessTexturePlugins(parser);
                        return null;
                    },
                    loadTexture: (textureIndex: number): Promise<THREE.Texture> => stubTextureInParser(parser, textureIndex),
                }
                : {}),
            afterRoot(gltf: GLTF): Promise<void> | null {
                const json = gltf.parser?.json as RawGltfJson | undefined;
                const neededMeshes = new Set<number>();
                if (json && Array.isArray(json.nodes) && Array.isArray(json.meshes)) {
                    const attachedMeshes = new Set<number>();
                    gltf.scene?.traverse((obj) => {
                        const assoc = gltf.parser?.associations?.get(obj) as { meshes?: number } | undefined;
                        if (typeof assoc?.meshes === "number")
                            attachedMeshes.add(assoc.meshes);
                    });
                    for (const node of json.nodes) {
                        const phys = node?.extensions?.KHR_physics_rigid_bodies as Record<string, { geometry?: { node?: unknown; mesh?: unknown } } | undefined> | undefined;
                        for (const geo of [phys?.collider, phys?.trigger]) {
                            const m = geo?.geometry?.mesh;
                            if (geo?.geometry?.node === undefined && typeof m === "number" && Number.isInteger(m) && m >= 0 && m < json.meshes.length && !attachedMeshes.has(m)) {
                                neededMeshes.add(m);
                            }
                        }
                    }
                }
                const finalize = (unattached?: ReadonlyMap<number, THREE.Object3D>): void => {
                    try {
                        gltf.userData[KHR_BUNDLE_USERDATA_KEY] = extractKhrBundleFromGltf(gltf, unattached);
                    }
                    catch (error) {
                        disposeSceneGpuResources([gltf.scene]);
                        throw error;
                    }
                };
                if (neededMeshes.size === 0) {
                    finalize();
                    return null;
                }
                return Promise.all(
                    [...neededMeshes].map(async (mIdx) => [mIdx, await gltf.parser.getDependency("mesh", mIdx) as THREE.Object3D] as const),
                ).then((entries) => {
                    finalize(new Map(entries));
                });
            },
        };
    };
}

export async function loadKhrGlb(source: ArrayBuffer | Uint8Array, options?: LoadKhrGlbOptions): Promise<KhrAssetBundle> {
    const buf = source instanceof ArrayBuffer
        ? source
        : (source.byteOffset === 0 && source.byteLength === source.buffer.byteLength && source.buffer instanceof ArrayBuffer
            ? source.buffer
            : source.buffer.slice(source.byteOffset, source.byteOffset + source.byteLength) as ArrayBuffer);
    validateGlbHeader(buf);
    const loader = options?.loader ?? new GLTFLoader();
    if (!options?.loader || options?.dracoDecoderPath !== undefined || options?.ktx2TranscoderPath !== undefined || options?.ktx2Loader !== undefined)
        attachStandardGltfDecoders(loader, options?.dracoDecoderPath, options?.ktx2TranscoderPath, options?.ktx2Loader);
    const plugin = createKhrGltfPlugin();
    loader.register(plugin);
    try {
        const toErr = (err: unknown): KhrValidationError =>
            err instanceof KhrValidationError
                ? err
                : new KhrValidationError(err instanceof Error ? err.message : "Failed to parse GLB");
        const gltf = await new Promise<{ userData: Record<string, unknown> }>((resolve, reject) => {
            loader.parse(buf, "", resolve as never, (err) => reject(toErr(err)));
        });
        const bundle = gltf.userData[KHR_BUNDLE_USERDATA_KEY] as KhrAssetBundle | undefined;
        if (!bundle)
            throw new KhrValidationError("Missing parsed KHR bundle on GLTF userData");
        return bundle;
    }
    finally {
        loader.unregister(plugin);
    }
}

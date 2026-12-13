import * as THREE from "three";
import { DRACOLoader } from "three/examples/jsm/loaders/DRACOLoader.js";
import { GLTFLoader, type GLTF, type GLTFLoaderPlugin, type GLTFParser } from "three/examples/jsm/loaders/GLTFLoader.js";
import { KTX2Loader } from "three/examples/jsm/loaders/KTX2Loader.js";
import { MeshoptDecoder } from "three/examples/jsm/libs/meshopt_decoder.module.js";
import {
    collectNodeSockets,
    decodeBreakawaySpec,
    decodeCollisionGroups,
    decodeJoint,
    decodeMotion,
    decodePhysicsMaterial,
    decodePropellerTag,
    decodeShape,
    decodeWheelTag,
    extractDefaultBodyRole,
    type KhrNodeMeta,
    type KhrTemplateMeta,
} from "./decoders.js";
import { disposeSceneGpuResources } from "./clone.js";
import { type KhrTriggerDefRef, type RawGltfJson, validateColliderGeometryRef, validateGlbHeader, validateTriggerDef } from "./glb.js";
import {
    assertSceneIdentityWorldScale,
    computeAssemblyMassAndCom,
    computeRelativePose,
    extractMeshColliderShape,
    readFiniteVec3,
    resolveBodyMassFromColliders,
} from "./inertia.js";
import {
    type EcctrlPropellerTag,
    type EcctrlWheelTag,
    isObj,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrCarConfig,
    type KhrColliderShape,
    type KhrDroneConfig,
    type KhrFlightConfig,
    type KhrImplicitShape,
    type KhrPluginOptions,
    type KhrSocketPose,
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

const templateMetaMap = new WeakMap<THREE.Object3D, KhrTemplateMeta>();

export function applyKhrCustomExtractors(
    clonedBundle: KhrAssetBundle,
    templateBundle: KhrAssetBundle,
    extractRole?: KhrPluginOptions["extractRole"],
    isSocketNode?: KhrPluginOptions["isSocketNode"],
): void {
    const meta = templateMetaMap.get(templateBundle.scene);
    if (!meta)
        return;
    if (extractRole) {
        for (let i = 0; i < clonedBundle.bodies.length; i++) {
            const rawBody = meta.bodies[i];
            const dstBody = clonedBundle.bodies[i];
            if (!rawBody || !dstBody)
                continue;
            const role = extractRole(rawBody.nodeName, rawBody.extras) ?? extractDefaultBodyRole(rawBody.extras);
            dstBody.role = role;
            if (dstBody.joint)
                dstBody.joint.role = role;
        }
    }
    if (isSocketNode) {
        const sockets: Record<string, [number, number, number]> = Object.create(null);
        const socketPoses: Record<string, KhrSocketPose> = Object.create(null);
        for (const [k, v] of Object.entries(templateBundle.sockets))
            sockets[k] = [...v];
        for (const [k, pose] of Object.entries(templateBundle.socketPoses)) {
            socketPoses[k] = {
                name: pose.name,
                position: [...pose.position],
                quaternion: [...pose.quaternion],
                parentPartName: pose.parentPartName,
            };
        }
        for (const node of meta.nodes) {
            const custom = isSocketNode(node.nodeName, node.extras);
            if (custom || node.extras.isIkAnchor === true || typeof node.extras.socketId === "string") {
                const key = typeof custom === "string" && custom.length > 0
                    ? custom
                    : (typeof node.extras.socketId === "string" ? node.extras.socketId : node.nodeName);
                sockets[key] = [...node.worldPosition];
                if (/^(?:socket|ik)_/i.test(node.nodeName)) {
                    socketPoses[node.nodeName] ??= {
                        name: node.nodeName,
                        position: [...node.worldPosition],
                        quaternion: [...node.worldQuaternion],
                        parentPartName: node.parentPartName,
                    };
                }
            }
            if (node.contactDots) {
                for (const [role, pos] of node.contactDots)
                    sockets[role] = [...pos];
            }
        }
        for (const [key, pos] of meta.ikSockets)
            sockets[key] = [...pos];
        clonedBundle.sockets = sockets;
        clonedBundle.socketPoses = socketPoses;
    }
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

function resolveParentPartName(
    idx: number,
    parentIdx: Int32Array,
    rawNodes: readonly RawNode[],
    nodeNames: readonly string[],
): string | null {
    for (let p = parentIdx[idx]; p !== -1; p = parentIdx[p]) {
        const rawName = rawNodes[p].name;
        if (typeof rawName === "string" && rawName.length > 0)
            return nodeNames[p];
    }
    return null;
}

function findOwnerBodyIdx(idx: number, parentIdx: Int32Array, rawNodes: readonly RawNode[]): number {
    for (let p = parentIdx[idx]; p !== -1; p = parentIdx[p]) {
        if (rawNodes[p].extensions?.KHR_physics_rigid_bodies?.motion)
            return p;
    }
    return -1;
}

function resolveConnectedBodyIdx(cIdx: number, parentIdx: Int32Array, rawNodes: readonly RawNode[]): number {
    const phys = rawNodes[cIdx]?.extensions?.KHR_physics_rigid_bodies;
    const hasOwnBody = isObj(phys) && (
        phys.motion !== undefined ||
        ((phys.collider !== undefined || phys.joint !== undefined) && findOwnerBodyIdx(cIdx, parentIdx, rawNodes) === -1)
    );
    if (hasOwnBody)
        return cIdx;
    const owner = findOwnerBodyIdx(cIdx, parentIdx, rawNodes);
    return owner !== -1 ? owner : cIdx;
}

function isInsideRotor(idx: number, parentIdx: Int32Array, rawNodes: readonly RawNode[]): boolean {
    for (let p = idx; p !== -1; p = parentIdx[p]) {
        const node = rawNodes[p];
        const ex = node.extras;
        if (isObj(ex) && (ex.ecctrlWheel !== undefined || ex.ecctrlPropeller !== undefined))
            return true;
        if (isObj(node.extensions) && (node.extensions.OMI_vehicle_wheel !== undefined || node.extensions.OMI_vehicle_thruster !== undefined))
            return true;
    }
    return false;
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

export function extractKhrBundleFromGltf(
    gltf: GLTF,
    options?: KhrPluginOptions,
    unattachedMeshes?: ReadonlyMap<number, THREE.Object3D>,
): KhrAssetBundle {
    if (!gltf.scene)
        throw new KhrValidationError("GLTF asset has no active scene");
    assertSceneIdentityWorldScale(gltf.scene);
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
    const omiExt = json.extensions?.OMI_vehicle_wheel;
    if (omiExt !== undefined && (!isObj(omiExt) || !Array.isArray(omiExt.wheels))) {
        throw new KhrValidationError("OMI_vehicle_wheel.wheels must be an array");
    }
    const omiThrusterExt = json.extensions?.OMI_vehicle_thruster;
    if (omiThrusterExt !== undefined && (!isObj(omiThrusterExt) || !Array.isArray(omiThrusterExt.thrusters))) {
        throw new KhrValidationError("OMI_vehicle_thruster.thrusters must be an array");
    }

    const omiWheels = omiExt ? (omiExt.wheels as unknown[]) : [];
    const omiThrusters = omiThrusterExt ? (omiThrusterExt.thrusters as unknown[]) : [];
    const shapes = reqArr<Record<string, unknown>>(khrShapes?.shapes, "KHR_implicit_shapes.shapes").map((s, i) => decodeShape(s, i));
    const materials = reqArr<Record<string, unknown>>(khrPhys?.physicsMaterials, "KHR_physics_rigid_bodies.physicsMaterials");
    const collisionGroups = decodeCollisionGroups(reqArr<Record<string, unknown>>(khrPhys?.collisionFilters, "KHR_physics_rigid_bodies.collisionFilters"));
    const joints = reqArr<Record<string, unknown>>(khrPhys?.physicsJoints, "KHR_physics_rigid_bodies.physicsJoints");
    const rawNodes = reqArr<RawNode>(json.nodes, "glTF nodes");
    const rawMeshes = reqArr<Record<string, unknown>>(json.meshes, "glTF meshes");

    const { parentIdx, nodeNames, resolveObj, resolveMeshObj } = buildNodeGraphLookup(gltf, rawNodes, json, unattachedMeshes);
    const nodeMetas: KhrNodeMeta[] = [];
    const sockets: Record<string, [number, number, number]> = Object.create(null);
    const socketPoses: Record<string, KhrSocketPose> = Object.create(null);

    for (let i = 0; i < rawNodes.length; i++) {
        const obj = resolveObj(i);
        if (!obj)
            continue;
        const rawExt = rawNodes[i].extensions;
        if (rawExt !== undefined && !isObj(rawExt))
            throw new KhrValidationError(`Node "${nodeNames[i]}" has invalid extensions`);
        const extras = isObj(rawNodes[i].extras) ? rawNodes[i].extras! : {};
        const parentPartName = resolveParentPartName(i, parentIdx, rawNodes, nodeNames);
        nodeMetas.push(collectNodeSockets(obj, nodeNames[i], extras, sockets, options?.isSocketNode, socketPoses, parentPartName));
    }

    const bodies: KhrBodySpec[] = [];
    const bodyMetas: Array<{ nodeName: string; extras: Record<string, unknown> }> = [];
    const bodyByIdx = new Map<number, KhrBodySpec>();
    const wheels: EcctrlWheelTag[] = [];
    const propellers: EcctrlPropellerTag[] = [];

    for (let i = 0; i < rawNodes.length; i++) {
        const raw = rawNodes[i];
        const name = nodeNames[i];
        const obj = resolveObj(i);
        if (!obj)
            continue;
        const extras = isObj(raw.extras) ? raw.extras : {};
        const hasOmiWheel = isObj(raw.extensions) && raw.extensions.OMI_vehicle_wheel !== undefined;
        const hasOmiThruster = isObj(raw.extensions) && raw.extensions.OMI_vehicle_thruster !== undefined;
        if (extras.ecctrlWheel !== undefined || extras.ecctrlPropeller !== undefined || hasOmiWheel || hasOmiThruster) {
            if (parentIdx[i] !== -1 && isInsideRotor(parentIdx[i], parentIdx, rawNodes)) {
                throw new KhrValidationError(`Nested rotor "${name}" inside detached rotor is unsupported`);
            }
            if ((extras.ecctrlPropeller !== undefined || hasOmiThruster) && (extras.ecctrlWheel !== undefined || hasOmiWheel)) {
                throw new KhrValidationError(`Node "${name}" cannot be both wheel and propeller/thruster`);
            }
            if (extras.ecctrlPropeller !== undefined || hasOmiThruster) {
                let rawOmiThruster: unknown;
                if (hasOmiThruster) {
                    const omiRef = raw.extensions!.OMI_vehicle_thruster;
                    if (!isObj(omiRef) || typeof omiRef.thruster !== "number" || !Number.isInteger(omiRef.thruster) ||
                        omiRef.thruster < 0 || omiRef.thruster >= omiThrusters.length) {
                        throw new KhrValidationError(`Node "${name}" references invalid OMI_vehicle_thruster.thruster ${String(isObj(omiRef) ? omiRef.thruster : omiRef)}`);
                    }
                    rawOmiThruster = omiThrusters[omiRef.thruster];
                }
                propellers.push(decodePropellerTag(obj, name, extras.ecctrlPropeller, gltf.scene, rawOmiThruster));
            }
            else {
                let rawOmiWheel: unknown;
                if (hasOmiWheel) {
                    const omiRef = raw.extensions!.OMI_vehicle_wheel;
                    if (!isObj(omiRef) || typeof omiRef.wheel !== "number" || !Number.isInteger(omiRef.wheel) ||
                        omiRef.wheel < 0 || omiRef.wheel >= omiWheels.length) {
                        throw new KhrValidationError(`Node "${name}" references invalid OMI_vehicle_wheel.wheel ${String(isObj(omiRef) ? omiRef.wheel : omiRef)}`);
                    }
                    rawOmiWheel = omiWheels[omiRef.wheel];
                }
                wheels.push(decodeWheelTag(obj, name, extras.ecctrlWheel, gltf.scene, rawOmiWheel));
            }
            continue;
        }
        if (isInsideRotor(i, parentIdx, rawNodes))
            continue;
        const phys = raw.extensions?.KHR_physics_rigid_bodies;
        if (phys === undefined)
            continue;
        if (!isObj(phys))
            throw new KhrValidationError(`Node "${name}" has invalid KHR_physics_rigid_bodies`);
        if (phys.motion === undefined && phys.collider === undefined && phys.joint === undefined)
            continue;
        if (phys.motion === undefined && findOwnerBodyIdx(i, parentIdx, rawNodes) !== -1) {
            if (phys.joint !== undefined)
                throw new KhrValidationError(`Node "${name}" has joint without motion`);
            continue;
        }
        if (phys.motion !== undefined && !isObj(phys.motion))
            throw new KhrValidationError(`Node "${name}" has invalid motion`);

        const motion = decodeMotion(
            (phys.motion ?? {}) as Record<string, unknown>,
            phys.motion !== undefined,
            name,
        );
        const role = options?.extractRole?.(name, extras) ?? extractDefaultBodyRole(extras);
        let joint: KhrBodySpec["joint"] = null;
        if (phys.joint !== undefined) {
            if (!isObj(phys.joint))
                throw new KhrValidationError(`Node "${name}" has invalid joint`);
            const rawJ = phys.joint;
            if (typeof rawJ.joint !== "number" || !Number.isInteger(rawJ.joint) || rawJ.joint < 0 || rawJ.joint >= joints.length)
                throw new KhrValidationError(`Joint on "${name}" references out-of-bounds joint index ${String(rawJ.joint)}`);
            if (typeof rawJ.connectedNode !== "number" || !Number.isInteger(rawJ.connectedNode) || rawJ.connectedNode < 0 || rawJ.connectedNode >= rawNodes.length)
                throw new KhrValidationError(`Joint on "${name}" references out-of-bounds connectedNode index ${String(rawJ.connectedNode)}`);
            if (rawJ.enableCollision !== undefined && typeof rawJ.enableCollision !== "boolean")
                throw new KhrValidationError(`Joint on "${name}" has non-boolean enableCollision`);

            const cIdx = resolveConnectedBodyIdx(rawJ.connectedNode, parentIdx, rawNodes);
            const cName = nodeNames[cIdx] ?? `node_${cIdx}`;
            const cObj = resolveObj(cIdx);
            if (!cObj || !resolveObj(rawJ.connectedNode))
                throw new KhrValidationError(`Joint on "${name}" targets missing connectedNode "${cName}"`);
            if (cIdx === i)
                throw new KhrValidationError(`Joint on "${name}" cannot connect to itself`);
            if (isInsideRotor(rawJ.connectedNode, parentIdx, rawNodes) || isInsideRotor(cIdx, parentIdx, rawNodes))
                throw new KhrValidationError(`Joint on "${name}" cannot target detached rotor "${cName}"`);
            joint = decodeJoint(joints, rawJ.joint, name, cObj, obj, Boolean(rawJ.enableCollision), role, cName);
        }
        obj.getWorldPosition(_nodePos);
        obj.getWorldQuaternion(_nodeQuat);
        const breakaway = decodeBreakawaySpec(extras.breakaway);
        const spec: KhrBodySpec = {
            nodeName: name,
            ...motion,
            localPosition: [_nodePos.x, _nodePos.y, _nodePos.z],
            localQuaternion: [_nodeQuat.x, _nodeQuat.y, _nodeQuat.z, _nodeQuat.w],
            colliders: [],
            joint,
            ...(breakaway ? { breakaway } : {}),
            object: obj,
            role,
        };
        bodies.push(spec);
        bodyMetas.push({ nodeName: name, extras });
        bodyByIdx.set(i, spec);
    }

    for (let i = 0; i < rawNodes.length; i++) {
        if (isInsideRotor(i, parentIdx, rawNodes))
            continue;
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
        let colGroups: number | undefined;
        if (colDef.collisionFilter !== undefined) {
            if (typeof colDef.collisionFilter !== "number" || !Number.isInteger(colDef.collisionFilter) ||
                colDef.collisionFilter < 0 || colDef.collisionFilter >= collisionGroups.length) {
                throw new KhrValidationError(`Node "${nodeNames[i]}" references out-of-bounds collisionFilter ${String(colDef.collisionFilter)}`);
            }
            colGroups = collisionGroups[colDef.collisionFilter];
        }
        owner.colliders.push({
            shape,
            localPosition: rel.localPosition,
            localQuaternion: rel.localQuaternion,
            ...mat,
            ...(colGroups === undefined ? {} : { collisionGroups: colGroups }),
        });
    }

    const triggerRefs = new Map<number, KhrTriggerDefRef>();
    for (let i = 0; i < rawNodes.length; i++) {
        const phys = rawNodes[i].extensions?.KHR_physics_rigid_bodies;
        if (!isObj(phys) || phys.trigger === undefined || isInsideRotor(i, parentIdx, rawNodes) || !resolveObj(i))
            continue;
        triggerRefs.set(i, validateTriggerDef(phys.trigger, i, nodeNames[i], rawNodes, parentIdx, shapes.length, rawMeshes.length, collisionGroups.length));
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
            shape: resolveGeometryShape(ref.geometry, nodeNames[idx], "trigger", shapes, rawNodes, rawMeshes, nodeNames, resolveObj, resolveMeshObj),
            ...pose,
            object: obj,
        });
    }

    for (const body of bodies) {
        if (!body.isKinematic && !body.hasExplicitInertia) {
            const solved = resolveBodyMassFromColliders(
                body.colliders,
                body.mass,
                body.hasExplicitCom ? body.centerOfMass : null,
                body.hasExplicitInertiaOrientation ? body.inertiaOrientation : null,
                body.nodeName,
            );
            body.centerOfMass = solved.centerOfMass;
            body.inertiaDiagonal = solved.inertiaDiagonal;
            body.inertiaOrientation = solved.inertiaOrientation;
        }
    }

    const { totalDynamicMass, centerOfMass } = computeAssemblyMassAndCom(bodies);
    const ikSockets: Array<[string, [number, number, number]]> = [];
    const sceneExtras = json.scenes?.[json.scene ?? 0]?.extras ?? json.extras;
    if (sceneExtras?.ikSockets !== undefined) {
        if (!isObj(sceneExtras.ikSockets))
            throw new KhrValidationError("scene.extras.ikSockets must be an object");
        for (const [k, v] of Object.entries(sceneExtras.ikSockets)) {
            const pos = readFiniteVec3(v, `scene.extras.ikSockets.${k}`);
            sockets[k] = pos;
            ikSockets.push([k, pos]);
        }
    }
    const rawTune = isObj(sceneExtras?.tune) ? sceneExtras.tune : (isObj(sceneExtras?.ecctrl) ? sceneExtras.ecctrl : undefined);
    const tune = rawTune as Partial<KhrCarConfig> | undefined;
    const droneTune = isObj(sceneExtras?.droneTune) ? (sceneExtras.droneTune as Partial<KhrDroneConfig>) : undefined;
    const flightTune = isObj(sceneExtras?.flightTune) ? (sceneExtras.flightTune as Partial<KhrFlightConfig>) : undefined;

    templateMetaMap.set(gltf.scene, { nodes: nodeMetas, bodies: bodyMetas, ikSockets });

    return {
        scene: gltf.scene,
        bodies,
        triggers,
        wheels,
        propellers,
        sockets,
        socketPoses,
        totalDynamicMass,
        centerOfMass,
        ...(tune ? { tune } : {}),
        ...(droneTune ? { droneTune } : {}),
        ...(flightTune ? { flightTune } : {}),
    };
}

export function createKhrGltfPlugin(options?: KhrPluginOptions): (parser: GLTFParser) => GLTFLoaderPlugin {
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
                        gltf.userData[KHR_BUNDLE_USERDATA_KEY] = extractKhrBundleFromGltf(gltf, options, unattached);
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
    const plugin = createKhrGltfPlugin(options);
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

import type * as THREE from "three";
import type { GLTF } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
    cloneKhrBundle as coreCloneKhrBundle,
    disposeKhrBundle as coreDisposeKhrBundle,
    exportKhrGlb as coreExportKhrGlb,
    extractKhrBundleFromGltf as coreExtractKhrBundleFromGltf,
    loadKhrGlb as coreLoadKhrGlb,
    patchGlbJsonChunk,
    type KhrAssetBundle as CoreKhrAssetBundle,
    type MutableGltfJson,
} from "@khr3/core";
import { hideColliderOnly } from "../colliderOnly.js";
import type { KhrAssetBundle, KhrExportNodeSpec, LoadKhrGlbOptions } from "./types.js";

export {
    COMBINE_MODES,
    KhrValidationError,
    PINNED_KHR_SPECS,
    isFiniteNum,
    isNonNegNum,
    isObj,
    isPosNum,
    exportJointKind,
    optFiniteNum,
} from "./compat.js";
export type { QuatTuple, Vec3Tuple } from "./compat.js";
export { computeRelativePose, extractMeshColliderShape } from "./compat.js";
export type {
    KhrAssetBundle,
    KhrAttachmentFrame,
    KhrBodySpec,
    KhrColliderGeometry,
    KhrColliderShape,
    KhrColliderSpec,
    KhrCollisionFilter,
    KhrCombineMode,
    KhrExportNodeSpec,
    KhrImplicitShape,
    KhrJointDriveSpec,
    KhrJointSpec,
    KhrLoadedBundle,
    KhrMeshColliderGeometry,
    KhrTriggerSpec,
    LoadKhrGlbOptions,
    UseKhrGlbOptions,
} from "./types.js";
export {
    GLB_BIN_CHUNK,
    GLB_JSON_CHUNK,
    GLB_MAGIC,
    decodeMotion,
    decodePhysicsMaterial,
    decodeShape,
    ensureHeadlessFileReader,
    parseGlbJson,
    validateGlbHeader,
    validateKhrGlb,
    type KhrGlbValidationResult,
    type MutableGltfJson,
    type RawGltfJson,
} from "@khr3/core";
export { encodeRgba8ToPng, exportSceneToRawGlb, patchGlbJsonChunk } from "@khr3/core";
export {
    DEFAULT_DRACO_DECODER_PATH,
    DEFAULT_KTX2_TRANSCODER_PATH,
    KHR_BUNDLE_USERDATA_KEY,
    attachStandardGltfDecoders,
    configureSharedKtx2Renderer,
    createHeadlessTexturePlugin,
    createKhrGltfPlugin,
    getSharedDracoLoader,
    getSharedKtx2Loader,
    isHeadlessTextureEnv,
} from "@khr3/core";

function adaptCadBundle(bundle: CoreKhrAssetBundle): KhrAssetBundle {
    bundle.scene.traverse((obj) => {
        hideColliderOnly(obj);
    });
    bundle.scene.animations = bundle.scene.animations ?? [];
    const cad = bundle as unknown as KhrAssetBundle;
    for (const body of cad.bodies) {
        if (body.joint && body.joint.drive === undefined) body.joint.drive = body.joint.drives[0] ?? null;
    }
    if (cad.joints) {
        for (const joint of cad.joints) {
            if (joint.drive === undefined) joint.drive = joint.drives[0] ?? null;
        }
    }
    return cad;
}

export function extractKhrBundleFromGltf(
    gltf: GLTF,
    unattachedMeshes?: ReadonlyMap<number, import("three").Object3D>,
): KhrAssetBundle {
    return adaptCadBundle(coreExtractKhrBundleFromGltf(gltf, unattachedMeshes));
}

export async function loadKhrGlb(
    source: ArrayBuffer | Uint8Array,
    options?: LoadKhrGlbOptions,
): Promise<KhrAssetBundle> {
    return adaptCadBundle(await coreLoadKhrGlb(source, options));
}

export function cloneKhrBundle(bundle: KhrAssetBundle): KhrAssetBundle {
    return adaptCadBundle(coreCloneKhrBundle(bundle as unknown as CoreKhrAssetBundle));
}

export function disposeKhrBundle(bundle: KhrAssetBundle, options?: { disposeTemplate?: boolean }): void {
    coreDisposeKhrBundle(bundle as unknown as CoreKhrAssetBundle, options);
}

function rewriteMeshGeometryToNode(gltf: MutableGltfJson): void {
    const nodes = (gltf.nodes ?? []) as Array<{ mesh?: number; extensions?: Record<string, unknown> }>;
    const meshToNode = new Map<number, number>();
    nodes.forEach((node, index) => {
        if (typeof node.mesh === "number" && !meshToNode.has(node.mesh)) meshToNode.set(node.mesh, index);
    });
    const rewrite = (geo: Record<string, unknown> | undefined): void => {
        if (!geo || typeof geo.mesh !== "number" || geo.node !== undefined) return;
        const nodeIdx = meshToNode.get(geo.mesh);
        if (nodeIdx === undefined) return;
        geo.node = nodeIdx;
        delete geo.mesh;
    };
    for (const node of nodes) {
        const phys = node.extensions?.KHR_physics_rigid_bodies as Record<string, unknown> | undefined;
        if (!phys) continue;
        rewrite((phys.collider as { geometry?: Record<string, unknown> } | undefined)?.geometry);
        rewrite((phys.trigger as { geometry?: Record<string, unknown> } | undefined)?.geometry);
    }
}

/** Core writes mesh collider refs; CAD/r3f consumers still read `geometry.node`. */
export async function exportKhrGlb(
    root: THREE.Object3D,
    specs: readonly KhrExportNodeSpec[],
    sceneExtras?: Record<string, unknown>,
): Promise<ArrayBuffer> {
    const buf = await coreExportKhrGlb(root, specs as Parameters<typeof coreExportKhrGlb>[1], sceneExtras);
    return patchGlbJsonChunk(buf, rewriteMeshGeometryToNode);
}

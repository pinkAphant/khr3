export {
    KhrValidationError,
    PINNED_KHR_SPECS,
    type KhrAssetBundle,
    type KhrAttachmentFrame,
    type KhrCollisionFilter,
    type UseKhrGlbOptions,
    type KhrBodySpec,
    type KhrColliderGeometry,
    type KhrColliderShape,
    type KhrColliderSpec,
    type KhrCombineMode,
    type KhrExportNodeSpec,
    type KhrImplicitShape,
    type KhrJointDriveSpec,
    type KhrJointSpec,
    type KhrLoadedBundle,
    type KhrMeshColliderGeometry,
    type KhrTriggerSpec,
    type LoadKhrGlbOptions,
} from "./core/types.js";
export {
    DEFAULT_DRACO_DECODER_PATH,
    DEFAULT_KTX2_TRANSCODER_PATH,
    KHR_BUNDLE_USERDATA_KEY,
    attachStandardGltfDecoders,
    configureSharedKtx2Renderer,
    createHeadlessTexturePlugin,
    createKhrGltfPlugin,
    extractKhrBundleFromGltf,
    getSharedDracoLoader,
    getSharedKtx2Loader,
    isHeadlessTextureEnv,
    loadKhrGlb,
} from "./core/loader.js";
export {
    decodeMotion,
    decodePhysicsMaterial,
    decodeShape,
} from "./core/glb.js";
export { encodeRgba8ToPng, exportKhrGlb, exportSceneToRawGlb, patchGlbJsonChunk } from "./core/exporter.js";
export {
    GLB_BIN_CHUNK,
    GLB_JSON_CHUNK,
    GLB_MAGIC,
    ensureHeadlessFileReader,
    packJsonToGlb,
    parseGlbJson,
    validateGlbHeader,
    validateKhrGlb,
    type KhrGlbValidationResult,
    type MutableGltfJson,
    type RawGltfJson,
} from "./core/glb.js";
export {
    cloneKhrBundle,
    disposeKhrBundle,
} from "./core/clone.js";
export {
    type QuatTuple,
    type Vec3Tuple,
} from "./core/inertia.js";

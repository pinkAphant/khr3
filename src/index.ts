export { PhysicsWorld, type PhysicsWorldProps, type TimeControlValue } from "./PhysicsWorld.js";
export { resolvePhysicsStep } from "./physicsStep.js";
export {
    JointRegistryContext,
    KhrValidationError,
    assignRef,
    type CurveData,
    type CurvePoint,
    type EcctrlPropellerTag,
    type EcctrlWheelTag,
    type JointRegistry,
    type JointRuntime,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrBreakawaySpec,
    type KhrCarConfig,
    type KhrColliderShape,
    type KhrColliderSpec,
    type KhrCombineMode,
    type KhrCurveData,
    type KhrCurvePoint,
    type KhrDroneConfig,
    type KhrExportNodeSpec,
    type KhrFlightConfig,
    type KhrImplicitShape,
    type KhrJointDriveSpec,
    type KhrJointSpec,
    type KhrLoadedBundle,
    type KhrPluginOptions,
    type KhrSocketPose,
    type LoadKhrGlbOptions,
    type OmiVehicleThrusterSpec,
    type OmiVehicleWheelSpec,
    type UseKhrGlbOptions,
} from "./types.js";
export {
    DEFAULT_DRACO_DECODER_PATH,
    attachStandardGltfDecoders,
    createKhrGltfPlugin,
    getSharedDracoLoader,
    loadKhrGlb,
} from "./loader.js";
export { exportKhrGlb, patchGlbJsonChunk } from "./exporter.js";
export {
    applyFlapAerodynamics,
    applyFlapSurfaceAerodynamics,
    evaluateFlapAerodynamics,
    evaluateFlapSurfaceAerodynamics,
    type FlapAerodynamicSurface,
    type FlapAerodynamicsInput,
    type FlapAerodynamicsOutput,
} from "./flapAerodynamics.js";
export { ensureHeadlessFileReader, type MutableGltfJson, type RawGltfJson } from "./glb.js";
export { claimBundleMount, cloneKhrBundle, disposeKhrBundle, releaseBundleMount, snapshotSceneWithMountedSubtrees } from "./clone.js";
export {
    applyRapierBodyMass,
    assertIdentityWorldScale,
    assertSceneIdentityWorldScale,
    assertUnitScale,
    computeLumpedMassProps,
    computeShapeInertia,
    isLiveRapierBody,
    isLiveRapierCollider,
    jacobiPrincipalInertia,
    resolveBodyMassFromColliders,
    type LumpedMassProps,
} from "./inertia.js";
export {
    KHR_HEIGHTFIELD_FLAGS,
    KhrHeightfield,
    createHeightfieldGeometry,
    sampleRapierHeightfield,
    transposeHeightfieldForRapier,
    type HeightfieldLayout,
    type KhrHeightfieldProps,
} from "./heightfield.js";
export { KHR_TRIMESH_FLAGS, KhrCollider, type ColliderMass, type KhrColliderProps } from "./KhrCollider.js";
export {
    KhrAssembly,
    planAssembly,
    type AssemblyRigidBodyProps,
    type KhrAssemblyHandle,
    type KhrAssemblyProps,
    type PartRigidBodyInheritedProps,
} from "./KhrAssembly.js";
export { KhrGLTFLoader, createScopedGltfLoaderClass, useKhrGlb } from "./useKhrGlb.js";
export {
    ATTACHED_PANEL_INTERACTION_GROUPS,
    DETACHED_PANEL_INTERACTION_GROUPS,
    MAX_ATTACHED_PANEL_VEHICLE_SLOTS,
    allocateVehiclePanelSlot,
    attachedPanelInteractionGroupsForSlot,
    buildJointRuntime,
    closedTargetForLimits,
    configureJointDrive,
    createRapierImpulseJoint,
    isAttachedPanelInteractionGroups,
    isJointOpen,
    measureJointCoordinate,
    openTargetForLimits,
    releaseVehiclePanelSlot,
    toggleDrivenJoint,
} from "./joints.js";
export {
    inspectAndNormalizeSiAsset,
    type SiExtentRange,
    type SiGateOptions,
    type SiGateResult,
    type SiSourceUnit,
    type SiUnitConfidence,
} from "./gate.js";
export {
    KhrReplayRecorder,
    exportReplayGlb,
    getReplayNodePath,
    type KhrReplayEvictionPolicy,
    type KhrReplayExportOptions,
    type KhrReplayPose,
    type KhrReplayRecorderOptions,
    type KhrReplayTrackData,
    type KhrReplayTracksInput,
} from "./replay.js";

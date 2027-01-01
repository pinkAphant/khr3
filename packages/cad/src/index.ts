export { resolveCadMeasurements } from "./expressions.js";
export {
  faceDirVector,
  faceNormal,
  type FaceDir,
  type KhrCadColliderMaterial,
  type KhrCadColliderShape,
  type KhrCadColliderSpec,
  type KhrCadSolidPayload,
  type Quat,
  type ShellFace,
  type Vec2,
  type Vec3,
} from "./types.js";
export {
  analyzeGeometry,
  ensureOutwardWinding,
  type GeometryDiagnostics,
} from "./diagnostics.js";
export {
  declarePrimitive,
  implicitCollider,
  implicitGeometry,
  implicitMesh,
  implicitShapeMetrics,
  implicitVolume,
  primitiveCollider,
  validateImplicitShape,
  type ImplicitGeometryOptions,
  type ImplicitMeshOptions,
} from "./implicit.js";
export {
  hollowBoxSolid,
  type HollowBoxOptions,
} from "./hollowBox.js";
export {
  profileSolid,
  type ProfileSolidOptions,
  type ProfileSolidResult,
  type SolidProfile,
} from "./profileSolid.js";
export {
  displaceGeometry,
  gearProfile,
  twistGeometry,
  type DisplaceOptions,
  type GearProfileOptions,
} from "./deform.js";
export {
  geometryVolumeAndCom,
  revolveSolid,
  type RevolveSolidOptions,
  type SolidMeshColliderMode,
} from "./revolveSolid.js";
export {
  sampleSplinePath,
  sampleTorusKnotPath,
  sectionCircle,
  sectionRect,
  sectionSuperellipse,
  sweepSolid,
  type SweepFrameMode,
  type SweepSolidOptions,
} from "./sweepSolid.js";
export {
  computeSurfaceOffsets,
  panelCells,
  panelPayload,
  panelSolid,
  taggedPanel,
  type ControlSurface,
  type PanelPayloadOptions,
  type PanelSolid,
} from "./panels.js";
export {
  cadValue,
  dragCadParam,
  dragLandmark,
  drivenAxis,
  normalizeJointAxis,
  type CadParamDescriptor,
  type CadParamUnit,
  type CadLengthUnit,
  type DrivenAxisInput,
  type DrivenAxisResult,
  type LandmarkHandle,
} from "./authoring.js";
export {
  attachColliders,
  createKhrAsset,
  getColliderOnlyMaterial,
  isSharedCadMaterial,
  type AttachCollidersOptions,
  type KhrAssetBodyOptions,
  type KhrAssetBuilder,
  type KhrAssetPartSpec,
  type KhrAssetSocketOptions,
  type KhrAssetTriggerOptions,
} from "./assembly.js";
export type {
  KhrCadBodySpec,
  KhrCadMotion,
  KhrCadBreakawaySpec,
  KhrCadDeformExpr,
  KhrCadDocument,
  KhrCadExpr,
  KhrCadJointAnchor,
  KhrCadJointDriveDoc,
  KhrCadJointSpec,
  KhrCadParam,
  KhrCadSocketSpec,
  KhrCadSolid,
  KhrCadSurfaceSpec,
  KhrCadSweepPathExpr,
  KhrCadSweepSectionExpr,
  KhrCadTriggerSpec,
  KhrCadVec2Expr,
  KhrCadVec3Expr,
  KhrCadVisualStyle,
  SolidProfileExpr,
} from "./schema.js";
export {
  compileCadDocument,
  evalCadExpr,
  evalCadMeasurement,
  type CadOverrides,
  resolveCadParams,
  type CompiledCadDocument,
  type CompiledCadJointInfo,
  type ResolvedCadBreakaway,
  type ResolvedCadLandmark,
} from "./compiler.js";
export { cadLengthFactor, convertCadValue } from "./units.js";

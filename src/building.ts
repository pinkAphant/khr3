export {
    PIECE_KINDS, SIDE_METRES, STOREY_METRES, latticePose, localSockets, worldSockets,
    socketFor, snapPose, poseEq, poseToFloat, poseFromJSON, poseToJSON,
    canPlace, createPlacementIndex, canPlaceWithIndex, addPieceToPlacementIndex,
    previewPlacement, placePiece, removePiece, resolveSupport,
    validateBlueprint, applyBlueprint, type BlueprintResult,
    buildFootprint, planSettlement, SETTLEMENT_TIERS, TIER_RULES,
    instanceBatches, mergeBatches, writePieceMatrix,
    type Building, type RoadLike, type RoadSampleLike, type SectionedRoad, type Settlement,
    type SettlementTier, type TierRule, type SettlementOptions,
    type PieceKind, type PiecePose, type PiecePoseJSON, type PlacedPiece,
    type Socket, type SocketKind, type PlacementIndex, type InstanceBatch,
} from "../c12/src/index.js";
export { createBuildingTool } from "./building/tool.js";

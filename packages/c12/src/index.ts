export * as Ex from "./scalar.js";
export type { Exact, ExactJSON } from "./scalar.js";
export { exact, fromInt, toFloat, ZERO, ONE, HALF, ROOT3, HALF_ROOT3 } from "./scalar.js";
export * from "./rotation.js";
export * from "./transform.js";
export * from "./pieces.js";
export {
    addPieceToPlacementIndex, canPlace, canPlaceWithIndex, canonicalEdgeKey, connectedPieces, createPlacementIndex, slabsOverlap2D,
    type EdgeVerticalSpan, type IndexedSlabEntry, type PlacementIndex,
} from "./piecePlacement.js";
export {
    previewConditionalDelta,
    resolveConditionalPieces,
    roofBaseSockets,
    type ConditionalDelta,
} from "./conditional.js";
export {
    buildFootprint,
    buildHouseBlueprint,
    type Building,
    type HouseBlueprintOptions,
    type PlacedAperture,
} from "./footprint.js";
export * from "./instancing.js";
export { previewPlacement, placePiece } from "./building/placement.js";
export { removePiece, resolveSupport } from "./building/support.js";
export { validateBlueprint, applyBlueprint, type BlueprintResult } from "./building/blueprint.js";
export * from "./snap.js";
export * from "./volumes.js";
export * from "./furnish.js";

import { addPieceToPlacementIndex, createPlacementIndex, type PlacementIndex } from "../piecePlacement.js";
import { nearbyCells } from "../spatial.js";
import type { PlacedPiece } from "../pieces.js";
import { placePiece } from "./placement.js";

export type BlueprintResult =
    | { ok: true }
    | { ok: false; step: number; id: string; reason: string };

/** Ordered construction. Later steps see earlier placements in a private index. */
function run(index: PlacementIndex, pieces: readonly PlacedPiece[], commit: boolean): BlueprintResult {
    const draft = createPlacementIndex();
    const seen = new Set<PlacedPiece[]>();
    for (const [step, piece] of pieces.entries()) {
        if (index.ids.has(piece.id)) return { ok: false, step, id: piece.id, reason: "Duplicate piece id" };
        for (const cell of nearbyCells(index.cells, piece.pose.pos)) {
            if (seen.has(cell)) continue;
            for (const neighbor of cell) addPieceToPlacementIndex(draft, neighbor);
            seen.add(cell);
        }
        const { ok, reason } = placePiece(draft, piece);
        if (!ok) return { ok: false, step, id: piece.id, reason };
    }
    if (commit) {
        for (const piece of draft.pieces)
            if (!index.ids.has(piece.id)) addPieceToPlacementIndex(index, piece);
    }
    return { ok: true };
}

export function validateBlueprint(index: PlacementIndex, pieces: readonly PlacedPiece[]) {
    return run(index, pieces, false);
}

export function applyBlueprint(index: PlacementIndex, pieces: readonly PlacedPiece[]) {
    return run(index, pieces, true);
}

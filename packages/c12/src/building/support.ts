import { addPieceToPlacementIndex, canPlaceWithIndex, connectedPieces, createPlacementIndex, type PlacementIndex } from "../piecePlacement.js";
import type { PlacedPiece } from "../pieces.js";

/** Rebuild from ground supports after removal. Disconnected cycles cannot support themselves. */
export function resolveSupport(remaining: readonly PlacedPiece[]) {
    const index = createPlacementIndex();
    let pending = remaining;
    while (pending.length) {
        const next = pending.filter(piece => {
            if (!canPlaceWithIndex(index, piece.kind, piece.pose).ok) return true;
            addPieceToPlacementIndex(index, piece);
            return false;
        });
        if (next.length === pending.length) break;
        pending = next;
    }
    return { index, unsupported: pending };
}

/** Remove a piece and report every dependent that lost all support. */
export function removePiece(index: PlacementIndex, id: string) {
    const target = index.pieces.find(p => p.id === id);
    if (!target) return { ok: false, reason: "Unknown piece id" } as const;
    const affected = connectedPieces(index, target);
    const { unsupported } = resolveSupport(index.pieces.filter(p => p !== target && affected.has(p)));
    const removed = new Set([target, ...unsupported]);
    Object.assign(index, createPlacementIndex(index.pieces.filter(p => !removed.has(p))));
    return { ok: true, unsupported } as const;
}

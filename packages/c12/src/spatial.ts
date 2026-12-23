import type { Exact } from "./scalar.js";
import type { ExactVec3 } from "./rotation.js";
import type { PlacedPiece } from "./pieces.js";

// Floor by powers of two, including negative coordinates. Integer Newton iteration
// starts above |b|√3. For nonzero b the root is irrational, so floor(-r) = -floor(r)-1.
function cell({ a, b, k }: Exact): bigint {
    if (b !== 0n) {
        const square = 3n * b * b;
        let r = 2n * (b < 0n ? -b : b);
        for (;;) {
            const next = (r + square / r) >> 1n;
            if (next >= r) break;
            r = next;
        }
        a += b > 0n ? r : -r - 1n;
    }
    return a >> (BigInt(k) + 3n);
}

// Eight meters exceeds the largest horizontal span (3√2 m) and
// the longest direct support link (6 m from stair to roof).
type Grid = Map<string, PlacedPiece[]>;

export function indexPiece(grid: Grid, piece: PlacedPiece) {
    const { x, y, z } = piece.pose.pos;
    const key = `${cell(x)},${cell(y)},${cell(z)}`;
    const list = grid.get(key);
    if (list) list.push(piece);
    else grid.set(key, [piece]);
}

export function* nearbyCells(grid: Grid, pos: ExactVec3) {
    const x = cell(pos.x), y = cell(pos.y), z = cell(pos.z);
    for (let i = x - 1n; i <= x + 1n; i++)
        for (let j = y - 1n; j <= y + 1n; j++)
            for (let k = z - 1n; k <= z + 1n; k++) {
                const list = grid.get(`${i},${j},${k}`);
                if (list) yield list;
            }
}

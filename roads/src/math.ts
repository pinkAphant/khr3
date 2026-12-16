import type { XZ } from "./types.js";

import { vec2, type Vec2 } from "math";
export { clamp, lerp as mix, fade as smooth } from "math";

// PMNDRS writes to the first argument only. Keep public XZ inputs readonly.
export const add = (a: XZ, b: XZ, k = 1) => vec2.scaleAndAdd([0, 0], a as Vec2, b as Vec2, k);
export const sub = (a: XZ, b: XZ) => vec2.subtract([0, 0], a as Vec2, b as Vec2);
export const mul = (a: XZ, k: number) => vec2.scale([0, 0], a as Vec2, k);
export const dot = (a: XZ, b: XZ) => vec2.dot(a as Vec2, b as Vec2);
export const cross = (a: XZ, b: XZ) => a[0] * b[1] - a[1] * b[0];
export const norm = (a: XZ) => vec2.length(a as Vec2);
export const unit = (a: XZ) => vec2.normalize([0, 0], a as Vec2);
export const left = (a: XZ): XZ => [a[1], -a[0]];

export function requireFinite(label: string, ...values: number[]) {
    if (!values.every(Number.isFinite)) throw new RangeError(`${label} must be finite`);
}

// First interval ending at or after the requested station.
export function locate<T>(items: readonly T[], s: number, end: (item: T) => number) {
    let lo = 0, hi = items.length - 1;
    while (lo < hi) {
        const mid = Math.floor((lo + hi) / 2);
        if (end(items[mid]) < s) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

export class ConstraintError extends Error {}

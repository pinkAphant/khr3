import type { XZ } from "./types.js";

export type Vec2 = [number, number];
export type Vec3 = [number, number, number];

export const clamp = (x: number, lo: number, hi: number) => (x < lo ? lo : x > hi ? hi : x);
export const mix = (a: number, b: number, t: number) => a + (b - a) * t;
/** Quintic Perlin C2 fade curve: 6t^5 - 15t^4 + 10t^3 */
export const smooth = (t: number) => t * t * t * (t * (t * 6 - 15) + 10);

export const add = (a: XZ, b: XZ, k = 1): Vec2 => [a[0] + b[0] * k, a[1] + b[1] * k];
export const sub = (a: XZ, b: XZ): Vec2 => [a[0] - b[0], a[1] - b[1]];
export const mul = (a: XZ, k: number): Vec2 => [a[0] * k, a[1] * k];
export const dot = (a: XZ, b: XZ): number => a[0] * b[0] + a[1] * b[1];
export const cross = (a: XZ, b: XZ): number => a[0] * b[1] - a[1] * b[0];
export const norm = (a: XZ): number => Math.hypot(a[0], a[1]);
export const unit = (a: XZ): Vec2 => {
    const l = Math.hypot(a[0], a[1]);
    return l > 0 ? [a[0] / l, a[1] / l] : [0, 0];
};
export const left = (a: XZ): XZ => [a[1], -a[0]];

export const dist2 = (a: XZ, b: XZ): number => Math.hypot(b[0] - a[0], b[1] - a[1]);
export const dist3 = (a: readonly [number, number, number], b: readonly [number, number, number]): number =>
    Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
export const lerp3 = (
    a: readonly [number, number, number],
    b: readonly [number, number, number],
    t: number,
): Vec3 => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];

export function angle2(a: XZ, b: XZ): number {
    const denom = Math.hypot(a[0], a[1]) * Math.hypot(b[0], b[1]);
    if (denom === 0) return 0;
    return Math.acos(clamp((a[0] * b[0] + a[1] * b[1]) / denom, -1, 1));
}

export function rotate2(point: XZ, origin: XZ, rad: number): Vec2 {
    const dx = point[0] - origin[0], dz = point[1] - origin[1];
    const c = Math.cos(rad), s = Math.sin(rad);
    return [dx * c - dz * s + origin[0], dx * s + dz * c + origin[1]];
}

/** Proper or boundary 2D closed-segment intersection; returns null when parallel/disjoint. */
export function intersectSegments2(a: XZ, b: XZ, c: XZ, d: XZ): Vec2 | null {
    const r0 = b[0] - a[0], r1 = b[1] - a[1];
    const s0 = d[0] - c[0], s1 = d[1] - c[1];
    const det = r0 * s1 - r1 * s0;
    if (Math.abs(det) < 1e-12) return null;
    const qp0 = c[0] - a[0], qp1 = c[1] - a[1];
    const t = (qp0 * s1 - qp1 * s0) / det;
    const u = (qp0 * r1 - qp1 * r0) / det;
    if (t < -1e-9 || t > 1 + 1e-9 || u < -1e-9 || u > 1 + 1e-9) return null;
    return [a[0] + clamp(t, 0, 1) * r0, a[1] + clamp(t, 0, 1) * r1];
}

/** Ray-casting point-in-polygon on flat [x0, z0, x1, z1, ...] ring. */
export function polygonContainsPoint2(flat: readonly number[], vertexCount: number, p: XZ): boolean {
    let inside = false;
    const px = p[0], pz = p[1];
    for (let i = 0, j = vertexCount - 1; i < vertexCount; j = i++) {
        const xi = flat[i * 2], zi = flat[i * 2 + 1];
        const xj = flat[j * 2], zj = flat[j * 2 + 1];
        if ((zi > pz) !== (zj > pz) && px < ((xj - xi) * (pz - zi)) / (zj - zi) + xi) {
            inside = !inside;
        }
    }
    return inside;
}

/** Deterministic 32-bit mulberry32 PRNG returning floats in [0, 1). */
export function createMulberry32(seed: number): () => number {
    let a = seed >>> 0;
    return () => {
        a = (a + 0x6d2b79f5) >>> 0;
        let t = Math.imul(a ^ (a >>> 15), 1 | a);
        t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
}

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

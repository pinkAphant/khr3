/**
 * Tiny allocation-free helpers shared by the water core.
 *
 * The water core deliberately has no `react`, Rapier or ecctrl imports and needs no DOM, so the
 * wave field and hydrostatics run under plain Node (the tests do) and can be driven by any body-like object.
 */

export interface Vec3Like {
    x: number;
    y: number;
    z: number;
}

export interface QuatLike {
    x: number;
    y: number;
    z: number;
    w: number;
}

/** Writes the row-major 3x3 rotation matrix of quaternion `q` (normalized here) into `m` (length 9). */
export function quatToMat3(q: QuatLike, m: Float64Array): void {
    const len = Math.hypot(q.x, q.y, q.z, q.w) || 1;
    const x = q.x / len;
    const y = q.y / len;
    const z = q.z / len;
    const w = q.w / len;
    const x2 = x + x;
    const y2 = y + y;
    const z2 = z + z;
    const xx = x * x2;
    const xy = x * y2;
    const xz = x * z2;
    const yy = y * y2;
    const yz = y * z2;
    const zz = z * z2;
    const wx = w * x2;
    const wy = w * y2;
    const wz = w * z2;
    m[0] = 1 - (yy + zz);
    m[1] = xy - wz;
    m[2] = xz + wy;
    m[3] = xy + wz;
    m[4] = 1 - (xx + zz);
    m[5] = yz - wx;
    m[6] = xz - wy;
    m[7] = yz + wx;
    m[8] = 1 - (xx + yy);
}

/** out = a * b for row-major 3x3 matrices. `out` must not alias `a` or `b`. */
export function mat3Mul(a: Float64Array, b: Float64Array, out: Float64Array): void {
    for (let r = 0; r < 3; r++) {
        const a0 = a[r * 3];
        const a1 = a[r * 3 + 1];
        const a2 = a[r * 3 + 2];
        out[r * 3] = a0 * b[0] + a1 * b[3] + a2 * b[6];
        out[r * 3 + 1] = a0 * b[1] + a1 * b[4] + a2 * b[7];
        out[r * 3 + 2] = a0 * b[2] + a1 * b[5] + a2 * b[8];
    }
}

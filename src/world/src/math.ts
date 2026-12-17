export type Vec2 = [number, number];
export type Vec3 = [number, number, number];

const fade = (t: number) => t * t * t * (t * (t * 6 - 15) + 10);
const lerp = (a: number, b: number, t: number) => a + (b - a) * t;

function createMulberry32(seed: number): () => number {
    let a = seed >>> 0;
    return () => {
        a = (a + 0x6d2b79f5) >>> 0;
        let t = Math.imul(a ^ (a >>> 15), 1 | a);
        t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
}

/** Seeded 256-entry 2D Perlin gradient noise returning values in [-1, 1]. */
export function createPerlin2d(seed: number): (x: number, z: number) => number {
    const rng = createMulberry32(seed);
    const p = new Uint8Array(256);
    for (let i = 0; i < 256; i++) p[i] = i;
    for (let i = 255; i > 0; i--) {
        const j = Math.floor(rng() * (i + 1));
        const tmp = p[i];
        p[i] = p[j];
        p[j] = tmp;
    }
    const perm = new Uint8Array(512);
    for (let i = 0; i < 512; i++) perm[i] = p[i & 255];

    function grad(hash: number, x: number, z: number): number {
        switch (hash & 7) {
            case 0: return x + z;
            case 1: return -x + z;
            case 2: return x - z;
            case 3: return -x - z;
            case 4: return x;
            case 5: return -x;
            case 6: return z;
            default: return -z;
        }
    }

    return (x: number, z: number): number => {
        const xi = Math.floor(x), zi = Math.floor(z);
        const xf = x - xi, zf = z - zi;
        const X = xi & 255, Z = zi & 255;
        const u = fade(xf), v = fade(zf);
        const aa = perm[perm[X] + Z];
        const ab = perm[perm[X] + Z + 1];
        const ba = perm[perm[X + 1] + Z];
        const bb = perm[perm[X + 1] + Z + 1];
        const x1 = lerp(grad(aa, xf, zf), grad(ba, xf - 1, zf), u);
        const x2 = lerp(grad(ab, xf, zf - 1), grad(bb, xf - 1, zf - 1), u);
        return lerp(x1, x2, v) * Math.SQRT1_2;
    };
}

export function fbm(
    sample: (frequency: number) => number,
    octaves: number,
    lacunarity: number,
    gain: number,
): number {
    let sum = 0, amp = 1, freq = 1, norm = 0;
    for (let i = 0; i < octaves; i++) {
        sum += amp * sample(freq);
        norm += amp;
        amp *= gain;
        freq *= lacunarity;
    }
    return norm > 0 ? sum / norm : 0;
}

/** Unit face normal of triangle (a, b, c) via (b - a) x (c - a). */
export function triangleNormal3(a: Vec3, b: Vec3, c: Vec3): Vec3 {
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const len = Math.hypot(nx, ny, nz);
    if (!(len > 0)) throw new RangeError("Degenerate terrain triangle");
    return [nx / len, ny / len, nz / len];
}

const orient2 = (a: Vec2, b: Vec2, p: Vec2) =>
    (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);

function onSegment2(a: Vec2, b: Vec2, p: Vec2): boolean {
    return p[0] >= Math.min(a[0], b[0]) - 1e-12 && p[0] <= Math.max(a[0], b[0]) + 1e-12
        && p[1] >= Math.min(a[1], b[1]) - 1e-12 && p[1] <= Math.max(a[1], b[1]) + 1e-12;
}

/** Closed 2D segment intersection check (proper crossing or collinear overlap). */
export function segmentsIntersect2(a: Vec2, b: Vec2, c: Vec2, d: Vec2): boolean {
    const o1 = orient2(a, b, c), o2 = orient2(a, b, d);
    const o3 = orient2(c, d, a), o4 = orient2(c, d, b);
    if (((o1 > 1e-12 && o2 < -1e-12) || (o1 < -1e-12 && o2 > 1e-12)) &&
        ((o3 > 1e-12 && o4 < -1e-12) || (o3 < -1e-12 && o4 > 1e-12))) {
        return true;
    }
    if (Math.abs(o1) <= 1e-12 && onSegment2(a, b, c)) return true;
    if (Math.abs(o2) <= 1e-12 && onSegment2(a, b, d)) return true;
    if (Math.abs(o3) <= 1e-12 && onSegment2(c, d, a)) return true;
    if (Math.abs(o4) <= 1e-12 && onSegment2(c, d, b)) return true;
    return false;
}

/** Ear-clipping triangulation of a simple 2D polygon; pushes 3 vertex indices per triangle and returns triangle count. */
export function triangulatePolygon2(outIds: number[], flat: readonly number[], n: number): number {
    if (n < 3) return 0;
    let signedArea2 = 0;
    for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        signedArea2 += flat[i * 2] * flat[j * 2 + 1] - flat[j * 2] * flat[i * 2 + 1];
    }
    if (Math.abs(signedArea2) <= 1e-12) return 0;
    const ccw = signedArea2 > 0;
    const verts: number[] = [];
    for (let i = 0; i < n; i++) verts.push(ccw ? i : n - 1 - i);

    const pt = (idx: number): Vec2 => [flat[idx * 2], flat[idx * 2 + 1]];
    const pointInTri = (p: Vec2, a: Vec2, b: Vec2, c: Vec2) =>
        orient2(a, b, p) >= -1e-12 && orient2(b, c, p) >= -1e-12 && orient2(c, a, p) >= -1e-12;

    let count = 0;
    let guard = verts.length * verts.length + 8;
    while (verts.length > 3 && guard-- > 0) {
        let clipped = false;
        const m = verts.length;
        for (let i = 0; i < m; i++) {
            const iPrev = verts[(i + m - 1) % m];
            const iCurr = verts[i];
            const iNext = verts[(i + 1) % m];
            const a = pt(iPrev), b = pt(iCurr), c = pt(iNext);
            if (orient2(a, b, c) <= 1e-12) continue;
            let hasPointInside = false;
            for (let j = 0; j < m; j++) {
                const idx = verts[j];
                if (idx === iPrev || idx === iCurr || idx === iNext) continue;
                if (pointInTri(pt(idx), a, b, c)) {
                    hasPointInside = true;
                    break;
                }
            }
            if (!hasPointInside) {
                outIds.push(iPrev, iCurr, iNext);
                count++;
                verts.splice(i, 1);
                clipped = true;
                break;
            }
        }
        if (!clipped) return 0;
    }
    if (verts.length === 3) {
        const a = pt(verts[0]), b = pt(verts[1]), c = pt(verts[2]);
        if (orient2(a, b, c) > 1e-12) {
            outIds.push(verts[0], verts[1], verts[2]);
            count++;
        }
    }
    return count;
}

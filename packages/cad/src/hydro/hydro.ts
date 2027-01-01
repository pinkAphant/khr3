/**
 * Exact hydrostatics for convex bodies against a plane.
 *
 * A body is a list of cells. A cell is either an analytic sphere or a convex polyhedron stored as a soup of
 * outward-facing polygons and centered on its own centroid. Clipping a cell by the half-space n·x ≤ d gives the
 * submerged volume, the center of buoyancy and the waterplane (area, centroid, second moments), exactly for
 * polyhedra and spheres and to a documented tessellation error for cylinders and capsules.
 *
 * Boxes and convex hulls are exact. Spheres use the closed-form spherical cap. Cylinders and capsules are
 * area-preserving prisms and ring stacks: a vertical cylinder is exact, a tilted one is within a fraction of a
 * percent of the analytic circular segment (see hydro.test.ts for the measured errors).
 */
import { Vector3 } from "three";
import { ConvexHull } from "three/addons/math/ConvexHull.js";
import { roundHullMassProperties } from "../mass.js";
import { quatToMat3 } from "./math.js";

const TWO_PI = Math.PI * 2;

export type HydroShape =
    | { readonly type: "box"; readonly size: readonly [number, number, number] }
    | { readonly type: "sphere"; readonly radius: number }
    | { readonly type: "cylinder"; readonly height: number; readonly radiusTop: number; readonly radiusBottom: number }
    | { readonly type: "capsule"; readonly height: number; readonly radiusTop: number; readonly radiusBottom: number }
    | { readonly type: "convexHull"; readonly vertices: ArrayLike<number> };

/** Convex polyhedron as a soup of polygons, outward counter-clockwise, centered on its centroid. */
export interface Polyhedron {
    readonly points: Float64Array;
    /** Point index where each face starts; length faceCount + 1. */
    readonly faceStart: Int32Array;
    readonly faceCount: number;
    readonly volume: number;
    /** Largest distance from the centroid to any point. */
    readonly radius: number;
}

/** Result of clipping a cell by a plane. All positions are in the cell frame. */
export class Submerged {
    volume = 0;
    /** Centroid of the submerged part (the center of buoyancy). */
    cx = 0;
    cy = 0;
    cz = 0;
    /** Waterplane polygon area. */
    capArea = 0;
    /** Waterplane centroid. */
    capX = 0;
    capY = 0;
    capZ = 0;
    /** Waterplane second moments about its centroid, ∫ r rᵀ dA (symmetric: s12 = s21 …). */
    s11 = 0;
    s12 = 0;
    s13 = 0;
    s22 = 0;
    s23 = 0;
    s33 = 0;

    clear(): void {
        this.volume = 0;
        this.cx = this.cy = this.cz = 0;
        this.capArea = 0;
        this.capX = this.capY = this.capZ = 0;
        this.s11 = this.s12 = this.s13 = this.s22 = this.s23 = this.s33 = 0;
    }
}

/** Reusable output buffers for the clipper; grows on demand and is never shrunk. */
export class ClipScratch {
    pts = new Float64Array(3 * 4096);
    start = new Int32Array(1024);
    cap = new Float64Array(3 * 1024);
    ang = new Float64Array(1024);
    faces = 0;
    count = 0;
    capCount = 0;
    refX = 0;
    refY = 0;
    refZ = 0;

    ensure(srcPoints: number, srcFaces: number): void {
        // kept points + one intersection per crossing edge + the cap polygon: at most 3 × srcPoints
        const needPts = 3 * (3 * srcPoints + 16);
        if (this.pts.length < needPts) this.pts = new Float64Array(needPts);
        if (this.start.length < srcFaces + 4) this.start = new Int32Array(srcFaces + 4);
        const needCap = 3 * (srcPoints + 8);
        if (this.cap.length < needCap) {
            this.cap = new Float64Array(needCap);
            this.ang = new Float64Array(srcPoints + 8);
        }
    }
}

const sharedScratch = new ClipScratch();

/**
 * Clips a closed convex polygon soup by the half-space n·x ≤ d (n is a unit vector) and leaves the result in
 * `scr`: the kept polygons followed by one cap polygon on the plane (outward normal +n), if the plane cuts the body.
 */
export function clipCore(
    points: Float64Array,
    faceStart: Int32Array,
    faceCount: number,
    nx: number,
    ny: number,
    nz: number,
    d: number,
    scr: ClipScratch,
): void {
    const srcPoints = faceStart[faceCount]!;
    scr.ensure(srcPoints, faceCount);
    const out = scr.pts;
    const start = scr.start;
    const cap = scr.cap;
    let np = 0;
    let nf = 0;
    let nc = 0;

    for (let f = 0; f < faceCount; f++) {
        const a = faceStart[f]!;
        const b = faceStart[f + 1]!;
        const first = np;
        for (let i = a; i < b; i++) {
            const j = i + 1 === b ? a : i + 1;
            const ia = i * 3;
            const ib = j * 3;
            const ax = points[ia]!;
            const ay = points[ia + 1]!;
            const az = points[ia + 2]!;
            const bx = points[ib]!;
            const by = points[ib + 1]!;
            const bz = points[ib + 2]!;
            const sa = nx * ax + ny * ay + nz * az - d;
            const sb = nx * bx + ny * by + nz * bz - d;
            const ina = sa <= 0;
            const inb = sb <= 0;
            if (ina) {
                const o = np * 3;
                out[o] = ax;
                out[o + 1] = ay;
                out[o + 2] = az;
                np++;
            }
            if (ina !== inb) {
                // Always interpolate from the inside endpoint, so both faces sharing an edge get identical points.
                let px: number, py: number, pz: number, qx: number, qy: number, qz: number, si: number, so: number;
                if (ina) {
                    px = ax; py = ay; pz = az; qx = bx; qy = by; qz = bz; si = sa; so = sb;
                } else {
                    px = bx; py = by; pz = bz; qx = ax; qy = ay; qz = az; si = sb; so = sa;
                }
                const t = si / (si - so);
                const ix = px + (qx - px) * t;
                const iy = py + (qy - py) * t;
                const iz = pz + (qz - pz) * t;
                const o = np * 3;
                out[o] = ix;
                out[o + 1] = iy;
                out[o + 2] = iz;
                np++;
                // The two faces sharing a crossing edge walk it in opposite directions: record it once, going out.
                if (ina) {
                    const oc = nc * 3;
                    cap[oc] = ix;
                    cap[oc + 1] = iy;
                    cap[oc + 2] = iz;
                    nc++;
                }
            }
        }
        if (np - first >= 3) {
            start[nf++] = first;
        } else {
            np = first;
        }
    }
    start[nf] = np;
    scr.capCount = 0;

    if (nc >= 3) {
        let gx = 0;
        let gy = 0;
        let gz = 0;
        for (let i = 0; i < nc; i++) {
            gx += cap[i * 3]!;
            gy += cap[i * 3 + 1]!;
            gz += cap[i * 3 + 2]!;
        }
        gx /= nc;
        gy /= nc;
        gz /= nc;
        // Orthonormal in-plane basis (u, v) with u × v = n, so ascending angle is counter-clockwise seen from +n.
        let ux: number, uy: number, uz: number;
        if (Math.abs(nx) < 0.9) {
            const dot = nx;
            ux = 1 - dot * nx; uy = -dot * ny; uz = -dot * nz;
        } else {
            const dot = ny;
            ux = -dot * nx; uy = 1 - dot * ny; uz = -dot * nz;
        }
        const ul = Math.hypot(ux, uy, uz);
        ux /= ul; uy /= ul; uz /= ul;
        const vx = ny * uz - nz * uy;
        const vy = nz * ux - nx * uz;
        const vz = nx * uy - ny * ux;
        const ang = scr.ang;
        for (let i = 0; i < nc; i++) {
            const dx = cap[i * 3]! - gx;
            const dy = cap[i * 3 + 1]! - gy;
            const dz = cap[i * 3 + 2]! - gz;
            ang[i] = Math.atan2(dx * vx + dy * vy + dz * vz, dx * ux + dy * uy + dz * uz);
        }
        for (let i = 1; i < nc; i++) {
            const ai = ang[i]!;
            const x = cap[i * 3]!;
            const y = cap[i * 3 + 1]!;
            const z = cap[i * 3 + 2]!;
            let j = i - 1;
            while (j >= 0 && ang[j]! > ai) {
                ang[j + 1] = ang[j]!;
                cap[(j + 1) * 3] = cap[j * 3]!;
                cap[(j + 1) * 3 + 1] = cap[j * 3 + 1]!;
                cap[(j + 1) * 3 + 2] = cap[j * 3 + 2]!;
                j--;
            }
            ang[j + 1] = ai;
            cap[(j + 1) * 3] = x;
            cap[(j + 1) * 3 + 1] = y;
            cap[(j + 1) * 3 + 2] = z;
        }
        start[nf] = np;
        for (let i = 0; i < nc; i++) {
            const o = np * 3;
            out[o] = cap[i * 3]!;
            out[o + 1] = cap[i * 3 + 1]!;
            out[o + 2] = cap[i * 3 + 2]!;
            np++;
        }
        nf++;
        start[nf] = np;
        scr.capCount = nc;
        scr.refX = gx;
        scr.refY = gy;
        scr.refZ = gz;
    }
    scr.faces = nf;
    scr.count = np;
}

/** Volume, centroid and waterplane of the clip left in `scr` by `clipCore`. */
function measure(scr: ClipScratch, nx: number, ny: number, nz: number, out: Submerged): void {
    out.clear();
    const pts = scr.pts;
    const st = scr.start;
    const F = scr.faces;
    if (F === 0) return;
    const hasCap = scr.capCount >= 3;
    const rx = hasCap ? scr.refX : 0;
    const ry = hasCap ? scr.refY : 0;
    const rz = hasCap ? scr.refZ : 0;

    let V = 0;
    let mx = 0;
    let my = 0;
    let mz = 0;
    const solidFaces = hasCap ? F - 1 : F;
    for (let f = 0; f < solidFaces; f++) {
        const a = st[f]!;
        const b = st[f + 1]!;
        if (b - a < 3) continue;
        const o0 = a * 3;
        const ax = pts[o0]! - rx;
        const ay = pts[o0 + 1]! - ry;
        const az = pts[o0 + 2]! - rz;
        for (let j = a + 1; j < b - 1; j++) {
            const o1 = j * 3;
            const bx = pts[o1]! - rx;
            const by = pts[o1 + 1]! - ry;
            const bz = pts[o1 + 2]! - rz;
            const cx = pts[o1 + 3]! - rx;
            const cy = pts[o1 + 4]! - ry;
            const cz = pts[o1 + 5]! - rz;
            const vol = (ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx)) / 6;
            V += vol;
            mx += vol * (ax + bx + cx);
            my += vol * (ay + by + cy);
            mz += vol * (az + bz + cz);
        }
    }
    if (!(V > 0)) return;
    out.volume = V;
    out.cx = rx + mx / (4 * V);
    out.cy = ry + my / (4 * V);
    out.cz = rz + mz / (4 * V);

    if (!hasCap) return;
    const a = st[F - 1]!;
    const b = st[F]!;
    const o0 = a * 3;
    const px = pts[o0]! - rx;
    const py = pts[o0 + 1]! - ry;
    const pz = pts[o0 + 2]! - rz;
    let A = 0;
    let gx = 0;
    let gy = 0;
    let gz = 0;
    let m11 = 0;
    let m12 = 0;
    let m13 = 0;
    let m22 = 0;
    let m23 = 0;
    let m33 = 0;
    for (let j = a + 1; j < b - 1; j++) {
        const o1 = j * 3;
        const qx = pts[o1]! - rx;
        const qy = pts[o1 + 1]! - ry;
        const qz = pts[o1 + 2]! - rz;
        const ux = pts[o1 + 3]! - rx;
        const uy = pts[o1 + 4]! - ry;
        const uz = pts[o1 + 5]! - rz;
        const e1x = qx - px;
        const e1y = qy - py;
        const e1z = qz - pz;
        const e2x = ux - px;
        const e2y = uy - py;
        const e2z = uz - pz;
        const cxn = e1y * e2z - e1z * e2y;
        const cyn = e1z * e2x - e1x * e2z;
        const czn = e1x * e2y - e1y * e2x;
        const at = 0.5 * (cxn * nx + cyn * ny + czn * nz);
        const sx = px + qx + ux;
        const sy = py + qy + uy;
        const sz = pz + qz + uz;
        A += at;
        gx += (at * sx) / 3;
        gy += (at * sy) / 3;
        gz += (at * sz) / 3;
        const k = at / 12;
        m11 += k * (px * px + qx * qx + ux * ux + sx * sx);
        m12 += k * (px * py + qx * qy + ux * uy + sx * sy);
        m13 += k * (px * pz + qx * qz + ux * uz + sx * sz);
        m22 += k * (py * py + qy * qy + uy * uy + sy * sy);
        m23 += k * (py * pz + qy * qz + uy * uz + sy * sz);
        m33 += k * (pz * pz + qz * qz + uz * uz + sz * sz);
    }
    if (!(A > 0)) return;
    const gcx = gx / A;
    const gcy = gy / A;
    const gcz = gz / A;
    out.capArea = A;
    out.capX = rx + gcx;
    out.capY = ry + gcy;
    out.capZ = rz + gcz;
    out.s11 = m11 - A * gcx * gcx;
    out.s12 = m12 - A * gcx * gcy;
    out.s13 = m13 - A * gcx * gcz;
    out.s22 = m22 - A * gcy * gcy;
    out.s23 = m23 - A * gcy * gcz;
    out.s33 = m33 - A * gcz * gcz;
}

/** Submerged part of `poly` under the plane n·x = d (keeps n·x ≤ d), in the polyhedron's frame. */
export function clipPolyhedron(
    poly: Polyhedron,
    nx: number,
    ny: number,
    nz: number,
    d: number,
    out: Submerged,
    scr: ClipScratch = sharedScratch,
): Submerged {
    const len = Math.hypot(nx, ny, nz);
    if (!(len > 1e-12) || !Number.isFinite(d)) {
        throw new RangeError(`clip plane is not valid: normal length ${len}, offset ${d}`);
    }
    if (Math.abs(len - 1) > 1e-9) {
        nx /= len;
        ny /= len;
        nz /= len;
        d /= len;
    }
    clipCore(poly.points, poly.faceStart, poly.faceCount, nx, ny, nz, d, scr);
    measure(scr, nx, ny, nz, out);
    return out;
}

/** Analytic spherical cap below the plane n·x = d for a sphere of radius `r` centered on the origin. */
export function sphereSubmerged(r: number, nx: number, ny: number, nz: number, d: number, out: Submerged): Submerged {
    out.clear();
    if (d >= r) {
        out.volume = (4 / 3) * Math.PI * r * r * r;
        return out;
    }
    if (d <= -r) return out;
    const h = d + r;
    out.volume = (Math.PI * h * h * (3 * r - h)) / 3;
    const zbar = (3 * (2 * r - h) * (2 * r - h)) / (4 * (3 * r - h));
    out.cx = -nx * zbar;
    out.cy = -ny * zbar;
    out.cz = -nz * zbar;
    const a2 = r * r - d * d;
    out.capArea = Math.PI * a2;
    out.capX = nx * d;
    out.capY = ny * d;
    out.capZ = nz * d;
    const m = (Math.PI * a2 * a2) / 4;
    out.s11 = m * (1 - nx * nx);
    out.s12 = -m * nx * ny;
    out.s13 = -m * nx * nz;
    out.s22 = m * (1 - ny * ny);
    out.s23 = -m * ny * nz;
    out.s33 = m * (1 - nz * nz);
    return out;
}

// ---------------------------------------------------------------------------------------------------------------
// Building polyhedra
// ---------------------------------------------------------------------------------------------------------------

interface Soup {
    pts: number[];
    start: number[];
}

function indexedSoup(verts: number[], faces: number[][]): Soup {
    const s: Soup = { pts: [], start: [0] };
    for (const face of faces) {
        for (const idx of face) s.pts.push(verts[idx * 3]!, verts[idx * 3 + 1]!, verts[idx * 3 + 2]!);
        s.start.push(s.start[s.start.length - 1]! + face.length);
    }
    return s;
}

function areaCorrection(sides: number): number {
    return Math.sqrt(TWO_PI / (sides * Math.sin(TWO_PI / sides)));
}

function boxSoup(hx: number, hy: number, hz: number): Soup {
    const v = [
        -hx, -hy, -hz, hx, -hy, -hz, hx, hy, -hz, -hx, hy, -hz,
        -hx, -hy, hz, hx, -hy, hz, hx, hy, hz, -hx, hy, hz,
    ];
    return indexedSoup(v, [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [3, 7, 6, 2],
        [0, 4, 7, 3],
        [1, 2, 6, 5],
    ]);
}

/** Homothetic end polygons preserve π r(y)² at every horizontal section. */
function frustumSoup(bottom: number, top: number, hh: number, sides: number): Soup {
    if (![bottom, top].every(r => Number.isFinite(r) && r >= 0) || Math.max(bottom, top) === 0) {
        throw new RangeError("cylinder radii must be finite and nonnegative with at least one positive radius");
    }
    const correction = areaCorrection(sides);
    const vertices: number[] = [];
    const faces: number[][] = [];
    function ring(radius: number, y: number): number[] {
        const indices: number[] = [];
        const count = radius === 0 ? 1 : sides;
        for (let i = 0; i < count; i++) {
            indices.push(vertices.length / 3);
            const angle = TWO_PI * i / sides;
            vertices.push(radius * correction * Math.cos(angle), y, radius * correction * Math.sin(angle));
        }
        return indices;
    }
    const lower = ring(bottom, -hh);
    const upper = ring(top, hh);
    if (bottom > 0) faces.push(lower);
    if (top > 0) faces.push([...upper].reverse());
    for (let i = 0; i < sides; i++) {
        const j = (i + 1) % sides;
        if (bottom === 0) faces.push([lower[0]!, upper[i]!, upper[j]!]);
        else if (top === 0) faces.push([lower[j]!, lower[i]!, upper[0]!]);
        else faces.push([lower[j]!, lower[i]!, upper[i]!, upper[j]!]);
    }
    return indexedSoup(vertices, faces);
}

/** Hull of two spheres on the y axis: `bottom` at y = -hh, `top` at y = hh. Needs |bottom - top| < 2 hh. */
function capsuleSoup(bottom: number, top: number, hh: number, sides: number, rings: number): Soup {
    const f = areaCorrection(sides);
    // The cone between the spheres touches both at this latitude: 0 for equal radii, above the equator when the bottom is larger.
    const tangent = Math.asin((bottom - top) / (2 * hh));
    // Ring k of a cap of radius r sits at distance u(k) from the sphere centre toward the cone, from the pole (k = 0) to the
    // tangent ring (k = n). The slab between two rings is a frustum of area-preserving polygons, so its volume is
    // (dy / 3) * pi * (a^2 + a b + b^2) for equivalent radii a and b. Walking from the tangent ring, where the radius is
    // exact, each ring radius is set so that this equals the sphere's exact slab volume. The volume beyond every ring
    // plane is then exact, which a plain inscribed ring stack (always too small, worst between the rings) is not.
    const cap = (r: number, latitude: number): { u: number[]; rho: number[] } => {
        if (r === 0) return { u: [0], rho: [0] };
        const arc = Math.PI / 2 + latitude;
        const n = Math.max(1, Math.round((rings * arc) / (Math.PI / 2)));
        const u = Array.from({ length: n + 1 }, (_, k) => r * Math.sin(-Math.PI / 2 + (k * arc) / n));
        const rho = new Array<number>(n + 1).fill(0);
        rho[n] = r * Math.cos(latitude);
        for (let k = n; k >= 2; k--) {
            const dy = u[k]! - u[k - 1]!;
            const slab = Math.PI * (r * r * dy - (u[k]! ** 3 - u[k - 1]! ** 3) / 3);
            const disc = (12 * slab) / (Math.PI * dy) - 3 * rho[k]! * rho[k]!;
            if (!(disc > 0)) throw new RangeError(`capsule ring ${k - 1} cannot be sized (sides ${sides}, capRings ${rings})`);
            rho[k - 1] = (-rho[k]! + Math.sqrt(disc)) / 2;
        }
        return { u, rho };
    };
    const lower = cap(bottom, tangent);
    const upper = cap(top, -tangent);
    const ringY: number[] = [];
    const ringR: number[] = [];
    for (let k = 1; k < lower.u.length; k++) {
        ringY.push(-hh + lower.u[k]!);
        ringR.push(lower.rho[k]! * f);
    }
    for (let k = upper.u.length - 1; k >= 1; k--) {
        ringY.push(hh - upper.u[k]!);
        ringR.push(upper.rho[k]! * f);
    }
    const nr = ringY.length;
    const v: number[] = [];
    for (let k = 0; k < nr; k++) {
        for (let i = 0; i < sides; i++) {
            v.push(ringR[k]! * Math.cos((TWO_PI * i) / sides), ringY[k]!, ringR[k]! * Math.sin((TWO_PI * i) / sides));
        }
    }
    const south = nr * sides;
    v.push(0, -hh - bottom, 0);
    const north = south + 1;
    v.push(0, hh + top, 0);
    const faces: number[][] = [];
    for (let i = 0; i < sides; i++) faces.push([south, (i + 1) % sides, i]);
    for (let k = 0; k < nr - 1; k++) {
        for (let i = 0; i < sides; i++) {
            const j = (i + 1) % sides;
            faces.push([k * sides + i, k * sides + j, (k + 1) * sides + j, (k + 1) * sides + i]);
        }
    }
    const last = (nr - 1) * sides;
    for (let i = 0; i < sides; i++) faces.push([north, last + i, last + ((i + 1) % sides)]);
    return indexedSoup(v, faces);
}

function hullSoup(vertices: ArrayLike<number>): Soup {
    const n = Math.floor(vertices.length / 3);
    if (n < 4) throw new RangeError(`convexHull needs at least 4 points, got ${n}`);
    const pts: Vector3[] = [];
    for (let i = 0; i < n; i++) {
        const x = vertices[i * 3]!;
        const y = vertices[i * 3 + 1]!;
        const z = vertices[i * 3 + 2]!;
        if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
            throw new RangeError(`convexHull vertex ${i} is not finite`);
        }
        pts.push(new Vector3(x, y, z));
    }
    const hull = new ConvexHull().setFromPoints(pts);
    if (hull.faces.length < 4) throw new RangeError("convexHull points are degenerate (coplanar or collinear)");
    const s: Soup = { pts: [], start: [0] };
    for (const face of hull.faces) {
        let e = face.edge;
        let count = 0;
        do {
            const p = e.head().point;
            s.pts.push(p.x, p.y, p.z);
            count++;
            e = e.next;
        } while (e !== face.edge);
        s.start.push(s.start[s.start.length - 1]! + count);
    }
    return s;
}

function toTyped(s: Soup): { points: Float64Array; faceStart: Int32Array; faceCount: number } {
    return { points: Float64Array.from(s.pts), faceStart: Int32Array.from(s.start), faceCount: s.start.length - 1 };
}

/** Clips a soup by n·x ≤ d and returns the result in the same coordinates. */
function clipSoup(s: Soup, nx: number, ny: number, nz: number, d: number): Soup {
    const t = toTyped(s);
    clipCore(t.points, t.faceStart, t.faceCount, nx, ny, nz, d, sharedScratch);
    return {
        pts: Array.from(sharedScratch.pts.subarray(0, sharedScratch.count * 3)),
        start: Array.from(sharedScratch.start.subarray(0, sharedScratch.faces + 1)),
    };
}

/** Fixes face winding, computes volume and centroid, and recenters. Throws on a degenerate body. */
function finalizeSoup(s: Soup): { poly: Polyhedron; cx: number; cy: number; cz: number } {
    const nf = s.start.length - 1;
    const np = s.pts.length / 3;
    if (nf < 4 || np < 4) throw new RangeError("degenerate polyhedron (fewer than 4 faces)");
    const pts = s.pts;
    let ax = 0;
    let ay = 0;
    let az = 0;
    for (let i = 0; i < np; i++) {
        ax += pts[i * 3]!;
        ay += pts[i * 3 + 1]!;
        az += pts[i * 3 + 2]!;
    }
    ax /= np;
    ay /= np;
    az /= np;

    for (let f = 0; f < nf; f++) {
        const a = s.start[f]!;
        const b = s.start[f + 1]!;
        let nx = 0;
        let ny = 0;
        let nz = 0;
        let fx = 0;
        let fy = 0;
        let fz = 0;
        for (let i = a; i < b; i++) {
            const j = i + 1 === b ? a : i + 1;
            const x0 = pts[i * 3]!;
            const y0 = pts[i * 3 + 1]!;
            const z0 = pts[i * 3 + 2]!;
            const x1 = pts[j * 3]!;
            const y1 = pts[j * 3 + 1]!;
            const z1 = pts[j * 3 + 2]!;
            nx += (y0 - y1) * (z0 + z1);
            ny += (z0 - z1) * (x0 + x1);
            nz += (x0 - x1) * (y0 + y1);
            fx += x0;
            fy += y0;
            fz += z0;
        }
        const cnt = b - a;
        const dot = nx * (fx / cnt - ax) + ny * (fy / cnt - ay) + nz * (fz / cnt - az);
        if (dot < 0) {
            for (let i = 0, j = cnt - 1; i < j; i++, j--) {
                for (let c = 0; c < 3; c++) {
                    const t = pts[(a + i) * 3 + c]!;
                    pts[(a + i) * 3 + c] = pts[(a + j) * 3 + c]!;
                    pts[(a + j) * 3 + c] = t;
                }
            }
        }
    }

    let V = 0;
    let mx = 0;
    let my = 0;
    let mz = 0;
    for (let f = 0; f < nf; f++) {
        const a = s.start[f]!;
        const b = s.start[f + 1]!;
        const o0 = a * 3;
        const p0x = pts[o0]! - ax;
        const p0y = pts[o0 + 1]! - ay;
        const p0z = pts[o0 + 2]! - az;
        for (let j = a + 1; j < b - 1; j++) {
            const o1 = j * 3;
            const p1x = pts[o1]! - ax;
            const p1y = pts[o1 + 1]! - ay;
            const p1z = pts[o1 + 2]! - az;
            const p2x = pts[o1 + 3]! - ax;
            const p2y = pts[o1 + 4]! - ay;
            const p2z = pts[o1 + 5]! - az;
            const vol = (p0x * (p1y * p2z - p1z * p2y) - p0y * (p1x * p2z - p1z * p2x) + p0z * (p1x * p2y - p1y * p2x)) / 6;
            V += vol;
            mx += vol * (p0x + p1x + p2x);
            my += vol * (p0y + p1y + p2y);
            mz += vol * (p0z + p1z + p2z);
        }
    }
    if (!(V > 1e-18) || !Number.isFinite(V)) throw new RangeError("degenerate polyhedron (zero volume)");
    const cx = ax + mx / (4 * V);
    const cy = ay + my / (4 * V);
    const cz = az + mz / (4 * V);
    const points = new Float64Array(pts.length);
    let r2 = 0;
    for (let i = 0; i < np; i++) {
        const x = pts[i * 3]! - cx;
        const y = pts[i * 3 + 1]! - cy;
        const z = pts[i * 3 + 2]! - cz;
        points[i * 3] = x;
        points[i * 3 + 1] = y;
        points[i * 3 + 2] = z;
        r2 = Math.max(r2, x * x + y * y + z * z);
    }
    return {
        poly: { points, faceStart: Int32Array.from(s.start), faceCount: nf, volume: V, radius: Math.sqrt(r2) },
        cx,
        cy,
        cz,
    };
}

/** Splits a convex soup into `count` slabs of equal width along its longest axis. */
function sliceSoup(s: Soup, count: number): Soup[] {
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < s.pts.length; i += 3) {
        for (let c = 0; c < 3; c++) {
            min[c] = Math.min(min[c]!, s.pts[i + c]!);
            max[c] = Math.max(max[c]!, s.pts[i + c]!);
        }
    }
    let axis = 0;
    for (let c = 1; c < 3; c++) if (max[c]! - min[c]! > max[axis]! - min[axis]!) axis = c;
    const ax = axis === 0 ? 1 : 0;
    const ay = axis === 1 ? 1 : 0;
    const az = axis === 2 ? 1 : 0;
    const lo0 = min[axis]!;
    const width = max[axis]! - lo0;
    const out: Soup[] = [];
    for (let i = 0; i < count; i++) {
        const lo = lo0 + (width * i) / count;
        const hi = lo0 + (width * (i + 1)) / count;
        let cur = s;
        if (i > 0) cur = clipSoup(cur, -ax, -ay, -az, -lo);
        if (i < count - 1) cur = clipSoup(cur, ax, ay, az, hi);
        out.push(cur);
    }
    return out;
}

// ---------------------------------------------------------------------------------------------------------------
// Cells
// ---------------------------------------------------------------------------------------------------------------

export interface HydroShapeEntry {
    shape: HydroShape;
    /** Collider offset in the body frame. Default origin. */
    position?: readonly [number, number, number];
    /** Collider orientation in the body frame as (x, y, z, w). Default identity. */
    rotation?: readonly [number, number, number, number];
    /** Split a polyhedral shape into this many slabs along its longest axis, each sampling the water on its own. */
    slices?: number;
}

export interface BuildCellsOptions {
    /** Sides of the prisms and rings used for cylinders and capsules. Default 24. */
    sides?: number;
    /** Latitude rings per capsule hemisphere. Default 6. */
    capRings?: number;
    /** Default slab count for polyhedral shapes. Default 1. */
    slices?: number;
}

export interface HydroCell {
    /** Cell origin (its centroid) in the body frame. */
    readonly offset: Float64Array;
    /** Row-major rotation of the cell frame in the body frame. */
    readonly rotation: Float64Array;
    readonly volume: number;
    /** Bounding-sphere radius about the cell origin. */
    readonly radius: number;
    /** > 0 for an analytic sphere cell, 0 for a polyhedron. */
    readonly sphereRadius: number;
    readonly poly: Polyhedron | null;
}

function positive(v: number, what: string): number {
    if (!(v > 0) || !Number.isFinite(v)) throw new RangeError(`${what} must be a positive finite number, got ${v}`);
    return v;
}

export function buildCells(entries: readonly HydroShapeEntry[], options: BuildCellsOptions = {}): HydroCell[] {
    const sides = options.sides ?? 24;
    const rings = options.capRings ?? 6;
    const defaultSlices = options.slices ?? 1;
    if (!Number.isInteger(sides) || sides < 3) throw new RangeError(`sides must be an integer >= 3, got ${sides}`);
    if (!Number.isInteger(rings) || rings < 1) throw new RangeError(`capRings must be an integer >= 1, got ${rings}`);
    if (!Number.isInteger(defaultSlices) || defaultSlices < 1) throw new RangeError(`slices must be an integer >= 1, got ${defaultSlices}`);

    const cells: HydroCell[] = [];
    const pushSphere = (r: number, x: number, y: number, z: number, rotation: Float64Array): void => {
        cells.push({
            offset: Float64Array.of(x, y, z),
            rotation,
            volume: (4 / 3) * Math.PI * r * r * r,
            radius: r,
            sphereRadius: r,
            poly: null,
        });
    };
    for (let e = 0; e < entries.length; e++) {
        const entry = entries[e]!;
        const pos = entry.position ?? [0, 0, 0];
        const q = entry.rotation ?? [0, 0, 0, 1];
        if (![...pos, ...q].every(Number.isFinite)) throw new RangeError(`entries[${e}] position/rotation must be finite`);
        if (!(Math.hypot(q[0], q[1], q[2], q[3]) > 1e-9)) throw new RangeError(`entries[${e}].rotation is not a quaternion`);
        const rot = new Float64Array(9);
        quatToMat3({ x: q[0], y: q[1], z: q[2], w: q[3] }, rot);
        const slices = entry.slices ?? defaultSlices;
        if (!Number.isInteger(slices) || slices < 1) throw new RangeError(`entries[${e}].slices must be an integer >= 1, got ${slices}`);

        const shape = entry.shape;
        let soup: Soup;
        let trueVolume = 0;
        switch (shape.type) {
            case "sphere": {
                pushSphere(positive(shape.radius, "sphere.radius"), pos[0], pos[1], pos[2], rot);
                continue;
            }
            case "box": {
                const [sx, sy, sz] = shape.size;
                soup = boxSoup(positive(sx, "box.size[0]") / 2, positive(sy, "box.size[1]") / 2, positive(sz, "box.size[2]") / 2);
                break;
            }
            case "cylinder": {
                const hh = positive(shape.height, "cylinder.height") / 2;
                soup = frustumSoup(shape.radiusBottom, shape.radiusTop, hh, sides);
                break;
            }
            case "capsule": {
                const hh = positive(shape.height, "capsule.height") / 2;
                const { radiusBottom, radiusTop } = shape;
                if (![radiusBottom, radiusTop].every(r => Number.isFinite(r) && r >= 0) || Math.max(radiusBottom, radiusTop) === 0) {
                    throw new RangeError("capsule radii must be finite and nonnegative with at least one positive radius");
                }
                if (Math.abs(radiusBottom - radiusTop) >= shape.height) {
                    // The larger sphere contains the smaller one, so the hull is that sphere.
                    const y = radiusBottom > radiusTop ? -hh : hh;
                    pushSphere(Math.max(radiusBottom, radiusTop), pos[0] + rot[1]! * y, pos[1] + rot[4]! * y, pos[2] + rot[7]! * y, rot);
                    continue;
                }
                soup = capsuleSoup(radiusBottom, radiusTop, hh, sides, rings);
                trueVolume = roundHullMassProperties(shape).volume;
                break;
            }
            case "convexHull": {
                soup = hullSoup(shape.vertices);
                break;
            }
            default: {
                const never: never = shape;
                throw new RangeError(`unsupported shape ${JSON.stringify(never)}`);
            }
        }

        if (trueVolume > 0) {
            // Only the tip cone is not volume-matched; scale the stack by that last sliver so that a fully
            // submerged capsule displaces exactly the analytic volume.
            const v = finalizeSoup({ pts: soup.pts.slice(), start: soup.start.slice() }).poly.volume;
            const s = Math.cbrt(trueVolume / v);
            for (let i = 0; i < soup.pts.length; i++) soup.pts[i] = soup.pts[i]! * s;
        }

        const pieces = slices > 1 ? sliceSoup(soup, slices) : [soup];
        for (const piece of pieces) {
            const fin = finalizeSoup(piece);
            const ox = pos[0] + rot[0]! * fin.cx + rot[1]! * fin.cy + rot[2]! * fin.cz;
            const oy = pos[1] + rot[3]! * fin.cx + rot[4]! * fin.cy + rot[5]! * fin.cz;
            const oz = pos[2] + rot[6]! * fin.cx + rot[7]! * fin.cy + rot[8]! * fin.cz;
            cells.push({
                offset: Float64Array.of(ox, oy, oz),
                rotation: rot,
                volume: fin.poly.volume,
                radius: fin.poly.radius,
                sphereRadius: 0,
                poly: fin.poly,
            });
        }
    }
    return cells;
}

export function totalVolume(cells: readonly HydroCell[]): number {
    let v = 0;
    for (const c of cells) v += c.volume;
    return v;
}

/** Submerged part of a cell under the plane n·x = d given in the cell frame. Exact early-outs when clear of the plane. */
export function cellSubmerged(
    cell: HydroCell,
    nx: number,
    ny: number,
    nz: number,
    d: number,
    out: Submerged,
    scr: ClipScratch = sharedScratch,
): Submerged {
    if (d >= cell.radius) {
        out.clear();
        out.volume = cell.volume;
        return out;
    }
    if (d <= -cell.radius) {
        out.clear();
        return out;
    }
    if (cell.sphereRadius > 0) return sphereSubmerged(cell.sphereRadius, nx, ny, nz, d, out);
    return clipPolyhedron(cell.poly!, nx, ny, nz, d, out, scr);
}

/** Wetted disk area fraction under a plane. Depth is measured along its unit
 * normal, positive below water. Alignment is the dot of disk and plane normals. */
export function submergedDiskFraction(depth: number, radius: number, alignment = 0): number {
    positive(radius, "Disk radius");
    if (!Number.isFinite(depth) || !(Math.abs(alignment) <= 1 + 1e-12)) throw new RangeError("Invalid disk plane");
    if (depth === 0) return 0.5;
    const extent = radius * Math.sqrt(Math.max(0, 1 - alignment * alignment));
    if (depth >= extent) return 1;
    if (depth <= -extent) return 0;
    const x = depth / extent;
    return (Math.acos(-x) + x * Math.sqrt(1 - x * x)) / Math.PI;
}

/** Upright equilibrium plane in local Y for disjoint displacement cells. */
export function equilibriumWaterline(cells: readonly HydroCell[], massKg: number, densityKgM3 = 1000): number {
    const target = positive(massKg, "Mass") / positive(densityKgM3, "Fluid density");
    if (!(target < totalVolume(cells))) throw new RangeError("Mass exceeds usable displacement");
    let low = Infinity, high = -Infinity;
    for (const cell of cells) {
        low = Math.min(low, cell.offset[1]! - cell.radius);
        high = Math.max(high, cell.offset[1]! + cell.radius);
    }
    const out = new Submerged();
    for (let i = 0; i < 52; i++) {
        const y = (low + high) / 2;
        let volume = 0;
        for (const cell of cells) {
            const r = cell.rotation;
            volume += cellSubmerged(cell, r[3]!, r[4]!, r[5]!, y - cell.offset[1]!, out).volume;
        }
        if (volume < target) low = y;
        else high = y;
    }
    return (low + high) / 2;
}

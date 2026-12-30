import { clamp, dist3, requireFinite } from "./math.js";

/**
 * Continuous walls and modular barriers along a routed or spline road.
 *
 * Profile coordinates are meters in the cross-section: +x outward from the
 * pavement edge, +y up the banked surface normal. A closed profile wound
 * counter-clockwise produces outward-facing normals. Module frames use the
 * same axes as the road: local +X is road-left, +Y is up, +Z follows traffic.
 */

export interface BarrierSample {
    readonly s: number;
    readonly pos: readonly [number, number, number];
    readonly tangent: readonly [number, number, number];
    readonly left: readonly [number, number, number];
    readonly bank?: number;
    readonly halfWidth?: number;
}

export interface BarrierRoadLike {
    readonly length: number;
    readonly halfWidth?: number;
    readonly closed?: boolean;
    readonly samples: readonly BarrierSample[];
    at(s: number): BarrierSample;
}

export type BarrierSide = "left" | "right";

export interface StationRange {
    readonly from: number;
    readonly to: number;
}

/** A junction from `buildRoadNetwork`, or the same shape. */
export interface BarrierJunction {
    readonly link: {
        readonly host: BarrierRoadLike;
        readonly branch: BarrierRoadLike;
        readonly hostS: number;
        readonly branchS: number;
    };
    readonly seams: readonly {
        readonly s: number;
        readonly pos: readonly [number, number, number];
    }[];
}

export interface ExtrudeRoadWallOptions {
    /** [outward, up] pairs in meters. Repeat the first point, or set `profileClosed`, to close a solid. */
    readonly profile: readonly (readonly [number, number])[];
    readonly side?: BarrierSide | "both";
    /** Treat `profile` as a loop even when the first point is not repeated. */
    readonly profileClosed?: boolean;
    /** Meters along the surface from the pavement edge out to the profile origin. Default 0. */
    readonly outward?: number;
    /** Stations to leave open, for example a junction mouth. On a closed road, `to < from` wraps the seam. */
    readonly gaps?: readonly StationRange[];
    /** Junctions whose trimmed approaches on this road become gaps. */
    readonly junctions?: readonly BarrierJunction[];
    /** Resample spacing in meters. Default: the road's own samples. */
    readonly step?: number;
    /** Meters per UV unit along the road and around the profile. Default 1. */
    readonly uvScale?: number;
    /** Per-span vertex sets for Rapier convex hulls. Default true. */
    readonly hulls?: boolean;
    /** Seal the ends of an open span when the profile is closed. Default true. */
    readonly caps?: boolean;
}

export interface RoadWallHull {
    readonly side: BarrierSide;
    readonly s0: number;
    readonly s1: number;
    /** Indices into `positions` for the two profile rings of this span. */
    readonly vertices: Uint32Array;
    /** Flat xyz of those vertices, suitable for a convex hull collider. */
    readonly points: Float32Array;
}

export interface RoadWallGeometry {
    readonly positions: Float32Array;
    readonly normals: Float32Array;
    readonly uvs: Float32Array;
    readonly indices: Uint32Array;
    readonly hulls: readonly RoadWallHull[];
}

export interface PlaceRoadBarriersOptions {
    readonly side?: BarrierSide | "both";
    /**
     * Module length along the road, meters. Centers are at least this far apart.
     * Inner curves spread them further so the collision boxes do not overlap.
     */
    readonly length: number;
    /**
     * Collision half extents in the module frame: local +X (road left),
     * +Y (up), +Z (forward). `2 * boxHalfExtents[2]` must not exceed `length`.
     */
    readonly boxHalfExtents: readonly [number, number, number];
    /** Surface meters from the pavement edge to the box center. Defaults to the lateral half-extent. */
    readonly outward?: number;
    /** Extra meters added between modules on top of the curvature gap. Default 0. */
    readonly spacing?: number;
    readonly gaps?: readonly StationRange[];
    readonly junctions?: readonly BarrierJunction[];
}

export interface RoadBarrierPlacement {
    readonly position: [number, number, number];
    /** Unit quaternion `[x, y, z, w]`. */
    readonly quaternion: [number, number, number, number];
    readonly length: number;
    readonly boxHalfExtents: [number, number, number];
    readonly side: BarrierSide;
    /** Station of the module center. */
    readonly s: number;
}

type Vec2 = [number, number];
type Vec3 = [number, number, number];
type Span = { from: number; to: number; loop: boolean };

const EPS = 1e-4;

function add3(a: readonly [number, number, number], b: Vec3, k = 1): Vec3 {
    return [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k];
}
function dot3(a: readonly [number, number, number], b: readonly [number, number, number]): number {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
function cross3(a: readonly [number, number, number], b: readonly [number, number, number]): Vec3 {
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ];
}
function norm3(a: readonly [number, number, number]): number {
    return Math.hypot(a[0], a[1], a[2]);
}
function normalize3(a: Vec3): Vec3 {
    const l = norm3(a);
    if (!(l > 0)) throw new RangeError("degenerate road frame");
    return [a[0] / l, a[1] / l, a[2] / l];
}
function mod(s: number, length: number): number {
    const m = s % length;
    return m < 0 ? m + length : m;
}

function sidesOf(side: BarrierSide | "both" | undefined): BarrierSide[] {
    if (side === undefined || side === "both") return ["left", "right"];
    if (side === "left" || side === "right") return [side];
    throw new RangeError("side must be left, right, or both");
}

function requireRoad(road: BarrierRoadLike) {
    if (!road || !(road.length > 0) || !Number.isFinite(road.length))
        throw new RangeError("road length must be positive");
    if (!road.samples || road.samples.length < 2 || typeof road.at !== "function")
        throw new RangeError("road needs samples and at()");
}

function sampleAt(road: BarrierRoadLike, s: number): BarrierSample {
    if (road.closed) {
        const m = mod(s, road.length);
        if (m === 0) return road.at(0);
        return road.at(m);
    }
    return road.at(clamp(s, 0, road.length));
}

interface SectionFrame {
    surfaceLeft: Vec3;
    surfaceUp: Vec3;
    half: number;
    cos: number;
}

function crossSection(road: BarrierRoadLike, sample: BarrierSample): SectionFrame {
    const bank = sample.bank ?? 0;
    requireFinite("bank", bank);
    if (Math.abs(bank) >= Math.PI / 2) throw new RangeError("bank must be in (-pi/2, pi/2)");
    let lx = sample.left[0], lz = sample.left[2];
    const ll = Math.hypot(lx, lz);
    if (!(ll > 0)) throw new RangeError("road sample has no lateral axis");
    lx /= ll;
    lz /= ll;
    const half = sample.halfWidth ?? road.halfWidth;
    if (!(half !== undefined && half > 0 && Number.isFinite(half)))
        throw new RangeError("road sample has no positive halfWidth");
    const cos = Math.cos(bank), sin = Math.sin(bank);
    return {
        surfaceLeft: [lx * cos, sin, lz * cos],
        surfaceUp: [-lx * sin, cos, -lz * sin],
        half,
        cos,
    };
}

/** Pavement edge, then `outward` meters further out and `up` meters up the surface. */
function sidePoint(road: BarrierRoadLike, sample: BarrierSample, side: BarrierSide, outward: number, up: number): Vec3 {
    const frame = crossSection(road, sample);
    const sign = side === "left" ? 1 : -1;
    const dist = sign * (frame.half / frame.cos + outward);
    return add3(add3(sample.pos, frame.surfaceLeft, dist), frame.surfaceUp, up);
}

function polygonArea(pts: readonly Vec2[]): number {
    let area = 0;
    for (let i = 0; i < pts.length; i++) {
        const p = pts[i], q = pts[(i + 1) % pts.length];
        area += p[0] * q[1] - q[0] * p[1];
    }
    return area * 0.5;
}

function isConvex(pts: readonly Vec2[]): boolean {
    let sign = 0;
    for (let i = 0; i < pts.length; i++) {
        const a = pts[i], b = pts[(i + 1) % pts.length], c = pts[(i + 2) % pts.length];
        const cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        if (Math.abs(cross) <= 1e-10) continue;
        const s = Math.sign(cross);
        if (sign && s !== sign) return false;
        sign = s;
    }
    return sign !== 0;
}

function pointInTri(p: Vec2, a: Vec2, b: Vec2, c: Vec2): boolean {
    const cross = (u: Vec2, v: Vec2, w: Vec2) => (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]);
    const c1 = cross(a, b, p), c2 = cross(b, c, p), c3 = cross(c, a, p);
    const neg = c1 < -1e-12 || c2 < -1e-12 || c3 < -1e-12;
    const pos = c1 > 1e-12 || c2 > 1e-12 || c3 > 1e-12;
    return !(neg && pos);
}

/** CCW triangle indices into `pts`. Collinear corners stay so the wall can use them. */
function triangulateProfile(pts: readonly Vec2[]): number[] {
    const n = pts.length;
    if (n < 3) throw new RangeError("closed profile needs at least three points");
    if (isConvex(pts)) {
        const tris: number[] = [];
        for (let i = 1; i < n - 1; i++) {
            const a = pts[0], b = pts[i], c = pts[i + 1];
            const cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if (Math.abs(cross) > 1e-12) tris.push(0, i, i + 1);
        }
        if (!tris.length) throw new RangeError("profile has no area");
        return tris;
    }
    const prev = new Array<number>(n);
    const next = new Array<number>(n);
    for (let i = 0; i < n; i++) {
        prev[i] = (i + n - 1) % n;
        next[i] = (i + 1) % n;
    }
    const tris: number[] = [];
    let count = n;
    let cursor = 0;
    let guard = 0;
    const active = (i: number) => next[prev[i]] === i && prev[i] !== i && next[i] !== i;
    while (count > 3 && guard++ < n * n) {
        let clipped = false;
        let v = cursor;
        for (let k = 0; k < count; k++) {
            const a = prev[v], b = v, c = next[v];
            const pa = pts[a], pb = pts[b], pc = pts[c];
            const cross = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
            if (cross > 1e-12) {
                let inside = false;
                for (let u = next[c]; u !== a; u = next[u]) {
                    if (pointInTri(pts[u], pa, pb, pc)) {
                        inside = true;
                        break;
                    }
                }
                if (!inside) {
                    tris.push(a, b, c);
                    next[a] = c;
                    prev[c] = a;
                    count--;
                    cursor = c;
                    clipped = true;
                    break;
                }
            }
            v = next[v];
        }
        if (!clipped) throw new RangeError("profile is not a simple polygon");
    }
    const start = prev.findIndex((_, i) => active(i));
    if (start < 0) throw new RangeError("profile is not a simple polygon");
    tris.push(prev[start], start, next[start]);
    return tris;
}

function parseProfile(profile: readonly (readonly [number, number])[], profileClosed: boolean | undefined) {
    if (!profile || profile.length < 2) throw new RangeError("profile needs at least two points");
    const pts: Vec2[] = profile.map((point) => {
        if (!point || point.length < 2 || !Number.isFinite(point[0]) || !Number.isFinite(point[1]))
            throw new RangeError("profile points must be finite [lateral, vertical] pairs");
        return [point[0], point[1]];
    });
    let closed = profileClosed ?? false;
    const a = pts[0], b = pts[pts.length - 1];
    if (Math.hypot(a[0] - b[0], a[1] - b[1]) <= 1e-8) {
        pts.pop();
        closed = true;
    }
    if (closed && pts.length < 3) throw new RangeError("closed profile needs at least three points");
    if (closed) {
        const area = polygonArea(pts);
        if (!(Math.abs(area) > 0)) throw new RangeError("profile has no area");
        if (area < 0) pts.reverse();
    }
    const segCount = closed ? pts.length : pts.length - 1;
    for (let i = 0; i < segCount; i++) {
        const p = pts[i], q = pts[(i + 1) % pts.length];
        if (Math.hypot(q[0] - p[0], q[1] - p[1]) <= 1e-12)
            throw new RangeError("profile has a zero-length edge");
    }
    return { pts, closed };
}

function profileNormals(pts: readonly Vec2[], closed: boolean): Vec2[] {
    const n = pts.length;
    const segCount = closed ? n : n - 1;
    const edges: Vec2[] = [];
    for (let i = 0; i < segCount; i++) {
        const p = pts[i], q = pts[(i + 1) % n];
        const dx = q[0] - p[0], dy = q[1] - p[1];
        const len = Math.hypot(dx, dy);
        edges.push([dy / len, -dx / len]);
    }
    return pts.map((_, i) => {
        const incoming = !closed && i === 0 ? edges[0]
            : edges[closed ? (i - 1 + segCount) % segCount : i - 1];
        const outgoing = !closed && i === n - 1 ? edges[n - 2] : edges[closed ? i % segCount : i];
        const x = incoming[0] + outgoing[0], y = incoming[1] + outgoing[1];
        const len = Math.hypot(x, y);
        return len > 0 ? [x / len, y / len] : incoming;
    });
}

function profileVs(pts: readonly Vec2[], closed: boolean): number[] {
    const vs = [0];
    for (let i = 0; i < pts.length - 1; i++)
        vs.push(vs[i] + Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]));
    if (closed) vs.push(vs[vs.length - 1] + Math.hypot(pts[0][0] - pts[pts.length - 1][0], pts[0][1] - pts[pts.length - 1][1]));
    return vs;
}

function normalizeGaps(length: number, gaps: readonly StationRange[], closed: boolean): [number, number][] {
    const parts: [number, number][] = [];
    for (const gap of gaps) {
        requireFinite("gap", gap.from, gap.to);
        if (closed) {
            let from = gap.from, to = gap.to;
            if (to < from) to += length * Math.max(1, Math.ceil((from - to) / length));
            if (to - from >= length - 1e-9) {
                parts.push([0, length]);
                continue;
            }
            const start = mod(from, length);
            const end = start + (to - from);
            if (end <= length) parts.push([start, end]);
            else {
                parts.push([start, length]);
                if (end - length > 1e-9) parts.push([0, end - length]);
            }
        } else {
            if (gap.to < gap.from) throw new RangeError("gap end is before its start");
            const from = clamp(gap.from, 0, length);
            const to = clamp(gap.to, 0, length);
            if (to - from > 1e-9) parts.push([from, to]);
        }
    }
    parts.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    const merged: [number, number][] = [];
    for (const part of parts) {
        const last = merged[merged.length - 1];
        if (last && part[0] <= last[1] + 1e-6) last[1] = Math.max(last[1], part[1]);
        else merged.push([part[0], part[1]]);
    }
    return merged;
}

function seamOnRoad(road: BarrierRoadLike, seam: { s: number; pos: readonly [number, number, number] }): boolean {
    if (!(seam.s >= -1e-4 && seam.s <= road.length + 1e-4) || !seam.pos) return false;
    const sample = road.at(clamp(seam.s, 0, road.length));
    return dist3(sample.pos, seam.pos) <= 0.05;
}

/** Station ranges this road gives up to each junction mouth. Pass `side` to omit gaps on the uninterrupted shoulder of a T-junction. */
export function roadJunctionGaps(
    road: BarrierRoadLike,
    junctions: readonly BarrierJunction[],
    side?: BarrierSide,
): StationRange[] {
    requireRoad(road);
    const raw: StationRange[] = [];
    for (const junction of junctions) {
        const link = junction?.link;
        if (!link || (link.host !== road && link.branch !== road)) continue;
        const seams = junction.seams ?? [];
        const mine = seams.filter(seam => seamOnRoad(road, seam));
        if (side && link.host === road && mine.length >= 2) {
            const otherSeams = seams.filter(seam => !seamOnRoad(road, seam));
            if (otherSeams.length > 0) {
                const hostSec = road.at(clamp(link.hostS, 0, road.length));
                const sign = side === "left" ? 1 : -1;
                const opensThisSide = otherSeams.some(seam => {
                    const dx = seam.pos[0] - hostSec.pos[0];
                    const dz = seam.pos[2] - hostSec.pos[2];
                    return (dx * hostSec.left[0] + dz * hostSec.left[2]) * sign > 0;
                });
                if (!opensThisSide) continue;
            }
        }
        if (mine.length >= 2) {
            const stations = mine.map(seam => clamp(seam.s, 0, road.length)).sort((a, b) => a - b);
            raw.push({ from: stations[0], to: stations[stations.length - 1] });
        } else if (mine.length === 1) {
            const station = clamp(mine[0].s, 0, road.length);
            const anchor = clamp(link.branch === road ? link.branchS : link.hostS, 0, road.length);
            raw.push({ from: Math.min(anchor, station), to: Math.max(anchor, station) });
        }
    }
    return normalizeGaps(road.length, raw, !!road.closed).map(([from, to]) => ({ from, to }));
}

function combinedGaps(
    road: BarrierRoadLike,
    gaps: readonly StationRange[] | undefined,
    junctions: readonly BarrierJunction[] | undefined,
    side?: BarrierSide,
) {
    const listed = gaps ?? [];
    const cut = junctions?.length ? roadJunctionGaps(road, junctions, side) : [];
    return normalizeGaps(road.length, [...listed, ...cut], !!road.closed);
}

function wallSpans(road: BarrierRoadLike, gaps: readonly [number, number][]): Span[] {
    if (road.closed && gaps.length === 0) return [{ from: 0, to: road.length, loop: true }];
    const spans: Span[] = [];
    if (road.closed) {
        if (gaps.length === 1 && gaps[0][0] <= EPS && gaps[0][1] >= road.length - EPS) return spans;
        for (let i = 0; i < gaps.length; i++) {
            const from = gaps[i][1];
            const next = gaps[(i + 1) % gaps.length][0];
            const to = i + 1 < gaps.length ? next : next + road.length;
            if (to - from > 1e-3) spans.push({ from, to, loop: false });
        }
        return spans;
    }
    let cursor = 0;
    for (const [from, to] of gaps) {
        if (from - cursor > 1e-3) spans.push({ from: cursor, to: from, loop: false });
        cursor = Math.max(cursor, to);
    }
    if (road.length - cursor > 1e-3) spans.push({ from: cursor, to: road.length, loop: false });
    return spans;
}

function dedupeStations(stations: number[]): number[] {
    stations.sort((a, b) => a - b);
    const out: number[] = [];
    for (const s of stations) {
        if (!out.length || s - out[out.length - 1] > EPS) out.push(s);
    }
    return out;
}

function spanStations(road: BarrierRoadLike, span: Span, step: number | undefined): number[] {
    const { length } = road;
    if (span.loop) {
        const list: number[] = [];
        if (step) {
            for (let s = 0; s < length - EPS; s += step) list.push(s);
        } else {
            for (const sample of road.samples) if (sample.s < length - EPS) list.push(sample.s);
        }
        if (!list.length || list[0] > EPS) list.unshift(0);
        return dedupeStations(list);
    }
    const list = [span.from];
    if (step) {
        for (let s = span.from + step; s < span.to - EPS; s += step) list.push(s);
    } else {
        for (const sample of road.samples) {
            let s = sample.s;
            if (s < span.from - EPS) s += length;
            if (s > span.from + EPS && s < span.to - EPS) list.push(s);
        }
    }
    list.push(span.to);
    return dedupeStations(list);
}

function quatFromBasis(x: Vec3, y: Vec3, z: Vec3): [number, number, number, number] {
    const m00 = x[0], m01 = y[0], m02 = z[0];
    const m10 = x[1], m11 = y[1], m12 = z[1];
    const m20 = x[2], m21 = y[2], m22 = z[2];
    const trace = m00 + m11 + m22;
    let qx: number, qy: number, qz: number, qw: number;
    if (trace > 0) {
        const s = 0.5 / Math.sqrt(trace + 1);
        qw = 0.25 / s;
        qx = (m21 - m12) * s;
        qy = (m02 - m20) * s;
        qz = (m10 - m01) * s;
    } else if (m00 > m11 && m00 > m22) {
        const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
        qw = (m21 - m12) / s;
        qx = 0.25 * s;
        qy = (m01 + m10) / s;
        qz = (m02 + m20) / s;
    } else if (m11 > m22) {
        const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
        qw = (m02 - m20) / s;
        qx = (m01 + m10) / s;
        qy = 0.25 * s;
        qz = (m12 + m21) / s;
    } else {
        const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
        qw = (m10 - m01) / s;
        qx = (m02 + m20) / s;
        qy = (m12 + m21) / s;
        qz = 0.25 * s;
    }
    const n = Math.hypot(qx, qy, qz, qw);
    return [qx / n, qy / n, qz / n, qw / n];
}

interface BuiltProfile {
    pts: Vec2[];
    closed: boolean;
    normals: Vec2[];
    vs: number[];
    tris: number[];
}

function buildProfile(profile: readonly (readonly [number, number])[], profileClosed: boolean | undefined): BuiltProfile {
    const parsed = parseProfile(profile, profileClosed);
    return {
        ...parsed,
        normals: profileNormals(parsed.pts, parsed.closed),
        vs: profileVs(parsed.pts, parsed.closed),
        tris: parsed.closed ? triangulateProfile(parsed.pts) : [],
    };
}

export function extrudeRoadWall(road: BarrierRoadLike, options: ExtrudeRoadWallOptions): RoadWallGeometry {
    requireRoad(road);
    const profile = buildProfile(options.profile, options.profileClosed);
    const sides = sidesOf(options.side);
    const outward = options.outward ?? 0;
    const uvScale = options.uvScale ?? 1;
    const wantHulls = options.hulls !== false;
    const wantCaps = options.caps !== false;
    requireFinite("wall", outward, uvScale);
    if (!(uvScale > 0)) throw new RangeError("uvScale must be positive");
    if (options.step !== undefined) {
        requireFinite("step", options.step);
        if (!(options.step > 0) || road.length / options.step > 2_000_000)
            throw new RangeError("wall step must be a positive finite spacing");
    }
    const positions: number[] = [];
    const normals: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];
    const hulls: RoadWallHull[] = [];
    const pn = profile.pts.length;

    function emitRing(sample: BarrierSample, side: BarrierSide, u: number) {
        const frame = crossSection(road, sample);
        const sign = side === "left" ? 1 : -1;
        const outwardDir = [frame.surfaceLeft[0] * sign, frame.surfaceLeft[1] * sign, frame.surfaceLeft[2] * sign] as Vec3;
        const base = positions.length / 3;
        for (let i = 0; i < pn; i++) {
            const [px, py] = profile.pts[i];
            const dist = sign * (frame.half / frame.cos + outward + px);
            const point = add3(add3(sample.pos, frame.surfaceLeft, dist), frame.surfaceUp, py);
            const n2 = profile.normals[i];
            const normal = normalize3([
                outwardDir[0] * n2[0] + frame.surfaceUp[0] * n2[1],
                outwardDir[1] * n2[0] + frame.surfaceUp[1] * n2[1],
                outwardDir[2] * n2[0] + frame.surfaceUp[2] * n2[1],
            ]);
            positions.push(point[0], point[1], point[2]);
            normals.push(normal[0], normal[1], normal[2]);
            uvs.push(u / uvScale, profile.vs[i] / uvScale);
        }
        return base;
    }

    function emitQuads(a: number, b: number, mirror: boolean) {
        const segCount = profile.closed ? pn : pn - 1;
        for (let i = 0; i < segCount; i++) {
            const a0 = a + i, a1 = a + (i + 1) % pn;
            const b0 = b + i, b1 = b + (i + 1) % pn;
            // A right-side frame mirrors the profile, so the same index order faces the road.
            if (mirror) indices.push(a0, b0, a1, a1, b0, b1);
            else indices.push(a0, a1, b0, a1, b1, b0);
        }
    }

    function emitHull(side: BarrierSide, s0: number, s1: number, a: number, b: number) {
        const vertices = new Uint32Array(pn * 2);
        const points = new Float32Array(pn * 2 * 3);
        for (let i = 0; i < pn; i++) {
            vertices[i] = a + i;
            vertices[pn + i] = b + i;
            points.set(positions.slice((a + i) * 3, (a + i) * 3 + 3), i * 3);
            points.set(positions.slice((b + i) * 3, (b + i) * 3 + 3), (pn + i) * 3);
        }
        const station = (s: number) => road.closed ? mod(s, road.length) : s;
        hulls.push({ side, s0: station(s0), s1: station(s1), vertices, points });
    }

    function emitCaps(start: number, end: number, flipStart: boolean) {
        for (let i = 0; i < profile.tris.length; i += 3) {
            const a = profile.tris[i], b = profile.tris[i + 1], c = profile.tris[i + 2];
            if (flipStart) indices.push(start + a, start + c, start + b);
            else indices.push(start + a, start + b, start + c);
            if (flipStart) indices.push(end + a, end + b, end + c);
            else indices.push(end + a, end + c, end + b);
        }
    }

    for (const side of sides) {
        const spans = wallSpans(road, combinedGaps(road, options.gaps, options.junctions, side));
        const probe = crossSection(road, sampleAt(road, 0));
        const sign = side === "left" ? 1 : -1;
        const mirror = dot3(
            cross3(
                [probe.surfaceLeft[0] * sign, probe.surfaceLeft[1] * sign, probe.surfaceLeft[2] * sign],
                probe.surfaceUp,
            ),
            sampleAt(road, 0).tangent,
        ) < 0;
        for (const span of spans) {
            const stations = spanStations(road, span, options.step);
            if (span.loop ? stations.length < 3 : stations.length < 2) continue;
            const rings: number[] = [];
            for (const s of stations) {
                const sample = sampleAt(road, s);
                rings.push(emitRing(sample, side, span.loop ? s : s - span.from));
            }
            const segments = span.loop ? rings.length : rings.length - 1;
            for (let i = 0; i < segments; i++) {
                const next = (i + 1) % rings.length;
                emitQuads(rings[i], rings[next], mirror);
                if (wantHulls) {
                    const s0 = stations[i];
                    const s1 = span.loop && next === 0 ? road.length : stations[next];
                    emitHull(side, s0, s1, rings[i], rings[next]);
                }
            }
            if (!span.loop && profile.closed && wantCaps && profile.tris.length) {
                const sample = sampleAt(road, stations[0]);
                const frame = crossSection(road, sample);
                const sign = side === "left" ? 1 : -1;
                const outwardDir: Vec3 = [frame.surfaceLeft[0] * sign, frame.surfaceLeft[1] * sign, frame.surfaceLeft[2] * sign];
                const along = dot3(cross3(outwardDir, frame.surfaceUp), sample.tangent);
                emitCaps(rings[0], rings[rings.length - 1], along > 0);
            }
        }
    }

    return {
        positions: new Float32Array(positions),
        normals: new Float32Array(normals),
        uvs: new Float32Array(uvs),
        indices: new Uint32Array(indices),
        hulls,
    };
}

interface Pose extends RoadBarrierPlacement {
    readonly tangent: Vec3;
    readonly left: Vec3;
}

function signedRadius(road: BarrierRoadLike, s: number): number {
    const probe = Math.min(2, road.length * 0.25);
    if (!(probe > 1e-6)) return Infinity;
    const s0 = road.closed ? s - probe : Math.max(0, s - probe);
    const s1 = road.closed ? s + probe : Math.min(road.length, s + probe);
    const span = road.closed ? probe * 2 : s1 - s0;
    if (!(span > 1e-4)) return Infinity;
    const a = sampleAt(road, s0), b = sampleAt(road, s1);
    const cross = a.tangent[0] * b.tangent[2] - a.tangent[2] * b.tangent[0];
    const dot = a.tangent[0] * b.tangent[0] + a.tangent[2] * b.tangent[2];
    const angle = Math.atan2(-cross, dot);
    if (Math.abs(angle) < 1e-6) return Infinity;
    return span / angle;
}

function boxArc(road: BarrierRoadLike, s: number, side: BarrierSide, outward: number, halfLen: number, halfLat: number): number {
    const radius = signedRadius(road, s);
    if (!Number.isFinite(radius)) return halfLen * 2;
    const sample = sampleAt(road, s);
    const frame = crossSection(road, sample);
    const sign = side === "left" ? 1 : -1;
    // Horizontal offset of the box center. Positive is road-left, toward a positive radius.
    const lat = sign * (frame.half + outward * frame.cos);
    const path = radius - lat;
    const inner = Math.abs(path) - halfLat * frame.cos;
    if (!(inner > halfLen)) return Infinity;
    return Math.abs(radius) * 2 * Math.atan(halfLen / inner);
}

function pitchAt(road: BarrierRoadLike, s: number, side: BarrierSide, moduleLength: number, spacing: number, outward: number, halfLen: number, halfLat: number): number {
    let pitch = moduleLength + spacing;
    for (const probe of [s - moduleLength * 0.5, s, s + moduleLength * 0.5]) {
        const arc = boxArc(road, road.closed ? mod(probe, road.length) : clamp(probe, 0, road.length), side, outward, halfLen, halfLat);
        if (!Number.isFinite(arc)) return Infinity;
        pitch = Math.max(pitch, arc + spacing);
    }
    return pitch;
}

function footprint(pose: Pose, halfLen: number, halfLat: number): Vec2[] {
    const tx = pose.tangent[0], tz = pose.tangent[2], tl = Math.hypot(tx, tz) || 1;
    const lx = pose.left[0], lz = pose.left[2], ll = Math.hypot(lx, lz) || 1;
    const corners: Vec2[] = [];
    for (const [fx, fz] of [[-1, -1], [1, -1], [1, 1], [-1, 1]] as const) {
        corners.push([
            pose.position[0] + (tx / tl) * halfLen * fz + (lx / ll) * halfLat * fx,
            pose.position[2] + (tz / tl) * halfLen * fz + (lz / ll) * halfLat * fx,
        ]);
    }
    return corners;
}

function separated(a: readonly Vec2[], b: readonly Vec2[], axis: Vec2): boolean {
    const l = Math.hypot(axis[0], axis[1]);
    if (!(l > 0)) return false;
    const nx = axis[0] / l, nz = axis[1] / l;
    let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    for (const p of a) {
        const d = p[0] * nx + p[1] * nz;
        a0 = Math.min(a0, d);
        a1 = Math.max(a1, d);
    }
    for (const p of b) {
        const d = p[0] * nx + p[1] * nz;
        b0 = Math.min(b0, d);
        b1 = Math.max(b1, d);
    }
    // Touching counts as clear. A tenth of a millimeter of penetration does not.
    return a1 <= b0 + 1e-4 || b1 <= a0 + 1e-4;
}

function footprintsOverlap(a: readonly Vec2[], b: readonly Vec2[]): boolean {
    for (const poly of [a, b]) {
        for (let i = 0; i < poly.length; i++) {
            const p = poly[i], q = poly[(i + 1) % poly.length];
            if (separated(a, b, [p[1] - q[1], q[0] - p[0]])) return false;
        }
    }
    return true;
}

function intervalHitsGap(from: number, to: number, gaps: readonly [number, number][], length: number, closed: boolean): boolean {
    const parts: [number, number][] = [];
    if (!closed) parts.push([from, to]);
    else {
        let a = from, b = to;
        const shift = Math.floor(a / length) * length;
        a -= shift;
        b -= shift;
        if (a < 0) {
            a += length;
            b += length;
        }
        if (b <= length) parts.push([a, b]);
        else {
            parts.push([a, length]);
            parts.push([0, b - length]);
        }
    }
    for (const [a, b] of parts) {
        for (const [g0, g1] of gaps) {
            if (Math.min(b, g1) - Math.max(a, g0) > 1e-4) return true;
        }
    }
    return false;
}

function moduleFrame(road: BarrierRoadLike, s: number, side: BarrierSide, outward: number, halfUp: number): { position: Vec3; left: Vec3; up: Vec3; forward: Vec3 } {
    const sample = sampleAt(road, s);
    const frame = crossSection(road, sample);
    const sign = side === "left" ? 1 : -1;
    const edgeDist = sign * (frame.half / frame.cos);
    const edge = add3(sample.pos, frame.surfaceLeft, edgeDist);
    const ds = Math.min(0.5, road.length * 0.25);
    const ahead = sidePoint(road, sampleAt(road, s + ds), side, 0, 0);
    const behind = sidePoint(road, sampleAt(road, s - ds), side, 0, 0);
    const forward = normalize3([ahead[0] - behind[0], ahead[1] - behind[1], ahead[2] - behind[2]]);
    let left = cross3(frame.surfaceUp, forward);
    if (!(norm3(left) > 1e-8)) left = [...frame.surfaceLeft];
    const up = normalize3(cross3(forward, left));
    left = normalize3(cross3(up, forward));
    const position = add3(add3(edge, left, sign * outward), up, halfUp);
    return { position, left, up, forward };
}

function posesOverlap(a: Pose, b: Pose, halfLen: number, halfLat: number): boolean {
    return footprintsOverlap(footprint(a, halfLen, halfLat), footprint(b, halfLen, halfLat));
}

function pruneOverlaps(poses: Pose[], halfLen: number, halfLat: number, halfUp: number, cell: number): Pose[] {
    const grid = new Map<string, number[]>();
    const kept: Pose[] = [];
    const key = (ix: number, iz: number) => ix + ":" + iz;
    for (const pose of poses) {
        const ix = Math.floor(pose.position[0] / cell);
        const iz = Math.floor(pose.position[2] / cell);
        let hit = false;
        for (let dx = -1; dx <= 1 && !hit; dx++) {
            for (let dz = -1; dz <= 1 && !hit; dz++) {
                const bucket = grid.get(key(ix + dx, iz + dz));
                if (!bucket) continue;
                for (const index of bucket) {
                    if (
                        Math.abs(kept[index].position[1] - pose.position[1]) < 2 * halfUp &&
                        posesOverlap(kept[index], pose, halfLen, halfLat)
                    ) {
                        hit = true;
                        break;
                    }
                }
            }
        }
        if (hit) continue;
        const id = kept.length;
        kept.push(pose);
        const bucket = grid.get(key(ix, iz));
        if (bucket) bucket.push(id);
        else grid.set(key(ix, iz), [id]);
    }
    return kept;
}

export function placeRoadBarriers(road: BarrierRoadLike, options: PlaceRoadBarriersOptions): RoadBarrierPlacement[] {
    requireRoad(road);
    const sides = sidesOf(options.side);
    const moduleLength = options.length;
    const extents = options.boxHalfExtents;
    if (!extents || extents.length < 3) throw new RangeError("boxHalfExtents must be [x, y, z]");
    const [halfLat, halfUp, halfLen] = extents;
    const spacing = options.spacing ?? 0;
    requireFinite("barrier", moduleLength, halfLat, halfUp, halfLen, spacing);
    if (!(moduleLength > 0) || !(halfLat > 0) || !(halfUp > 0) || !(halfLen > 0) || spacing < 0)
        throw new RangeError("barrier length and half extents must be positive");
    if (halfLen * 2 > moduleLength + 1e-6)
        throw new RangeError("collision length exceeds the module length");
    const outward = options.outward ?? halfLat;
    requireFinite("outward", outward);
    const closed = !!road.closed;
    const poses: Pose[] = [];
    const hop = Math.min(Math.max(moduleLength * 0.25, 0.25), 1);

    for (const side of sides) {
        const gaps = combinedGaps(road, options.gaps, options.junctions, side);
        let start = 0;
        let guard = 0;
        const limit = Math.ceil(road.length / hop) + 16;
        let firstOnSide: Pose | undefined;
        while (start < road.length - 1e-6 && guard++ < limit) {
            const blocked = gaps.find(([from, to]) => start >= from - 1e-6 && start < to - 1e-6);
            if (blocked) {
                if (blocked[1] <= start) break;
                start = blocked[1];
                continue;
            }
            let pitch = pitchAt(road, start + moduleLength * 0.5, side, moduleLength, spacing, outward, halfLen, halfLat);
            if (!Number.isFinite(pitch)) {
                start += hop;
                continue;
            }
            pitch = pitchAt(road, start + pitch * 0.5, side, moduleLength, spacing, outward, halfLen, halfLat);
            if (!Number.isFinite(pitch)) {
                start += hop;
                continue;
            }
            let extra = 0;
            let accepted: Pose | undefined;
            for (let attempt = 0; attempt < 16; attempt++) {
                const used = pitch + extra;
                const center = start + used * 0.5;
                const end = start + used;
                if (end > road.length + 1e-6) break;
                const occupiedFrom = center - moduleLength * 0.5;
                const occupiedTo = center + moduleLength * 0.5;
                if (intervalHitsGap(occupiedFrom, occupiedTo, gaps, road.length, closed)) break;
                const frame = moduleFrame(road, closed ? mod(center, road.length) : center, side, outward, halfUp);
                const pose: Pose = {
                    position: frame.position,
                    quaternion: quatFromBasis(frame.left, frame.up, frame.forward),
                    length: moduleLength,
                    boxHalfExtents: [halfLat, halfUp, halfLen],
                    side,
                    s: closed ? mod(center, road.length) : center,
                    tangent: frame.forward,
                    left: frame.left,
                };
                const previous = poses.length && poses[poses.length - 1].side === side ? poses[poses.length - 1] : undefined;
                if (previous && posesOverlap(previous, pose, halfLen, halfLat)) {
                    extra += moduleLength * 0.05;
                    continue;
                }
                if (closed && firstOnSide && posesOverlap(firstOnSide, pose, halfLen, halfLat)) {
                    break;
                }
                accepted = pose;
                pitch = used;
                break;
            }
            if (!accepted) {
                const ahead = gaps.find(([from]) => from > start + 1e-6);
                start = ahead ? ahead[0] : start + moduleLength;
                continue;
            }
            if (!firstOnSide) firstOnSide = accepted;
            poses.push(accepted);
            start += pitch;
        }
    }

    const cell = Math.max(moduleLength + halfLat * 2, 1);
    return pruneOverlaps(poses, halfLen, halfLat, halfUp, cell).map(({ tangent: _tangent, left: _left, ...placement }) => placement);
}

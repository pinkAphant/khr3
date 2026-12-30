import type { Heightfield } from "./index.js";
import {
    createMulberry32,
    createPerlin2d,
    deriveSeed,
    pointToPolygonSignedDist2,
    segmentsIntersect2,
    type Vec2,
    type Vec3,
} from "./math.js";
import { terrainSurface, validDimensions, type RoadLike } from "./surface.js";

export interface RiverSection {
    /** Arc length in meters from the river source. */
    readonly s: number;
    /** Centerline water surface point [x, waterY, z] in meters. */
    readonly pos: readonly [number, number, number];
    /** Unit horizontal downstream flow direction [tx, 0, tz]. */
    readonly tangent: readonly [number, number, number];
    /** Unit horizontal vector pointing toward the left bank looking downstream (+X when flowing +Z). */
    readonly left: readonly [number, number, number];
    /** Signed longitudinal water surface slope d(waterY)/ds (<= 0 downstream). */
    readonly grade: number;
    /** Always 0 for level water cross-sections (compatible with RoadSectionLike). */
    readonly bank: 0;
    /** Water surface half-width in meters at station s. */
    readonly halfWidth: number;
    /** Target channel thalweg depth in meters below waterY at station s. */
    readonly bedDepth: number;
    /** Ordered [rightBank, leftBank] water-edge XYZ tuples looking downstream. */
    readonly edges: readonly [readonly [number, number, number], readonly [number, number, number]];
}

export interface RiverWaterSample {
    /** Water surface elevation in meters. */
    readonly waterY: number;
    /** Underlying terrain bed elevation in meters. */
    readonly bedY: number;
    /** Positive water column thickness (waterY - bedY) in meters. */
    readonly depth: number;
    /** Unit downstream flow vector [fx, fy, fz]. */
    readonly flow: readonly [number, number, number];
    /** Longitudinal station along the river in meters. */
    readonly s: number;
    /** Signed lateral offset from centerline in meters (+left, -right). */
    readonly lateral: number;
}

export interface RiverMesh {
    /** World-space XYZ water surface vertices (2 per sample). */
    readonly positions: Float32Array;
    /** Counter-clockwise +Y upward triangle indices. */
    readonly indices: Uint32Array;
    /** [uAcross (0..1 right-to-left), vAlongMeters (station s)] per vertex. */
    readonly uvs: Float32Array;
    /** Per-vertex unit 3D downstream flow vector [fx, fy, fz]. */
    readonly flow: Float32Array;
}

export interface River {
    readonly length: number;
    readonly samples: readonly RiverSection[];
    readonly mesh: RiverMesh;
    at(s: number): RiverSection;
    closestPoint(x: number, z: number): RiverSection;
    contains(x: number, z: number): boolean;
    distanceToEdge(x: number, z: number): number;
    intersects(polygon: readonly (readonly [number, number])[], setback?: number): boolean;
    /** Returns water column data when (x, z) lies inside the wet river surface, or null on dry land. */
    waterAt(x: number, z: number): RiverWaterSample | null;
    /** Submerged depth in meters at 3D world point (x, y, z); 0 when above water or outside the river. */
    submersionAt(x: number, y: number, z: number): number;
}

export interface RiverProfileOptions {
    /** Sample spacing along the river centerline in meters (default `Math.max(0.5, terrain.spacing)`). */
    step?: number;
    /** Water surface half-width at the source in meters (default `2.5`). */
    initialHalfWidth?: number;
    /** Half-width growth in meters per meter downstream (default `0.012`). */
    wideningRate?: number;
    /** Maximum water surface half-width in meters (default `14`). */
    maxHalfWidth?: number;
    /** Channel bed depth below water surface at the source in meters (default `1.2`). */
    initialDepth?: number;
    /** Bed depth growth in meters per meter downstream (default `0.004`). */
    depthGrowthRate?: number;
    /** Maximum channel bed depth in meters (default `4.5`). */
    maxDepth?: number;
    /** Vertical recess of the water surface below natural bank terrain in meters (default `0.35`). */
    freeboard?: number;
    /** Optional lower bound on water surface elevation (e.g. ocean level). */
    seaLevel?: number;
    /** Optional roads that cross overhead as bridges/culverts; caps `waterY <= roadDeckY - underpassClearance` at crossings. */
    overpasses?: readonly RoadLike[];
    /** Minimum vertical clearance in meters between `waterY` and any overhead `overpasses` road deck (default `1.5`). */
    underpassClearance?: number;
}

export interface TraceRiverOptions extends RiverProfileOptions {
    /** Deterministic seed used for spring selection and lateral meander (default `1`). */
    seed?: number;
    /** Optional starting [x, z] spring coordinate inside the heightfield. */
    source?: readonly [number, number];
    /** Lateral meander strength in [0, 1] (default `0.25`). */
    meander?: number;
    /** Maximum river trace arc length in meters. */
    maxLength?: number;
}

export interface RiverCarveOptions {
    /** Minimum dry riverbank transition width in meters outside the waterline (default `6`). */
    bankWidth?: number;
    /** Maximum dry riverbank cut slope rise/run (default `0.55`; `0` disables dynamic slope run). */
    maxBankSlope?: number;
    /** Extra wet submergence margin at the shoreline so cell diagonals stay strictly underwater (default `0.08`). */
    shoreSubmergence?: number;
    /** Pad wet channel across one grid-cell diagonal `spacing * sqrt(2)` so straddling triangles never poke dry through water (default `true`). */
    padCellDiagonal?: boolean;
}

const coordinate = (origin: number, step: number, i: number) => Math.fround(origin + i * step);
const quinticSmoothstep = (t: number): number => t * t * t * (t * (t * 6 - 15) + 10);
const clamp = (v: number, lo: number, hi: number): number => (v < lo ? lo : v > hi ? hi : v);

function tileBounds(m: Heightfield) {
    if (!validDimensions(m.columns, m.rows) || m.heights.length !== m.columns * m.rows) {
        throw new RangeError("Invalid terrain dimensions");
    }
    const minX = Math.fround(m.originX);
    const minZ = Math.fround(m.originZ);
    const maxX = coordinate(m.originX, m.spacing, m.columns - 1);
    const maxZ = coordinate(m.originZ, m.spacing, m.rows - 1);
    if (!(maxX > minX) || !(maxZ > minZ) || ![minX, minZ, maxX, maxZ].every(Number.isFinite)) {
        throw new RangeError("Terrain grid collapses or overflows in Float32");
    }
    return { minX, minZ, maxX, maxZ, width: maxX - minX, depth: maxZ - minZ };
}

function safeHeight(m: Heightfield, bounds: ReturnType<typeof tileBounds>, x: number, z: number): number {
    const cx = clamp(x, bounds.minX, bounds.maxX);
    const cz = clamp(z, bounds.minZ, bounds.maxZ);
    return terrainSurface(m, cx, cz).height;
}

function smoothedDownhillDir(
    m: Heightfield,
    bounds: ReturnType<typeof tileBounds>,
    x: number,
    z: number,
    probe: number,
): Vec2 {
    let gx = 0;
    let gz = 0;
    for (const scale of [1, 2.2]) {
        const h = probe * scale;
        const hx1 = safeHeight(m, bounds, x + h, z);
        const hx0 = safeHeight(m, bounds, x - h, z);
        const hz1 = safeHeight(m, bounds, x, z + h);
        const hz0 = safeHeight(m, bounds, x, z - h);
        const dx = Math.min(bounds.maxX, x + h) - Math.max(bounds.minX, x - h);
        const dz = Math.min(bounds.maxZ, z + h) - Math.max(bounds.minZ, z - h);
        if (dx > 1e-6) gx += (hx1 - hx0) / dx;
        if (dz > 1e-6) gz += (hz1 - hz0) / dz;
    }
    // Downhill is -grad(h)
    return [-gx * 0.5, -gz * 0.5];
}

/** Cuts every closed loop out of a path where it crosses its own earlier course (a meander cutoff). */
function cutLoops2(pts: readonly Vec2[]): Vec2[] {
    const out: Vec2[] = [pts[0]!];
    for (let i = 1; i < pts.length; i++) {
        const c = out[out.length - 1]!, d = pts[i]!;
        const sx = d[0] - c[0], sz = d[1] - c[1];
        for (let k = 0; k + 2 < out.length; k++) {
            const a = out[k]!, b = out[k + 1]!;
            const rx = b[0] - a[0], rz = b[1] - a[1];
            const det = rx * sz - rz * sx;
            if (Math.abs(det) < 1e-12) continue;
            const t = ((c[0] - a[0]) * sz - (c[1] - a[1]) * sx) / det;
            const u = ((c[0] - a[0]) * rz - (c[1] - a[1]) * rx) / det;
            if (t < 0 || t > 1 || u < 0 || u > 1) continue;
            // The earliest crossing along the old course removes the whole loop.
            out.length = k + 1;
            out.push([a[0] + rx * t, a[1] + rz * t]);
            break;
        }
        out.push([d[0], d[1]]);
    }
    return out;
}

function smoothPolyline2(pts: readonly Vec2[], passes: number): Vec2[] {
    let cur = pts.map(([x, z]): Vec2 => [x, z]);
    for (let p = 0; p < passes; p++) {
        if (cur.length <= 2) break;
        const next: Vec2[] = [cur[0]!];
        for (let i = 1; i < cur.length - 1; i++) {
            const a = cur[i - 1]!, b = cur[i]!, c = cur[i + 1]!;
            next.push([0.25 * a[0] + 0.5 * b[0] + 0.25 * c[0], 0.25 * a[1] + 0.5 * b[1] + 0.25 * c[1]]);
        }
        next.push(cur[cur.length - 1]!);
        cur = next;
    }
    return cur;
}

function catmull2(p0: Vec2, p1: Vec2, p2: Vec2, p3: Vec2, t: number): Vec2 {
    const d = (a: Vec2, b: Vec2) => Math.max(1e-5, Math.sqrt(Math.hypot(b[0] - a[0], b[1] - a[1])));
    const t0 = 0;
    const t1 = t0 + d(p0, p1);
    const t2 = t1 + d(p1, p2);
    const t3 = t2 + d(p2, p3);
    const u = t1 + (t2 - t1) * t;
    const mix = (a: Vec2, b: Vec2, ta: number, tb: number): Vec2 => {
        const w = (u - ta) / (tb - ta);
        return [a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w];
    };
    const a1 = mix(p0, p1, t0, t1);
    const a2 = mix(p1, p2, t1, t2);
    const a3 = mix(p2, p3, t2, t3);
    const b1 = mix(a1, a2, t0, t2);
    const b2 = mix(a2, a3, t1, t3);
    return mix(b1, b2, t1, t2);
}

function resamplePolyline2(pts: readonly Vec2[], step: number): { points: Vec2[]; stations: number[] } {
    const out: Vec2[] = [pts[0]!];
    const stations: number[] = [0];
    let acc = 0;
    let carry = 0;
    for (let i = 1; i < pts.length; i++) {
        let ax = pts[i - 1]![0], az = pts[i - 1]![1];
        const bx = pts[i]![0], bz = pts[i]![1];
        let segLen = Math.hypot(bx - ax, bz - az);
        if (segLen <= 1e-7) continue;
        while (carry + segLen >= step) {
            const need = step - carry;
            const t = need / segLen;
            ax = ax + (bx - ax) * t;
            az = az + (bz - az) * t;
            acc += step;
            out.push([ax, az]);
            stations.push(acc);
            segLen = Math.hypot(bx - ax, bz - az);
            carry = 0;
        }
        carry += segLen;
    }
    const last = pts[pts.length - 1]!;
    const prev = out[out.length - 1]!;
    const tail = Math.hypot(last[0] - prev[0], last[1] - prev[1]);
    if (tail > 1e-4) {
        acc += tail;
        out.push([last[0], last[1]]);
        stations.push(acc);
    } else if (out.length === 1) {
        throw new RangeError("River path has zero horizontal length");
    }
    return { points: out, stations };
}

function buildRiverFromPlan(
    m: Heightfield,
    bounds: ReturnType<typeof tileBounds>,
    rawPoints: readonly Vec2[],
    options: RiverProfileOptions,
): River {
    const step = options.step ?? Math.max(0.5, m.spacing);
    const initialHalfWidth = options.initialHalfWidth ?? 2.5;
    const wideningRate = options.wideningRate ?? 0.012;
    const maxHalfWidth = options.maxHalfWidth ?? 14;
    const initialDepth = options.initialDepth ?? 1.2;
    const depthGrowthRate = options.depthGrowthRate ?? 0.004;
    const maxDepth = options.maxDepth ?? 4.5;
    const freeboard = options.freeboard ?? 0.35;
    const seaLevel = options.seaLevel;
    const overpasses = options.overpasses ?? [];
    const underpassClearance = options.underpassClearance ?? 1.5;

    if (
        !(step > 0) || !Number.isFinite(step) ||
        !(initialHalfWidth > 0) || !Number.isFinite(initialHalfWidth) ||
        wideningRate < 0 || !Number.isFinite(wideningRate) ||
        !(maxHalfWidth >= initialHalfWidth) || !Number.isFinite(maxHalfWidth) ||
        !(initialDepth > 0) || !Number.isFinite(initialDepth) ||
        depthGrowthRate < 0 || !Number.isFinite(depthGrowthRate) ||
        !(maxDepth >= initialDepth) || !Number.isFinite(maxDepth) ||
        freeboard < 0 || !Number.isFinite(freeboard) ||
        !Number.isFinite(underpassClearance) || underpassClearance < 0 ||
        (seaLevel !== undefined && !Number.isFinite(seaLevel))
    ) {
        throw new RangeError("Invalid river profile options");
    }

    const { points, stations } = resamplePolyline2(rawPoints, step);
    const n = points.length;
    const tangents: Vec2[] = [];
    for (let i = 0; i < n; i++) {
        const a = points[Math.max(0, i - 1)]!;
        const b = points[Math.min(n - 1, i + 1)]!;
        const dx = b[0] - a[0], dz = b[1] - a[1];
        const len = Math.hypot(dx, dz) || 1;
        tangents.push([dx / len, dz / len]);
    }

    // Compute raw bank-recessed water surface elevation and enforce monotonic downhill profile.
    const rawCap = new Float64Array(n);
    const waterYs = new Float64Array(n);
    for (let i = 0; i < n; i++) {
        const s = stations[i]!;
        const hw = Math.min(maxHalfWidth, initialHalfWidth + wideningRate * s);
        const [x, z] = points[i]!;
        const [tx, tz] = tangents[i]!;
        const lx = tz, lz = -tx;
        const yc = safeHeight(m, bounds, x, z);
        const yl = safeHeight(m, bounds, x + lx * hw, z + lz * hw);
        const yr = safeHeight(m, bounds, x - lx * hw, z - lz * hw);
        let wy = Math.min(yc, yl, yr) - freeboard;
        for (const road of overpasses) {
            const rSec = road.closestPoint(x, z);
            const rDist = Math.hypot(x - rSec.pos[0], z - rSec.pos[2]);
            if (rDist <= rSec.halfWidth + hw) {
                const bank = rSec.bank ?? 0;
                const lowEdgeDrop = rSec.halfWidth * Math.abs(Math.tan(bank));
                wy = Math.min(wy, rSec.pos[1] - lowEdgeDrop - underpassClearance);
            }
        }
        if (seaLevel !== undefined) wy = Math.max(seaLevel, wy);
        rawCap[i] = wy;
        waterYs[i] = wy;
    }

    // Smooth minor bank bumps while staying recessed below natural banks and strictly non-increasing downstream.
    for (let pass = 0; pass < 3; pass++) {
        for (let i = 1; i < n - 1; i++) {
            const avg = 0.25 * waterYs[i - 1]! + 0.5 * waterYs[i]! + 0.25 * waterYs[i + 1]!;
            waterYs[i] = Math.min(rawCap[i]!, avg);
        }
    }
    for (let i = 1; i < n; i++) {
        if (waterYs[i]! > waterYs[i - 1]!) {
            waterYs[i] = waterYs[i - 1]!;
        }
        if (seaLevel !== undefined && waterYs[i]! < seaLevel) {
            waterYs[i] = seaLevel;
        }
    }

    const samples: RiverSection[] = [];
    for (let i = 0; i < n; i++) {
        const s = stations[i]!;
        const [x, z] = points[i]!;
        const [tx, tz] = tangents[i]!;
        const lx = tz, lz = -tx;
        const wy = waterYs[i]!;
        const halfWidth = Math.min(maxHalfWidth, initialHalfWidth + wideningRate * s);
        const bedDepth = Math.min(maxDepth, initialDepth + depthGrowthRate * s);
        const i0 = Math.max(0, i - 1);
        const i1 = Math.min(n - 1, i + 1);
        const ds = stations[i1]! - stations[i0]!;
        const grade = ds > 1e-6 ? (waterYs[i1]! - waterYs[i0]!) / ds : 0;
        const rightEdge: [number, number, number] = [x - lx * halfWidth, wy, z - lz * halfWidth];
        const leftEdge: [number, number, number] = [x + lx * halfWidth, wy, z + lz * halfWidth];
        samples.push({
            s,
            pos: [x, wy, z],
            tangent: [tx, 0, tz],
            left: [lx, 0, lz],
            grade,
            bank: 0,
            halfWidth,
            bedDepth,
            edges: [rightEdge, leftEdge],
        });
    }

    const totalLength = stations[n - 1]!;

    // Build +Y counter-clockwise water surface mesh strip.
    const positions = new Float32Array(n * 2 * 3);
    const uvs = new Float32Array(n * 2 * 2);
    const flow = new Float32Array(n * 2 * 3);
    const indices = new Uint32Array((n - 1) * 6);

    for (let i = 0; i < n; i++) {
        const sec = samples[i]!;
        const [rEdge, lEdge] = sec.edges;
        const baseV = i * 2;
        positions.set(rEdge, baseV * 3);
        positions.set(lEdge, (baseV + 1) * 3);
        uvs[baseV * 2] = 0;
        uvs[baseV * 2 + 1] = sec.s;
        uvs[(baseV + 1) * 2] = 1;
        uvs[(baseV + 1) * 2 + 1] = sec.s;

        const fy = sec.grade;
        const fn = Math.hypot(sec.tangent[0], fy, sec.tangent[2]) || 1;
        const fVec: Vec3 = [sec.tangent[0] / fn, fy / fn, sec.tangent[2] / fn];
        flow.set(fVec, baseV * 3);
        flow.set(fVec, (baseV + 1) * 3);

        if (i < n - 1) {
            // r0 (0), l0 (1), r1 (2), l1 (3). Facing +Z: r=(-X), l=(+X).
            // (r0, r1, l1) -> (b-a)=(0,0,+ds), (c-a)=(+W,0,+ds) -> (b-a)x(c-a) = (0, +ds*W, 0) (+Y up!).
            // (r0, l1, l0) -> (b-a)=(+W,0,+ds), (c-a)=(+W,0,0) -> (b-a)x(c-a) = (0, +ds*W, 0) (+Y up!).
            const r0 = baseV;
            const l0 = baseV + 1;
            const r1 = baseV + 2;
            const l1 = baseV + 3;
            const fOff = i * 6;
            indices[fOff] = r0;
            indices[fOff + 1] = r1;
            indices[fOff + 2] = l1;
            indices[fOff + 3] = r0;
            indices[fOff + 4] = l1;
            indices[fOff + 5] = l0;
        }
    }

    function at(rawS: number): RiverSection {
        if (!Number.isFinite(rawS)) throw new RangeError("Station s must be finite");
        const s = clamp(rawS, 0, totalLength);
        if (s <= 0) return samples[0]!;
        if (s >= totalLength) return samples[n - 1]!;
        let lo = 0, hi = n - 1;
        while (hi - lo > 1) {
            const mid = (lo + hi) >> 1;
            if (samples[mid]!.s <= s) lo = mid;
            else hi = mid;
        }
        const a = samples[lo]!, b = samples[hi]!;
        const span = b.s - a.s;
        const t = span > 1e-9 ? (s - a.s) / span : 0;
        const x = a.pos[0] + (b.pos[0] - a.pos[0]) * t;
        const y = a.pos[1] + (b.pos[1] - a.pos[1]) * t;
        const z = a.pos[2] + (b.pos[2] - a.pos[2]) * t;
        let tx = a.tangent[0] + (b.tangent[0] - a.tangent[0]) * t;
        let tz = a.tangent[2] + (b.tangent[2] - a.tangent[2]) * t;
        const tLen = Math.hypot(tx, tz) || 1;
        tx /= tLen;
        tz /= tLen;
        const lx = tz, lz = -tx;
        const halfWidth = a.halfWidth + (b.halfWidth - a.halfWidth) * t;
        const bedDepth = a.bedDepth + (b.bedDepth - a.bedDepth) * t;
        const grade = a.grade + (b.grade - a.grade) * t;
        return {
            s,
            pos: [x, y, z],
            tangent: [tx, 0, tz],
            left: [lx, 0, lz],
            grade,
            bank: 0,
            halfWidth,
            bedDepth,
            edges: [
                [x - lx * halfWidth, y, z - lz * halfWidth],
                [x + lx * halfWidth, y, z + lz * halfWidth],
            ],
        };
    }

    interface CenterlineLeaf {
        readonly x0: number;
        readonly x1: number;
        readonly z0: number;
        readonly z1: number;
        readonly ax: number;
        readonly az: number;
        readonly ux: number;
        readonly uz: number;
        readonly lenSq: number;
        readonly s0: number;
        readonly ds: number;
    }
    type CenterlineTree =
        | CenterlineLeaf
        | {
            readonly x0: number;
            readonly x1: number;
            readonly z0: number;
            readonly z1: number;
            readonly left: CenterlineTree;
            readonly right: CenterlineTree;
        };

    const segLeaves: CenterlineLeaf[] = [];
    for (let i = 1; i < n; i++) {
        const a = samples[i - 1]!, b = samples[i]!;
        const ax = a.pos[0], az = a.pos[2];
        const bx = b.pos[0], bz = b.pos[2];
        const ux = bx - ax, uz = bz - az;
        segLeaves.push({
            x0: Math.min(ax, bx),
            x1: Math.max(ax, bx),
            z0: Math.min(az, bz),
            z1: Math.max(az, bz),
            ax,
            az,
            ux,
            uz,
            lenSq: ux * ux + uz * uz,
            s0: a.s,
            ds: b.s - a.s,
        });
    }

    function buildCenterlineTree(lo: number, hi: number): CenterlineTree {
        if (hi - lo === 1) return segLeaves[lo]!;
        const mid = (lo + hi) >> 1;
        const left = buildCenterlineTree(lo, mid);
        const right = buildCenterlineTree(mid, hi);
        return {
            x0: Math.min(left.x0, right.x0),
            x1: Math.max(left.x1, right.x1),
            z0: Math.min(left.z0, right.z0),
            z1: Math.max(left.z1, right.z1),
            left,
            right,
        };
    }

    const centerlineTree = segLeaves.length > 0 ? buildCenterlineTree(0, segLeaves.length) : null;

    function boxLowerDistSq(node: CenterlineTree, x: number, z: number): number {
        const dx = x < node.x0 ? node.x0 - x : x > node.x1 ? x - node.x1 : 0;
        const dz = z < node.z0 ? node.z0 - z : z > node.z1 ? z - node.z1 : 0;
        return dx * dx + dz * dz;
    }

    function projectCenterline(x: number, z: number): { s: number; distSq: number } {
        if (!Number.isFinite(x) || !Number.isFinite(z)) {
            throw new RangeError("Coordinates must be finite");
        }
        if (!centerlineTree) return { s: 0, distSq: Infinity };
        let bestS = 0;
        let bestDistSq = Infinity;
        function search(node: CenterlineTree): void {
            if (boxLowerDistSq(node, x, z) > bestDistSq) return;
            if ("left" in node) {
                const dL = boxLowerDistSq(node.left, x, z);
                const dR = boxLowerDistSq(node.right, x, z);
                if (dL <= dR) {
                    search(node.left);
                    if (dR <= bestDistSq) search(node.right);
                } else {
                    search(node.right);
                    if (dL <= bestDistSq) search(node.left);
                }
                return;
            }
            const t = node.lenSq > 1e-12 ? clamp(((x - node.ax) * node.ux + (z - node.az) * node.uz) / node.lenSq, 0, 1) : 0;
            const px = node.ax + node.ux * t;
            const pz = node.az + node.uz * t;
            const dSq = (x - px) * (x - px) + (z - pz) * (z - pz);
            // Tie-break toward earlier station `<` identically to sequential scan
            if (dSq < bestDistSq || (dSq === bestDistSq && node.s0 + node.ds * t < bestS)) {
                bestDistSq = dSq;
                bestS = node.s0 + node.ds * t;
            }
        }
        search(centerlineTree);
        return { s: bestS, distSq: bestDistSq };
    }

    function closestPoint(x: number, z: number): RiverSection {
        return at(projectCenterline(x, z).s);
    }

    function distanceToEdge(x: number, z: number): number {
        const { s, distSq } = projectCenterline(x, z);
        const sec = at(s);
        return Math.sqrt(distSq) - sec.halfWidth;
    }

    function contains(x: number, z: number): boolean {
        return distanceToEdge(x, z) <= 1e-7;
    }

    function intersects(polygon: readonly (readonly [number, number])[], setback = 0): boolean {
        if (polygon.length < 3 || polygon.some(p => p.length !== 2 || !p.every(Number.isFinite))) {
            throw new RangeError("Invalid polygon");
        }
        if (!Number.isFinite(setback) || setback < 0) {
            throw new RangeError("Setback must be finite and nonnegative");
        }
        for (const [px, pz] of polygon) {
            if (distanceToEdge(px, pz) <= setback + 1e-7) return true;
        }
        for (const sec of samples) {
            const margin = sec.halfWidth + setback;
            if (pointToPolygonSignedDist2(sec.pos[0], sec.pos[2], polygon) <= margin + 1e-7) {
                return true;
            }
        }
        for (let i = 1; i < n; i++) {
            const a: Vec2 = [samples[i - 1]!.pos[0], samples[i - 1]!.pos[2]];
            const b: Vec2 = [samples[i]!.pos[0], samples[i]!.pos[2]];
            for (let j = 0; j < polygon.length; j++) {
                const c: Vec2 = [polygon[j]![0], polygon[j]![1]];
                const d: Vec2 = [polygon[(j + 1) % polygon.length]![0], polygon[(j + 1) % polygon.length]![1]];
                if (segmentsIntersect2(a, b, c, d)) return true;
            }
        }
        return false;
    }

    function waterAt(x: number, z: number): RiverWaterSample | null {
        const { s, distSq } = projectCenterline(x, z);
        const sec = at(s);
        const dist = Math.sqrt(distSq);
        if (dist > sec.halfWidth + 1e-7) return null;
        if (x < bounds.minX || x > bounds.maxX || z < bounds.minZ || z > bounds.maxZ) return null;
        const dx = x - sec.pos[0], dz = z - sec.pos[2];
        const along = dx * sec.tangent[0] + dz * sec.tangent[2];
        if ((s <= 1e-7 && along < -1e-7) || (s >= totalLength - 1e-7 && along > 1e-7)) return null;
        const lateral = dx * sec.left[0] + dz * sec.left[2];
        const bedY = terrainSurface(m, x, z).height;
        const fy = sec.grade;
        const fn = Math.hypot(sec.tangent[0], fy, sec.tangent[2]) || 1;
        return {
            waterY: sec.pos[1],
            bedY,
            depth: Math.max(0, sec.pos[1] - bedY),
            flow: [sec.tangent[0] / fn, fy / fn, sec.tangent[2] / fn],
            s,
            lateral,
        };
    }

    function submersionAt(x: number, y: number, z: number): number {
        if (!Number.isFinite(y)) throw new RangeError("Elevation y must be finite");
        const hit = waterAt(x, z);
        return hit ? Math.max(0, hit.waterY - y) : 0;
    }

    return {
        length: totalLength,
        samples,
        mesh: { positions, indices, uvs, flow },
        at,
        closestPoint,
        contains,
        distanceToEdge,
        intersects,
        waterAt,
        submersionAt,
    };
}

/**
 * Build a hydrological river along explicit XZ (or XYZ) control points using a centripetal
 * Catmull-Rom spline and strictly non-increasing downstream water elevation.
 */
export function riverFromPoints(
    terrain: Heightfield,
    controlPoints: readonly (readonly [number, number] | readonly [number, number, number])[],
    options: RiverProfileOptions = {},
): River {
    const bounds = tileBounds(terrain);
    if (controlPoints.length < 2) {
        throw new RangeError("riverFromPoints requires at least 2 control points");
    }
    const pts2: Vec2[] = controlPoints.map((p) => {
        if ((p.length !== 2 && p.length !== 3) || !p.every(Number.isFinite)) {
            throw new RangeError("Control points must be finite [x, z] or [x, y, z] tuples");
        }
        return [p[0], p.length === 3 ? p[2]! : p[1]];
    });

    const step = options.step ?? Math.max(0.5, terrain.spacing);
    const dense: Vec2[] = [pts2[0]!];
    for (let i = 0; i < pts2.length - 1; i++) {
        const p1 = pts2[i]!;
        const p2 = pts2[i + 1]!;
        const p0 = i > 0 ? pts2[i - 1]! : [2 * p1[0] - p2[0], 2 * p1[1] - p2[1]] as Vec2;
        const p3 = i + 2 < pts2.length ? pts2[i + 2]! : [2 * p2[0] - p1[0], 2 * p2[1] - p1[1]] as Vec2;
        const segDist = Math.hypot(p2[0] - p1[0], p2[1] - p1[1]);
        const divs = Math.max(2, Math.ceil(segDist / Math.max(0.25, step * 0.5)));
        for (let k = 1; k <= divs; k++) {
            dense.push(catmull2(p0, p1, p2, p3, k / divs));
        }
    }
    return buildRiverFromPlan(terrain, bounds, dense, options);
}

/**
 * Trace a hydrological river downhill from a high-elevation spring to the tile boundary or `seaLevel`.
 * Water surface elevation is guaranteed monotonically non-increasing downstream (`d(waterY)/ds <= 0`).
 */
export function traceRiver(terrain: Heightfield, options: TraceRiverOptions = {}): River {
    const bounds = tileBounds(terrain);
    const seed = options.seed ?? 1;
    const meander = options.meander ?? 0.25;
    if (!Number.isFinite(seed) || !Number.isFinite(meander) || meander < 0 || meander > 1) {
        throw new RangeError("Invalid river seed or meander option");
    }

    const step = options.step ?? Math.max(0.5, terrain.spacing);
    const maxLength = options.maxLength ?? 4 * Math.hypot(bounds.width, bounds.depth);
    if (!(step > 0) || !Number.isFinite(step) || !(maxLength > step) || !Number.isFinite(maxLength)) {
        throw new RangeError("Invalid river step or maxLength");
    }

    const margin = Math.min(
        Math.max(terrain.spacing * 2, (options.initialHalfWidth ?? 2.5) * 1.5),
        Math.min(bounds.width, bounds.depth) * 0.25,
    );

    let sx: number;
    let sz: number;
    if (options.source) {
        sx = options.source[0];
        sz = options.source[1];
        if (!Number.isFinite(sx) || !Number.isFinite(sz) ||
            sx < bounds.minX || sx > bounds.maxX || sz < bounds.minZ || sz > bounds.maxZ) {
            throw new RangeError("River source lies outside heightfield bounds");
        }
    } else {
        // Deterministically pick a high-elevation interior spring from seeded candidates.
        const rng = createMulberry32(deriveSeed(seed, "river-spring"));
        let bestY = -Infinity;
        sx = bounds.minX + bounds.width * 0.5;
        sz = bounds.minZ + bounds.depth * 0.5;
        const innerW = Math.max(0, bounds.width - 2 * margin);
        const innerD = Math.max(0, bounds.depth - 2 * margin);
        for (let k = 0; k < 48; k++) {
            const cx = bounds.minX + margin + rng() * innerW;
            const cz = bounds.minZ + margin + rng() * innerD;
            const cy = terrainSurface(terrain, cx, cz).height;
            if (cy > bestY) {
                bestY = cy;
                sx = cx;
                sz = cz;
            }
        }
    }

    const noise = createPerlin2d(deriveSeed(seed, "river-meander"));
    const probe = Math.max(terrain.spacing * 1.5, step);

    // Initial heading: steepest downhill direction, falling back to nearest tile boundary if flat.
    let [dx, dz] = smoothedDownhillDir(terrain, bounds, sx, sz, probe);
    let dLen = Math.hypot(dx, dz);
    if (dLen < 1e-5) {
        const toEdges: Vec2[] = [
            [-1, 0],
            [1, 0],
            [0, -1],
            [0, 1],
        ];
        const edgeDists = [
            sx - bounds.minX,
            bounds.maxX - sx,
            sz - bounds.minZ,
            bounds.maxZ - sz,
        ];
        let minIdx = 0;
        for (let i = 1; i < 4; i++) {
            if (edgeDists[i]! < edgeDists[minIdx]!) minIdx = i;
        }
        [dx, dz] = toEdges[minIdx]!;
    } else {
        dx /= dLen;
        dz /= dLen;
    }

    const rawPts: Vec2[] = [[sx, sz]];
    let x = sx;
    let z = sz;
    let traveled = 0;
    const maxSteps = Math.max(4, Math.ceil(maxLength / step));
    const minSelfDist = Math.max(step * 3, (options.initialHalfWidth ?? 2.5) * 2.5);
    const meanderScale = 1 / Math.max(24, Math.min(bounds.width, bounds.depth) * 0.35);

    for (let iter = 0; iter < maxSteps; iter++) {
        const [gx, gz] = smoothedDownhillDir(terrain, bounds, x, z, probe);
        const gMag = Math.hypot(gx, gz);
        let tx = dx * 0.76;
        let tz = dz * 0.76;
        if (gMag > 1e-6) {
            tx += (gx / gMag) * 0.42;
            tz += (gz / gMag) * 0.42;
        }
        // Perpendicular lateral meander wave
        const px = dz, pz = -dx;
        const wave = noise(x * meanderScale, z * meanderScale) * meander * 0.55;
        tx += px * wave;
        tz += pz * wave;

        // Self-repulsion so meanders never loop back onto earlier reaches
        for (let j = 0; j + 6 < rawPts.length; j++) {
            const ox = x - rawPts[j]![0], oz = z - rawPts[j]![1];
            const dist = Math.hypot(ox, oz);
            if (dist < minSelfDist && dist > 1e-6) {
                const push = ((minSelfDist - dist) / minSelfDist) * 0.9;
                tx += (ox / dist) * push;
                tz += (oz / dist) * push;
            }
        }

        const tLen = Math.hypot(tx, tz);
        if (tLen > 1e-6) {
            // Limit turn rate per step so wide rivers never fold inner bank edges
            const nx = tx / tLen, nz = tz / tLen;
            const maxTurn = Math.min(0.28, step / Math.max(8, (options.maxHalfWidth ?? 14) * 1.4));
            const curAng = Math.atan2(dz, dx);
            let diff = Math.atan2(nz, nx) - curAng;
            while (diff > Math.PI) diff -= Math.PI * 2;
            while (diff < -Math.PI) diff += Math.PI * 2;
            const nextAng = curAng + clamp(diff, -maxTurn, maxTurn);
            dx = Math.cos(nextAng);
            dz = Math.sin(nextAng);
        }

        const stepX = dx * step;
        const stepZ = dz * step;
        const nx = x + stepX;
        const nz = z + stepZ;
        if (nx <= bounds.minX || nx >= bounds.maxX || nz <= bounds.minZ || nz >= bounds.maxZ) {
            // Clip cleanly to the tile boundary using true [0, 1] step fraction
            let tClip = 1;
            if (stepX < 0) tClip = Math.min(tClip, (bounds.minX - x) / stepX);
            else if (stepX > 0) tClip = Math.min(tClip, (bounds.maxX - x) / stepX);
            if (stepZ < 0) tClip = Math.min(tClip, (bounds.minZ - z) / stepZ);
            else if (stepZ > 0) tClip = Math.min(tClip, (bounds.maxZ - z) / stepZ);
            if (tClip > 1e-3) {
                rawPts.push([
                    clamp(x + stepX * tClip, bounds.minX, bounds.maxX),
                    clamp(z + stepZ * tClip, bounds.minZ, bounds.maxZ),
                ]);
            }
            break;
        }

        x = nx;
        z = nz;
        traveled += step;
        rawPts.push([x, z]);

        if (options.seaLevel !== undefined && terrainSurface(terrain, x, z).height <= options.seaLevel) {
            break;
        }
    }

    if (rawPts.length < 2) {
        const fallbackX = clamp(sx + dx * Math.max(step, terrain.spacing), bounds.minX, bounds.maxX);
        const fallbackZ = clamp(sz + dz * Math.max(step, terrain.spacing), bounds.minZ, bounds.maxZ);
        rawPts.push([fallbackX, fallbackZ]);
    }

    // Smoothing can pull two close reaches across each other, so cut again afterwards.
    const smoothed = cutLoops2(smoothPolyline2(cutLoops2(rawPts), 3));
    return buildRiverFromPlan(terrain, bounds, smoothed, options);
}

/**
 * Carve a smooth parabolic river channel bed and C^2 quintic riverbanks into `terrain.heights` in place.
 * Pads the submerged margin across one grid-cell diagonal (`spacing * sqrt(2)`) so no straddling
 * terrain triangle ever pokes dry through the water surface mesh.
 * Returns the number of modified terrain vertices.
 */
export function carveRiverBed(
    terrain: Heightfield,
    river: River,
    options: RiverCarveOptions = {},
): number {
    tileBounds(terrain);
    const bankWidth = options.bankWidth ?? 6;
    const maxBankSlope = options.maxBankSlope ?? 0.55;
    const shoreSubmergence = options.shoreSubmergence ?? 0.08;
    const cellPad = options.padCellDiagonal === false ? 0 : terrain.spacing * Math.SQRT2;

    if (
        !Number.isFinite(bankWidth) || bankWidth < 0 ||
        !Number.isFinite(maxBankSlope) || maxBankSlope < 0 ||
        !Number.isFinite(shoreSubmergence) || shoreSubmergence < 0
    ) {
        throw new RangeError("Invalid river carving options");
    }

    let touched = 0;
    for (let row = 0; row < terrain.rows; row++) {
        const z = coordinate(terrain.originZ, terrain.spacing, row);
        for (let col = 0; col < terrain.columns; col++) {
            const x = coordinate(terrain.originX, terrain.spacing, col);
            const sec = river.closestPoint(x, z);
            const dx = x - sec.pos[0];
            const dz = z - sec.pos[2];
            let dist = Math.hypot(dx, dz);
            const along = dx * sec.tangent[0] + dz * sec.tangent[2];
            if ((sec.s <= 1e-7 && along < -1e-7) || (sec.s >= river.length - 1e-7 && along > 1e-7)) {
                const lateral = Math.abs(dx * sec.left[0] + dz * sec.left[2]);
                dist = Math.hypot(Math.abs(along), Math.max(0, lateral - sec.halfWidth)) + sec.halfWidth;
            }
            const wetEdge = sec.halfWidth + cellPad;
            const waterY = sec.pos[1];
            const shoreBedY = waterY - shoreSubmergence;

            const idx = row * terrain.columns + col;
            const curY = terrain.heights[idx]!;

            if (dist <= wetEdge) {
                const u = wetEdge > 1e-6 ? Math.min(1, dist / wetEdge) : 0;
                const targetBedY = waterY - shoreSubmergence - (sec.bedDepth - shoreSubmergence) * (1 - u * u);
                const carvedY = Math.min(curY, Math.min(shoreBedY, targetBedY));
                if (carvedY !== curY) {
                    terrain.heights[idx] = carvedY;
                    touched++;
                }
                continue;
            }

            // Dry bank cut: only cut terrain that sits above natural angle-of-repose rise from shoreline;
            // never raise floodplains into artificial levees.
            if (curY <= shoreBedY) continue;
            const dynamicRun = maxBankSlope > 0 ? bankWidth + (curY - shoreBedY) / maxBankSlope : bankWidth;
            if (dynamicRun <= 0 || dist >= wetEdge + dynamicRun) continue;
            const t = (dist - wetEdge) / dynamicRun;
            const blendedY = shoreBedY + (curY - shoreBedY) * quinticSmoothstep(t);
            if (blendedY < curY) {
                terrain.heights[idx] = blendedY;
                touched++;
            }
        }
    }
    return touched;
}

/** Trace a hydrological downhill river and carve its channel bed into `terrain.heights` in one step. */
export function carveRiver(
    terrain: Heightfield,
    options: TraceRiverOptions & RiverCarveOptions = {},
): River {
    const river = traceRiver(terrain, options);
    carveRiverBed(terrain, river, options);
    return river;
}

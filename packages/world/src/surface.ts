import { pointToPolygonSignedDist2, segmentsIntersect2, triangleNormal3, triangulatePolygon2, type Vec2, type Vec3 } from "./math.js";
import type { Heightfield } from "./index.js";

export interface TerrainConstraints {
    /** Angle from horizontal in radians. */
    maxSlope: number;
    /** Meters between the highest and lowest points under the footprint. */
    maxElevationDifference: number;
}

// Use the exact coordinates stored in the mesh, even when adjacent spans round differently.
const coordinate = (origin: number, step: number, i: number) => Math.fround(origin + i * step);

function locate(value: number, origin: number, step: number, count: number) {
    let lo = 0, hi = count - 1;
    while (hi - lo > 1) {
        const mid = Math.floor((lo + hi) / 2);
        if (coordinate(origin, step, mid) <= value) lo = mid;
        else hi = mid;
    }
    const start = coordinate(origin, step, lo), end = coordinate(origin, step, hi);
    if (!(end > start) || !Number.isFinite(end - start))
        throw new RangeError("Terrain grid collapses or overflows in Float32");
    return { index: lo, fraction: (value - start) / (end - start) };
}

function vertex(m: Heightfield, i: number): Vec3 {
    const y = m.heights[i];
    if (!Number.isFinite(y)) throw new RangeError("Invalid terrain elevation");
    return [coordinate(m.originX, m.spacing, i % m.columns), y,
        coordinate(m.originZ, m.spacing, Math.floor(i / m.columns))];
}

// Rapier splits each cell from (x+1,z) to (x,z+1), with +Y winding.
function cell(m: Heightfield, x: number, z: number) {
    const i = z * m.columns + x, j = i + m.columns;
    return [[i, j, i + 1], [i + 1, j, j + 1]];
}

function inside(m: Heightfield, x: number, z: number) {
    return x >= Math.fround(m.originX) && z >= Math.fround(m.originZ)
        && x <= coordinate(m.originX, m.spacing, m.columns - 1)
        && z <= coordinate(m.originZ, m.spacing, m.rows - 1);
}

/** Interpolate scalar data on the same diagonal and Float32 grid as terrainSurface. */
export function sampleField(m: Heightfield, data: ArrayLike<number>, x: number, z: number) {
    const { index: i, fraction: u } = locate(x, m.originX, m.spacing, m.columns);
    const { index: j, fraction: v } = locate(z, m.originZ, m.spacing, m.rows);
    const a = j * m.columns + i, b = a + m.columns;
    return u + v <= 1
        ? (1 - u - v) * data[a] + u * data[a + 1] + v * data[b]
        : (u + v - 1) * data[b + 1] + (1 - v) * data[a + 1] + (1 - u) * data[b];
}

/** Exact triangle hit on the indexed surface. */
export function terrainSurface(m: Heightfield, x: number, z: number) {
    if (!inside(m, x, z)) throw new RangeError("Outside heightfield");
    const u = locate(x, m.originX, m.spacing, m.columns);
    const v = locate(z, m.originZ, m.spacing, m.rows);
    const indices = cell(m, u.index, v.index)[u.fraction + v.fraction <= 1 ? 0 : 1];
    const [a, b, c] = indices.map(i => vertex(m, i));
    const normal = triangleNormal3(a, b, c);
    const y = a[1] - ((x - a[0]) * normal[0] + (z - a[2]) * normal[2]) / normal[1];
    return { height: y, normal };
}

export function terrainNormal(m: Heightfield, x: number, z: number) {
    return terrainSurface(m, x, z).normal;
}

export function validDimensions(columns: number, rows: number): boolean {
    return [columns, rows].every(n => Number.isSafeInteger(n) && n >= 2);
}

export function terrainMesh(m: Heightfield) {
    const count = m.columns * m.rows;
    if (!validDimensions(m.columns,m.rows) || m.heights.length !== count)
        throw new RangeError("Invalid terrain dimensions");
    for (const [origin, size] of [[m.originX,m.columns],[m.originZ,m.rows]]) {
        let previous = -Infinity;
        for (let i=0; i<size; i++) {
            const value = coordinate(origin, m.spacing, i);
            if (!Number.isFinite(value) || value <= previous)
                throw new RangeError("Terrain grid collapses or overflows in Float32");
            previous = value;
        }
    }
    const positions = new Float32Array(count * 3);
    const indices = new Uint32Array(6 * (m.columns - 1) * (m.rows - 1));
    // One normal per triangle. A shared corner can have several distinct contact normals.
    const faceNormals = new Float32Array(indices.length);
    let offset = 0;
    for (let i = 0; i < count; i++) {
        const p = vertex(m, i);
        positions.set(p, i * 3);
        const col = i % m.columns, row = Math.floor(i / m.columns);
        if (col === m.columns - 1 || row === m.rows - 1) continue;
        for (const face of cell(m, col, row)) {
            indices.set(face, offset);
            const [a, b, c] = face.map(k => vertex(m, k));
            const n = triangleNormal3(a, b, c);
            faceNormals.set(n, offset);
            offset += 3;
        }
    }
    return { positions, faceNormals, indices };
}

const side = (a: Vec2, b: Vec2, p: Vec2) =>
    (b[0]-a[0]) * (p[1]-a[1]) - (b[1]-a[1]) * (p[0]-a[0]);

// Clip in local meters to keep the numerical scale independent of world origin.
function clip(input: Vec2[], a: Vec2, b: Vec2) {
    const output: Vec2[] = [];
    let p = input.at(-1)!;
    for (const q of input) {
        const d = side(a, b, p), e = side(a, b, q);
        if (d * e < 0) {
            const t = d / (d - e);
            output.push([p[0] + (q[0]-p[0])*t, p[1] + (q[1]-p[1])*t]);
        }
        if (e <= 0) output.push(q);
        p = q;
    }
    return output;
}

export function canPlaceOnTerrain(m: Heightfield, footprint: readonly (readonly [number, number])[],
    { maxSlope, maxElevationDifference }: TerrainConstraints): boolean {
    const n = footprint.length;
    if (n < 3 || ![maxSlope,maxElevationDifference].every(Number.isFinite)
        || maxSlope < 0 || maxSlope > Math.PI / 2 || maxElevationDifference < 0
        || footprint.some(p => p.length !== 2 || !p.every(Number.isFinite)))
        throw new RangeError("Expected a simple XZ polygon, slope in [0, pi/2] and nonnegative height range");
    if (footprint.some(([x,z]) => !inside(m,x,z))) return false;
    const ox = Math.fround(m.originX), oz = Math.fround(m.originZ);
    const points = footprint.map(([x,z]): Vec2 => [x-ox,z-oz]);
    for (let i = 0; i < n; i++) {
        const a = points[i], b = points[(i+1)%n];
        if (a[0] === b[0] && a[1] === b[1]) throw new RangeError("Duplicate footprint vertex");
        for (let j = i+2; j < n; j++) {
            if (i === 0 && j === n-1) continue;
            if (segmentsIntersect2(a, b, points[j], points[(j+1)%n])) throw new RangeError("Self-crossing footprint");
        }
    }
    const ids: number[] = [];
    if (triangulatePolygon2(ids, points.flat(), n) !== n-2) throw new RangeError("Invalid footprint");
    let low = Infinity, high = -Infinity;
    for (let k = 0; k < ids.length; k += 3) {
        const tri = ids.slice(k,k+3).map(i => points[i]);
        const xs = tri.map(p=>p[0]), zs = tri.map(p=>p[1]);
        const column = (x: number) => locate(x+ox,m.originX,m.spacing,m.columns).index;
        const row = (z: number) => locate(z+oz,m.originZ,m.spacing,m.rows).index;
        const startX = column(Math.min(...xs)), endX = column(Math.max(...xs));
        const startZ = row(Math.min(...zs)), endZ = row(Math.max(...zs));
        for (let z = startZ; z <= endZ; z++)
            for (let x = startX; x <= endX; x++)
                for (const face of cell(m,x,z)) {
                    const vertices = face.map(i => vertex(m,i));
                    const corners = vertices.map(([px,,pz]): Vec2 => [px-ox,pz-oz]);
                    let poly = tri;
                    for (let i = 0; i < 3; i++) poly = clip(poly, corners[i], corners[(i+1)%3]);
                    if (poly.length < 3 || !poly.some((p,i) => i > 1 && side(poly[0],poly[i-1],p) !== 0)) continue;
                    const [a,b,c] = vertices;
                    const normal = triangleNormal3(a, b, c);
                    if (Math.atan2(Math.hypot(normal[0],normal[2]),normal[1]) > maxSlope + 1e-12) return false;
                    // Affine height reaches its extrema at the clipped polygon's vertices.
                    for (const [u,v] of poly) {
                        const h = a[1] - ((u-corners[0][0])*normal[0]
                            + (v-corners[0][1])*normal[2]) / normal[1];
                        low = Math.min(low,h);
                        high = Math.max(high,h);
                        if (high-low > maxElevationDifference + 1e-10) return false;
                    }
                }
    }
    if (low === Infinity) throw new RangeError("Zero-area footprint");
    return true;
}

export interface RoadSectionLike {
    readonly s?: number;
    readonly pos: readonly [number, number, number];
    readonly tangent?: readonly [number, number, number];
    readonly left: readonly [number, number, number];
    readonly halfWidth: number;
    readonly bank?: number;
}

export interface RoadLike {
    readonly length?: number;
    readonly closed?: boolean;
    closestPoint(x: number, z: number): RoadSectionLike;
}

export interface RiverChannelLike {
    distanceToEdge(x: number, z: number): number;
    closestPoint(x: number, z: number): {
        readonly pos: readonly [number, number, number];
        readonly halfWidth: number;
    };
}

export interface RoadGradeOptions {
    /** Minimum transition width in meters outside the flat roadbed apron (default `6`). */
    shoulderWidth?: number;
    /** Vertical clearance in meters below the roadbed surface so heightfield triangles never poke through asphalt (default `0.05`). */
    clearance?: number;
    /** Maximum embankment slope tan(theta_repose) = rise/run preventing sheer hillside cuts (default `0.5`, ~26.6 deg; `0` disables dynamic run). */
    maxEmbankmentSlope?: number;
    /** Extend flat roadbed by one grid-cell diagonal (`spacing * sqrt(2)`) so straddling cell triangles never tilt up into the pavement (default `true`). */
    padCellDiagonal?: boolean;
    /** Rivers that flow underneath this road as bridges/culverts: road grading will not fill dirt into their wet channels. */
    rivers?: readonly RiverChannelLike[];
    /** Bank abutment transition width in meters outside each river's water edge (default `2.5`). */
    bridgeAbutmentWidth?: number;
}

const quinticSmoothstep = (t: number): number => t * t * t * (t * (t * 6 - 15) + 10);

/**
 * Grades `map.heights` in place to seal tightly beneath a routed road spline (`@khr3/roads` compatible).
 * Pads the flat/banked roadbed across one grid-cell diagonal (`spacing * sqrt(2)`) so no straddling
 * triangle diagonal pokes above pavement, and blends embankments with C^2 quintic smoothstep +
 * angle-of-repose run scaling so hillsides avoid sheer vertical cuts.
 * Returns the number of modified vertices.
 */
export function gradeTerrainAlongRoad(
    m: Heightfield,
    road: RoadLike,
    options: RoadGradeOptions = {},
): number {
    if (!validDimensions(m.columns, m.rows) || m.heights.length !== m.columns * m.rows)
        throw new RangeError("Invalid terrain dimensions");
    const shoulder = options.shoulderWidth ?? 6;
    const clearance = options.clearance ?? 0.05;
    const maxSlope = options.maxEmbankmentSlope ?? 0.5;
    const cellPad = options.padCellDiagonal === false ? 0 : m.spacing * Math.SQRT2;
    const rivers = options.rivers ?? [];
    const abutmentWidth = options.bridgeAbutmentWidth ?? 2.5;
    if (
        !Number.isFinite(shoulder) || shoulder < 0 ||
        !Number.isFinite(clearance) ||
        !Number.isFinite(maxSlope) || maxSlope < 0 ||
        !Number.isFinite(abutmentWidth) || abutmentWidth < 0
    ) {
        throw new RangeError("Invalid road grading options");
    }

    let touched = 0;
    for (let row = 0; row < m.rows; row++) {
        const z = coordinate(m.originZ, m.spacing, row);
        for (let col = 0; col < m.columns; col++) {
            const x = coordinate(m.originX, m.spacing, col);

            const sec = road.closestPoint(x, z);
            const bank = sec.bank ?? 0;
            if (!Number.isFinite(bank) || Math.abs(bank) >= Math.PI / 2 - 1e-4)
                throw new RangeError("Invalid or vertical road bank angle");
            const dx = x - sec.pos[0];
            const dz = z - sec.pos[2];
            const lateral = dx * sec.left[0] + dz * sec.left[2];
            let dist = Math.hypot(dx, dz);
            if (!road.closed && sec.tangent && sec.s !== undefined && road.length !== undefined) {
                const along = dx * sec.tangent[0] + dz * sec.tangent[2];
                if ((sec.s <= 1e-7 && along < -1e-7) || (sec.s >= road.length - 1e-7 && along > 1e-7)) {
                    dist = Math.hypot(Math.abs(along), Math.max(0, Math.abs(lateral) - sec.halfWidth)) + sec.halfWidth;
                }
            }
            const clampedLateral = Math.max(-sec.halfWidth, Math.min(sec.halfWidth, lateral));
            const roadY = sec.pos[1] + clampedLateral * Math.tan(bank) - clearance;

            const idx = row * m.columns + col;
            const curY = m.heights[idx]!;
            const edge = sec.halfWidth + cellPad;
            const dynamicRun = maxSlope > 0 ? shoulder + Math.abs(curY - roadY) / maxSlope : shoulder;
            const outer = edge + dynamicRun;
            if (dist >= outer) continue;

            // Preserve open river channels underneath road bridge crossings (never dump fill into wet riverbeds).
            let riverMask = 1;
            if (rivers.length > 0) {
                let minRiverEdgeDist = Infinity;
                for (const rv of rivers) {
                    const d = rv.distanceToEdge(x, z) - cellPad;
                    if (d < minRiverEdgeDist) minRiverEdgeDist = d;
                }
                if (minRiverEdgeDist <= 0) continue;
                if (abutmentWidth > 0 && minRiverEdgeDist < abutmentWidth) {
                    riverMask = quinticSmoothstep(minRiverEdgeDist / abutmentWidth);
                }
            }

            let targetY: number;
            if (dist <= edge || dynamicRun === 0) {
                targetY = roadY;
            } else {
                const t = (dist - edge) / dynamicRun;
                const blend = quinticSmoothstep(t);
                targetY = roadY + (curY - roadY) * blend;
            }
            m.heights[idx] = curY + (targetY - curY) * riverMask;
            touched++;
        }
    }
    return touched;
}

/**
 * Preferred elevation sampler for `@khr3/roads` `connectRoad(..., { sampleHeight })` when crossing rivers:
 * returns natural terrain elevation on dry land and projects a grade-feasible bridge approach ramp
 * (`approachGrade`, default `0.06` <= default `maxGrade = 0.08`) up to `waterY + bridgeClearance` across
 * river channels so routed roads crest at full clearance over flowing water at any crossing angle.
 */
export function roadHeightOverWater(
    m: Heightfield,
    rivers: readonly RiverChannelLike[],
    x: number,
    z: number,
    bridgeClearance = 2.5,
    approachGrade = 0.06,
): number {
    if (!Number.isFinite(bridgeClearance) || bridgeClearance < 0 || !Number.isFinite(approachGrade) || approachGrade <= 0) {
        throw new RangeError("Invalid bridgeClearance or approachGrade");
    }
    const minX = Math.fround(m.originX);
    const minZ = Math.fround(m.originZ);
    const maxX = coordinate(m.originX, m.spacing, m.columns - 1);
    const maxZ = coordinate(m.originZ, m.spacing, m.rows - 1);
    const cx = Math.max(minX, Math.min(maxX, x));
    const cz = Math.max(minZ, Math.min(maxZ, z));
    let y = terrainSurface(m, cx, cz).height;
    for (const rv of rivers) {
        const sec = rv.closestPoint(x, z);
        const bridgeDeckY = sec.pos[1] + bridgeClearance;
        const d = Math.max(0, rv.distanceToEdge(x, z));
        const rampY = bridgeDeckY - d * approachGrade;
        if (rampY > y) {
            y = rampY;
        }
    }
    return y;
}

export interface FootprintGradeOptions {
    /** Minimum embankment transition width in meters outside the flat pad apron (default `6`). */
    shoulderWidth?: number;
    /** Maximum natural embankment slope tan(theta_repose) = rise/run preventing sheer hillside cuts (default `0.5`, ~26.6 deg; `0` disables dynamic run). */
    maxEmbankmentSlope?: number;
    /** Extra flat apron margin beyond the required `spacing * sqrt(2)` cell-diagonal guarantee (default `0`). */
    apronMargin?: number;
}

/**
 * Cut-and-fill grades `map.heights` in place under an arbitrary simple XZ footprint
 * (including 30-deg rotated `@khr3/c12` pads) to `padY`.
 * Extends the flat core by `spacing * sqrt(2) + apronMargin` so every straddling grid
 * triangle is strictly level (`canPlaceOnTerrain` guaranteed `true`), and feathers
 * embankments with C^2 quintic smoothstep + angle-of-repose run scaling.
 */
export function gradeTerrainUnderFootprint(
    m: Heightfield,
    footprint: readonly (readonly [number, number])[],
    padY: number,
    options: FootprintGradeOptions = {},
): number {
    if (!validDimensions(m.columns, m.rows) || m.heights.length !== m.columns * m.rows)
        throw new RangeError("Invalid terrain dimensions");
    if (footprint.length < 3 || !Number.isFinite(padY) || footprint.some(p => p.length !== 2 || !p.every(Number.isFinite)))
        throw new RangeError("Expected finite padY and simple XZ polygon");
    const shoulder = options.shoulderWidth ?? 6;
    const maxSlope = options.maxEmbankmentSlope ?? 0.5;
    const apronMargin = options.apronMargin ?? 0;
    if (
        !Number.isFinite(shoulder) || shoulder < 0 ||
        !Number.isFinite(maxSlope) || maxSlope < 0 ||
        !Number.isFinite(apronMargin) || apronMargin < 0
    ) {
        throw new RangeError("Invalid footprint grading options");
    }

    const flatRadius = m.spacing * Math.SQRT2 + apronMargin;
    let touched = 0;
    for (let row = 0; row < m.rows; row++) {
        const z = coordinate(m.originZ, m.spacing, row);
        for (let col = 0; col < m.columns; col++) {
            const x = coordinate(m.originX, m.spacing, col);
            const idx = row * m.columns + col;
            const curY = m.heights[idx]!;
            const distOut = Math.max(0, pointToPolygonSignedDist2(x, z, footprint));
            const dynamicRun = maxSlope > 0 ? shoulder + Math.abs(curY - padY) / maxSlope : shoulder;
            if (distOut >= flatRadius + dynamicRun) continue;

            if (distOut <= flatRadius || dynamicRun === 0) {
                m.heights[idx] = padY;
            } else {
                const t = (distOut - flatRadius) / dynamicRun;
                m.heights[idx] = padY + (curY - padY) * quinticSmoothstep(t);
            }
            touched++;
        }
    }
    return touched;
}

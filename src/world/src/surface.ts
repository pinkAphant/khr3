import { type Vec2, type Vec3 } from "math";
import { segment2, triangle3 } from "math/shapes";
import { triangulatePolygon2 } from "math/geometry";
import type { Heightfield } from "./index.js";

export interface TerrainConstraints {
    /** Angle from horizontal in radians. */
    maxSlope: number;
    /** Metres between the highest and lowest points under the footprint. */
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

/** Exact triangle hit on the indexed surface. */
export function terrainSurface(m: Heightfield, x: number, z: number) {
    if (!inside(m, x, z)) throw new RangeError("Outside heightfield");
    const u = locate(x, m.originX, m.spacing, m.columns);
    const v = locate(z, m.originZ, m.spacing, m.rows);
    const indices = cell(m, u.index, v.index)[u.fraction + v.fraction <= 1 ? 0 : 1];
    const [a, b, c] = indices.map(i => vertex(m, i));
    const normal = triangle3.normal([0, 0, 0], a, b, c);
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
            const n = triangle3.normal([0, 0, 0], a, b, c);
            faceNormals.set(n, offset);
            offset += 3;
        }
    }
    return { positions, faceNormals, indices };
}

const side = (a: Vec2, b: Vec2, p: Vec2) =>
    (b[0]-a[0]) * (p[1]-a[1]) - (b[1]-a[1]) * (p[0]-a[0]);

// Clip in local metres to keep the numerical scale independent of world origin.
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
            if (segment2.intersects(a,b,points[j],points[(j+1)%n])) throw new RangeError("Self-crossing footprint");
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
                    const normal = triangle3.normal([0,0,0],a,b,c);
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

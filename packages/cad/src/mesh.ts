import * as THREE from "three";
import type { Vector2Tuple, Vector3Tuple } from "three";
import { mergeGeometries, mergeVertices, toCreasedNormals } from "three/examples/jsm/utils/BufferGeometryUtils.js";
import { declarePrimitive } from "./implicit.js";
import { ensureOutwardWinding } from "./diagnostics.js";

export type Vec2 = Readonly<Vector2Tuple>;
export type Vec3 = Readonly<Vector3Tuple>;
export type ShellFace = readonly [Vec3, Vec3, Vec3] | readonly [Vec3, Vec3, Vec3, Vec3];

export const DYADIC_MESH_STEPS_PER_M = 128;
export const DYADIC_MESH_QUANTUM_M = 1 / DYADIC_MESH_STEPS_PER_M;
export const SHARED_GRID_STEPS_PER_M = DYADIC_MESH_STEPS_PER_M;
export const SHARED_GRID_QUANTUM_M = DYADIC_MESH_QUANTUM_M;
export const VERTEX_LATTICE_STEPS_PER_M = DYADIC_MESH_STEPS_PER_M * 8;
export const VERTEX_LATTICE_QUANTUM_M = 1 / VERTEX_LATTICE_STEPS_PER_M;
export const DYADIC_ZONE_STEPS_PER_M = 32;
export const DYADIC_ZONE_QUANTUM_M = 1 / DYADIC_ZONE_STEPS_PER_M;

export function snapToDyadicMeshGrid(meters: number): number {
    if (!Number.isFinite(meters)) return 0;
    return Math.round(meters * DYADIC_MESH_STEPS_PER_M) * DYADIC_MESH_QUANTUM_M;
}

export function snapMacroScalar(value: number): number {
    if (!Number.isFinite(value)) return 0;
    const snapped = snapToDyadicMeshGrid(value);
    return Object.is(snapped, -0) ? 0 : snapped;
}

export function snapMacroVec2(point: Vec2): Vec2 {
    return [snapMacroScalar(point[0]), snapMacroScalar(point[1])];
}

export function snapMacroVec3(point: Vec3): Vec3 {
    return [snapMacroScalar(point[0]), snapMacroScalar(point[1]), snapMacroScalar(point[2])];
}

export function snapVertexScalar(value: number): number {
    if (!Number.isFinite(value)) return 0;
    const snapped = Math.round(value * VERTEX_LATTICE_STEPS_PER_M) / VERTEX_LATTICE_STEPS_PER_M;
    return Object.is(snapped, -0) ? 0 : snapped;
}

export function snapVertexVec3(point: Vec3): Vec3 {
    return [snapVertexScalar(point[0]), snapVertexScalar(point[1]), snapVertexScalar(point[2])];
}

export function toVertexLatticeInts(point: Vec3): readonly [number, number, number] {
    return [
        Math.round(point[0] * VERTEX_LATTICE_STEPS_PER_M),
        Math.round(point[1] * VERTEX_LATTICE_STEPS_PER_M),
        Math.round(point[2] * VERTEX_LATTICE_STEPS_PER_M),
    ];
}

export function latticeVertexKey(point: Vec3): string {
    const [ix, iy, iz] = toVertexLatticeInts(point);
    return `${ix},${iy},${iz}`;
}

export function vertexKey(point: Vec3): string {
    return latticeVertexKey(point);
}

export function qMm(value: number): number {
    if (!Number.isFinite(value)) return 0;
    const s = Math.round(value * 1000) / 1000;
    return Object.is(s, -0) ? 0 : s;
}

export function snapVec3(x: number, y: number, z: number): [number, number, number] {
    return [qMm(x), qMm(y), qMm(z)];
}

export function snapGeometryToLattice(geometry: THREE.BufferGeometry): THREE.BufferGeometry {
    const pos = geometry.getAttribute("position") as THREE.BufferAttribute | undefined;
    if (!pos) return geometry;
    for (let i = 0; i < pos.count; i += 1) {
        pos.setXYZ(i, snapVertexScalar(pos.getX(i)), snapVertexScalar(pos.getY(i)), snapVertexScalar(pos.getZ(i)));
    }
    pos.needsUpdate = true;
    return geometry;
}

export function faceNormal(face: readonly Vec3[]): Vec3 | null {
    let x = 0;
    let y = 0;
    let z = 0;
    for (let index = 0; index < face.length; index += 1) {
        const a = face[index]!;
        const b = face[(index + 1) % face.length]!;
        x += (a[1] - b[1]) * (a[2] + b[2]);
        y += (a[2] - b[2]) * (a[0] + b[0]);
        z += (a[0] - b[0]) * (a[1] + b[1]);
    }
    const length = Math.hypot(x, y, z);
    return length < 1e-10 ? null : [x / length, y / length, z / length];
}

export function geometryFromTriangles(
    triangles: readonly (readonly [Vec3, Vec3, Vec3])[],
    snapToLattice = true,
): THREE.BufferGeometry {
    const positions: number[] = [];
    const normals: number[] = [];
    const ab = new THREE.Vector3();
    const ac = new THREE.Vector3();
    for (const triangle of triangles) {
        const a = snapToLattice ? snapVertexVec3(triangle[0]) : triangle[0];
        const b = snapToLattice ? snapVertexVec3(triangle[1]) : triangle[1];
        const c = snapToLattice ? snapVertexVec3(triangle[2]) : triangle[2];
        ab.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        ac.set(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
        const normal = ab.cross(ac);
        if (normal.lengthSq() < 1e-18) continue;
        normal.normalize();
        positions.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
        for (let vertex = 0; vertex < 3; vertex += 1) normals.push(normal.x, normal.y, normal.z);
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geometry.setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
    geometry.computeBoundingBox();
    geometry.computeBoundingSphere();
    return geometry;
}

export function countObjectRawTris(root: THREE.Object3D): number {
    let tris = 0;
    root.traverse((obj) => {
        if (!(obj instanceof THREE.Mesh) || !obj.geometry) return;
        const idx = obj.geometry.index;
        const pos = obj.geometry.getAttribute("position");
        if (idx) tris += Math.floor(idx.count / 3);
        else if (pos) tris += Math.floor(pos.count / 3);
    });
    return tris;
}

export interface SharedCadOptions {
    flatShading?: boolean;
    creaseDeg?: number;
    edgeInkDeg?: number;
    uvTileM?: number;
    cornerRadiusM?: number;
    cornerSegs?: number;
    bevelM?: number;
    seamGapM?: number;
    rotate?: Vec3;
    translate?: Vec3;
    forceBoxUVs?: boolean;
    snapToLattice?: boolean;
    sharedVertices?: boolean;
    skipFinalize?: boolean;
}

export type ResolvedCadOptions = Required<Omit<SharedCadOptions, "rotate" | "translate" | "skipFinalize">> &
    Pick<SharedCadOptions, "rotate" | "translate" | "skipFinalize">;

export const DEFAULT_CAD_OPTIONS: Required<Omit<SharedCadOptions, "rotate" | "translate" | "skipFinalize">> = {
    flatShading: true,
    creaseDeg: 34,
    edgeInkDeg: 18,
    uvTileM: 0.48,
    cornerRadiusM: 0,
    cornerSegs: 3,
    bevelM: 0,
    seamGapM: 0.005,
    forceBoxUVs: false,
    snapToLattice: true,
    sharedVertices: false,
};

export function resolveCadOptions(opts?: SharedCadOptions): ResolvedCadOptions {
    return {
        flatShading: opts?.flatShading ?? DEFAULT_CAD_OPTIONS.flatShading,
        creaseDeg: opts?.creaseDeg ?? DEFAULT_CAD_OPTIONS.creaseDeg,
        edgeInkDeg: opts?.edgeInkDeg ?? DEFAULT_CAD_OPTIONS.edgeInkDeg,
        uvTileM: opts?.uvTileM ?? DEFAULT_CAD_OPTIONS.uvTileM,
        cornerRadiusM: opts?.cornerRadiusM ?? DEFAULT_CAD_OPTIONS.cornerRadiusM,
        cornerSegs: opts?.cornerSegs ?? DEFAULT_CAD_OPTIONS.cornerSegs,
        bevelM: opts?.bevelM ?? DEFAULT_CAD_OPTIONS.bevelM,
        seamGapM: opts?.seamGapM ?? DEFAULT_CAD_OPTIONS.seamGapM,
        forceBoxUVs: opts?.forceBoxUVs ?? DEFAULT_CAD_OPTIONS.forceBoxUVs,
        snapToLattice: opts?.snapToLattice ?? DEFAULT_CAD_OPTIONS.snapToLattice,
        sharedVertices: opts?.sharedVertices ?? DEFAULT_CAD_OPTIONS.sharedVertices,
        rotate: opts?.rotate,
        translate: opts?.translate,
        skipFinalize: opts?.skipFinalize,
    };
}

// ============================================================================
// Finalize & UV / Crease Attributes
// ============================================================================

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vC = new THREE.Vector3();
const _e1 = new THREE.Vector3();
const _e2 = new THREE.Vector3();
const _nrm = new THREE.Vector3();

export function applyBoxUVs(geometry: THREE.BufferGeometry, tileMeters = 0.55): THREE.BufferGeometry {
    const pos = geometry.getAttribute("position") as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return geometry;
    const invTile = 1 / Math.max(0.05, tileMeters);
    const uvs = new Float32Array(pos.count * 2);
    const idx = geometry.index;
    const writeVertexUv = (vi: number, ax: number, ay: number, az: number) => {
        const x = pos.getX(vi);
        const y = pos.getY(vi);
        const z = pos.getZ(vi);
        if (ax >= ay && ax >= az) {
            uvs[vi * 2] = z * invTile;
            uvs[vi * 2 + 1] = y * invTile;
        } else if (ay >= ax && ay >= az) {
            uvs[vi * 2] = x * invTile;
            uvs[vi * 2 + 1] = z * invTile;
        } else {
            uvs[vi * 2] = x * invTile;
            uvs[vi * 2 + 1] = y * invTile;
        }
    };
    const triCount = idx ? Math.floor(idx.count / 3) : Math.floor(pos.count / 3);
    for (let t = 0; t < triCount; t++) {
        const i0 = idx ? idx.getX(t * 3) : t * 3;
        const i1 = idx ? idx.getX(t * 3 + 1) : t * 3 + 1;
        const i2 = idx ? idx.getX(t * 3 + 2) : t * 3 + 2;
        _vA.fromBufferAttribute(pos, i0);
        _vB.fromBufferAttribute(pos, i1);
        _vC.fromBufferAttribute(pos, i2);
        _e1.subVectors(_vB, _vA);
        _e2.subVectors(_vC, _vA);
        _nrm.crossVectors(_e1, _e2);
        const ax = Math.abs(_nrm.x);
        const ay = Math.abs(_nrm.y);
        const az = Math.abs(_nrm.z);
        writeVertexUv(i0, ax, ay, az);
        writeVertexUv(i1, ax, ay, az);
        writeVertexUv(i2, ax, ay, az);
    }
    geometry.setAttribute("uv", new THREE.BufferAttribute(uvs, 2));
    return geometry;
}

export function applyCadCreaseAttributes(
    rawGeo: THREE.BufferGeometry,
    creaseDeg = 18,
    stepsPerMeter = 5000,
): THREE.BufferGeometry {
    const geo = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
    if (geo !== rawGeo) rawGeo.dispose();
    const pos = geo.getAttribute("position") as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return geo;

    const triCount = Math.floor(pos.count / 3);
    const faceNormals = new Float32Array(triCount * 3);
    const vertKeys = new Array<string>(pos.count);
    const quant = (v: number): number => Math.round(v * stepsPerMeter);

    for (let i = 0; i < pos.count; i++) {
        vertKeys[i] = `${quant(pos.getX(i))},${quant(pos.getY(i))},${quant(pos.getZ(i))}`;
    }
    const edgeTris = new Map<string, number[]>();
    const makeEdgeKey = (a: string, b: string): string => (a < b ? `${a}|${b}` : `${b}|${a}`);

    for (let t = 0; t < triCount; t++) {
        const i0 = t * 3;
        const i1 = i0 + 1;
        const i2 = i0 + 2;
        _vA.fromBufferAttribute(pos, i0);
        _vB.fromBufferAttribute(pos, i1);
        _vC.fromBufferAttribute(pos, i2);
        _e1.subVectors(_vB, _vA);
        _e2.subVectors(_vC, _vA);
        _nrm.crossVectors(_e1, _e2);
        const len = _nrm.length();
        if (len > 1e-10) {
            faceNormals[t * 3] = _nrm.x / len;
            faceNormals[t * 3 + 1] = _nrm.y / len;
            faceNormals[t * 3 + 2] = _nrm.z / len;
        }
        const k0 = vertKeys[i0]!;
        const k1 = vertKeys[i1]!;
        const k2 = vertKeys[i2]!;
        for (const ek of [makeEdgeKey(k1, k2), makeEdgeKey(k2, k0), makeEdgeKey(k0, k1)]) {
            const list = edgeTris.get(ek);
            if (list) list.push(t);
            else edgeTris.set(ek, [t]);
        }
    }

    const cosThresh = Math.cos(THREE.MathUtils.degToRad(creaseDeg));
    const isCreaseEdge = (t: number, ek: string): number => {
        const list = edgeTris.get(ek);
        if (!list || list.length !== 2) return 1;
        const other = list[0] === t ? list[1]! : list[0]!;
        const dot =
            faceNormals[t * 3]! * faceNormals[other * 3]! +
            faceNormals[t * 3 + 1]! * faceNormals[other * 3 + 1]! +
            faceNormals[t * 3 + 2]! * faceNormals[other * 3 + 2]!;
        return dot < cosThresh ? 1 : 0;
    };

    const bary = new Float32Array(pos.count * 3);
    const edgeMask = new Float32Array(pos.count * 3);
    for (let t = 0; t < triCount; t++) {
        const i0 = t * 3;
        const i1 = i0 + 1;
        const i2 = i0 + 2;
        const k0 = vertKeys[i0]!;
        const k1 = vertKeys[i1]!;
        const k2 = vertKeys[i2]!;
        const m0 = isCreaseEdge(t, makeEdgeKey(k1, k2));
        const m1 = isCreaseEdge(t, makeEdgeKey(k2, k0));
        const m2 = isCreaseEdge(t, makeEdgeKey(k0, k1));
        bary[i0 * 3] = 1;
        bary[i1 * 3 + 1] = 1;
        bary[i2 * 3 + 2] = 1;
        for (const vi of [i0, i1, i2]) {
            edgeMask[vi * 3] = m0;
            edgeMask[vi * 3 + 1] = m1;
            edgeMask[vi * 3 + 2] = m2;
        }
    }
    geo.setAttribute("_cadBary", new THREE.BufferAttribute(bary, 3));
    geo.setAttribute("_cadEdge", new THREE.BufferAttribute(edgeMask, 3));
    return geo;
}

export interface FinalizeGeometryOptions {
    flatShading?: boolean;
    creaseDeg?: number;
    uvTileM?: number;
    translate?: Vec3;
    forceBoxUVs?: boolean;
}

export function finalizeGeometry(rawGeo: THREE.BufferGeometry, opts: FinalizeGeometryOptions = {}): THREE.BufferGeometry {
    const flatShading = opts.flatShading ?? true;
    const creaseDeg = opts.creaseDeg ?? 38;
    const uvTileM = opts.uvTileM ?? 0.55;
    let geo: THREE.BufferGeometry;
    if (flatShading) {
        geo = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
        if (geo !== rawGeo) rawGeo.dispose();
        if (opts.translate && (opts.translate[0] !== 0 || opts.translate[1] !== 0 || opts.translate[2] !== 0)) {
            geo.translate(opts.translate[0], opts.translate[1], opts.translate[2]);
        }
        geo.computeVertexNormals();
    } else {
        if (opts.translate && (opts.translate[0] !== 0 || opts.translate[1] !== 0 || opts.translate[2] !== 0)) {
            rawGeo.translate(opts.translate[0], opts.translate[1], opts.translate[2]);
        }
        const creased = toCreasedNormals(rawGeo, THREE.MathUtils.degToRad(creaseDeg));
        if (creased !== rawGeo) rawGeo.dispose();
        geo = creased;
    }
    if (opts.forceBoxUVs || !geo.getAttribute("uv")) applyBoxUVs(geo, uvTileM);
    geo = applyCadCreaseAttributes(geo, 18);
    geo.computeBoundingBox();
    geo.computeBoundingSphere();
    return geo;
}

function pruneDegenerateSnappedTriangles(rawGeo: THREE.BufferGeometry): THREE.BufferGeometry {
    const geo = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
    const pos = geo.getAttribute("position") as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return geo;
    const triCount = Math.floor(pos.count / 3);
    let keepCount = 0;
    const keep = new Uint8Array(triCount);
    for (let t = 0; t < triCount; t += 1) {
        const i0 = t * 3;
        _vA.fromBufferAttribute(pos, i0);
        _vB.fromBufferAttribute(pos, i0 + 1);
        _vC.fromBufferAttribute(pos, i0 + 2);
        _e1.subVectors(_vB, _vA);
        _e2.subVectors(_vC, _vA);
        if (_nrm.crossVectors(_e1, _e2).lengthSq() > 1e-18) {
            keep[t] = 1;
            keepCount += 1;
        }
    }
    if (keepCount === triCount) return geo;
    const clean = new THREE.BufferGeometry();
    const outVertCount = keepCount * 3;
    for (const [attrName, rawAttr] of Object.entries(geo.attributes)) {
        const attr = rawAttr as THREE.BufferAttribute;
        const itemSize = attr.itemSize;
        const ArrayCtor = attr.array.constructor as new (length: number) => THREE.TypedArray;
        const outArr = new ArrayCtor(outVertCount * itemSize);
        const srcArr = attr.array as THREE.TypedArray;
        let w = 0;
        for (let t = 0; t < triCount; t += 1) {
            if (!keep[t]) continue;
            const srcBase = t * 3 * itemSize;
            const dstBase = w * 3 * itemSize;
            for (let k = 0; k < 3 * itemSize; k += 1) outArr[dstBase + k] = srcArr[srcBase + k]!;
            w += 1;
        }
        clean.setAttribute(attrName, new THREE.BufferAttribute(outArr, itemSize, attr.normalized));
    }
    if (geo !== rawGeo) geo.dispose();
    return clean;
}

export function weldSharedVertices(rawGeo: THREE.BufferGeometry, tolerance = 1e-5): THREE.BufferGeometry {
    if (rawGeo.index) return rawGeo;
    const pos = rawGeo.getAttribute("position");
    if (!pos || pos.count < 3) return rawGeo;
    const welded = mergeVertices(rawGeo, tolerance);
    welded.computeBoundingBox();
    welded.computeBoundingSphere();
    return welded;
}

export function finalizeCadGeometry(rawGeo: THREE.BufferGeometry, options?: SharedCadOptions): THREE.BufferGeometry {
    const opts = resolveCadOptions(options);
    if (opts.rotate) {
        if (opts.rotate[0] !== 0) rawGeo.rotateX(opts.rotate[0]);
        if (opts.rotate[1] !== 0) rawGeo.rotateY(opts.rotate[1]);
        if (opts.rotate[2] !== 0) rawGeo.rotateZ(opts.rotate[2]);
    }
    if (opts.translate && (opts.translate[0] !== 0 || opts.translate[1] !== 0 || opts.translate[2] !== 0)) {
        rawGeo.translate(opts.translate[0], opts.translate[1], opts.translate[2]);
    }
    if (opts.skipFinalize) {
        if (opts.snapToLattice) snapGeometryToLattice(rawGeo);
        return rawGeo;
    }
    if (opts.snapToLattice) snapGeometryToLattice(rawGeo);
    const pruned = pruneDegenerateSnappedTriangles(rawGeo);
    if (pruned !== rawGeo) rawGeo.dispose();

    let geo: THREE.BufferGeometry;
    if (opts.flatShading) {
        geo = pruned.index ? pruned.toNonIndexed() : pruned;
        if (geo !== pruned) pruned.dispose();
        if (opts.snapToLattice) snapGeometryToLattice(geo);
        geo.computeVertexNormals();
    } else {
        const creased = toCreasedNormals(pruned, THREE.MathUtils.degToRad(opts.creaseDeg));
        if (creased !== pruned) pruned.dispose();
        geo = opts.snapToLattice ? snapGeometryToLattice(creased) : creased;
    }
    if (opts.forceBoxUVs || !geo.getAttribute("uv")) applyBoxUVs(geo, opts.uvTileM);
    if (opts.sharedVertices || opts.edgeInkDeg <= 0) {
        const welded = weldSharedVertices(geo);
        if (welded !== geo) geo.dispose();
        geo = welded;
    } else if (opts.snapToLattice) {
        snapGeometryToLattice(geo);
        geo = applyCadCreaseAttributes(geo, opts.edgeInkDeg, VERTEX_LATTICE_STEPS_PER_M);
    } else {
        geo = applyCadCreaseAttributes(geo, opts.edgeInkDeg);
    }
    geo.computeBoundingBox();
    geo.computeBoundingSphere();
    return geo;
}

export function prepareRootForGltfExport(root: THREE.Object3D): THREE.BufferGeometry[] {
    const tempGeometries: THREE.BufferGeometry[] = [];
    root.traverse((obj) => {
        if (!(obj instanceof THREE.Mesh) || !(obj.geometry instanceof THREE.BufferGeometry)) return;
        const cloned = obj.geometry.clone();
        cloned.deleteAttribute("_cadBary");
        cloned.deleteAttribute("_cadEdge");
        if (!cloned.getAttribute("normal")) cloned.computeVertexNormals();
        const welded = weldSharedVertices(cloned);
        if (welded !== cloned) cloned.dispose();
        obj.geometry = welded;
        tempGeometries.push(welded);
    });
    return tempGeometries;
}

export function mergeOwnedGeometries(
    geometries: readonly THREE.BufferGeometry[],
    options: {
        groups?: boolean;
        prepare?: (geometry: THREE.BufferGeometry, index: number) => THREE.BufferGeometry;
    } = {},
): THREE.BufferGeometry {
    if (!geometries.length) throw new Error("Cannot merge zero geometries");
    const owned = new Set(geometries);
    try {
        const parts = geometries.map((geometry, index) => {
            const part = options.prepare ? options.prepare(geometry, index) : geometry;
            owned.add(part);
            return part;
        });
        const merged = mergeGeometries(parts, options.groups);
        if (!merged) throw new Error("Incompatible geometry attributes or indices in CAD merge");
        return merged;
    } finally {
        owned.forEach((geometry) => geometry.dispose());
    }
}

// ============================================================================
// 2D Contours, Planar Extrusions & Sheet-Metal Bends
// ============================================================================

export type TriOrQuad3D = readonly [Vec3, Vec3, Vec3] | readonly [Vec3, Vec3, Vec3, Vec3];

export interface PlaneBasis3D {
    origin: Vec3;
    uAxis: Vec3;
    vAxis: Vec3;
    normal: Vec3;
}

export type HoleSpec2D =
    | { kind: "polygon"; points: readonly Vec2[] }
    | { kind: "circle"; cx: number; cy: number; radius: number; segments?: number }
    | { kind: "roundRect"; x: number; y: number; width: number; height: number; radius: number; segments?: number };

export interface SheetMetalBendSpec {
    angleDeg: number;
    offsetM?: number;
    radiusM?: number;
    axis?: "u" | "v";
}

export interface ExtrudePlaneOptions {
    curveSegments?: number;
    bevel?: number;
    bevelSegments?: number;
    offsetMode?: "inward" | "centered" | "outward";
    bend?: SheetMetalBendSpec;
}

function cleanLoopVec2(pts: readonly Vec2[], eps = 1e-6): THREE.Vector2[] {
    const out: THREE.Vector2[] = [];
    const eps2 = eps * eps;
    for (const [x, y] of pts) {
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        const v = new THREE.Vector2(x, y);
        if (out.length === 0 || out[out.length - 1]!.distanceToSquared(v) > eps2) out.push(v);
    }
    while (out.length > 2 && out[out.length - 1]!.distanceToSquared(out[0]!) <= eps2) out.pop();
    return out;
}

export function filletPolygon2D(pts: readonly Vec2[], radiusM: number, arcSegs = 4): Vec2[] {
    if (!(radiusM > 1e-4)) return pts.map((p) => [p[0], p[1]] as const);
    const loop = cleanLoopVec2(pts);
    const n = loop.length;
    if (n < 3) return pts.map((p) => [p[0], p[1]] as const);
    const segs = Math.max(2, Math.min(12, Math.round(arcSegs)));
    const out: Vec2[] = [];
    for (let i = 0; i < n; i++) {
        const prev = loop[(i - 1 + n) % n]!;
        const curr = loop[i]!;
        const next = loop[(i + 1) % n]!;
        const vPrevX = prev.x - curr.x, vPrevY = prev.y - curr.y;
        const vNextX = next.x - curr.x, vNextY = next.y - curr.y;
        const lenPrev = Math.hypot(vPrevX, vPrevY);
        const lenNext = Math.hypot(vNextX, vNextY);
        if (lenPrev < 1e-5 || lenNext < 1e-5) {
            out.push([curr.x, curr.y]);
            continue;
        }
        const dPrevX = vPrevX / lenPrev, dPrevY = vPrevY / lenPrev;
        const dNextX = vNextX / lenNext, dNextY = vNextY / lenNext;
        const dot = Math.max(-1, Math.min(1, dPrevX * dNextX + dPrevY * dNextY));
        const alpha = Math.acos(dot);
        if (alpha < 1e-2 || Math.PI - alpha < 1e-2) {
            out.push([curr.x, curr.y]);
            continue;
        }
        const halfAlpha = alpha * 0.5;
        const tanHalf = Math.tan(halfAlpha);
        const sinHalf = Math.sin(halfAlpha);
        if (tanHalf < 1e-5 || sinHalf < 1e-5) {
            out.push([curr.x, curr.y]);
            continue;
        }
        const maxTanDist = 0.42 * Math.min(lenPrev, lenNext);
        const tanDist = Math.min(radiusM / tanHalf, maxTanDist);
        const rEff = tanDist * tanHalf;
        if (rEff <= 1e-4) {
            out.push([curr.x, curr.y]);
            continue;
        }
        const t1x = curr.x + dPrevX * tanDist, t1y = curr.y + dPrevY * tanDist;
        const t2x = curr.x + dNextX * tanDist, t2y = curr.y + dNextY * tanDist;
        const bisX = dPrevX + dNextX, bisY = dPrevY + dNextY;
        const bisLen = Math.hypot(bisX, bisY);
        if (bisLen < 1e-6) {
            out.push([curr.x, curr.y]);
            continue;
        }
        const centerDist = rEff / sinHalf;
        const cx = curr.x + (bisX / bisLen) * centerDist;
        const cy = curr.y + (bisY / bisLen) * centerDist;
        const a1 = Math.atan2(t1y - cy, t1x - cx);
        const a2 = Math.atan2(t2y - cy, t2x - cx);
        let delta = a2 - a1;
        while (delta > Math.PI) delta -= Math.PI * 2;
        while (delta < -Math.PI) delta += Math.PI * 2;
        for (let s = 0; s <= segs; s++) {
            const a = a1 + (delta * s) / segs;
            out.push([cx + Math.cos(a) * rEff, cy + Math.sin(a) * rEff]);
        }
    }
    return out;
}

function appendRoundedRectPath(
    target: THREE.Shape | THREE.Path,
    x: number,
    y: number,
    width: number,
    height: number,
    rawRadius: number,
): void {
    const r = Math.max(0, Math.min(rawRadius, width * 0.48, height * 0.48));
    if (r <= 1e-5) {
        target.moveTo(x, y);
        target.lineTo(x + width, y);
        target.lineTo(x + width, y + height);
        target.lineTo(x, y + height);
        target.closePath();
        return;
    }
    target.moveTo(x + r, y);
    target.lineTo(x + width - r, y);
    target.quadraticCurveTo(x + width, y, x + width, y + r);
    target.lineTo(x + width, y + height - r);
    target.quadraticCurveTo(x + width, y + height, x + width - r, y + height);
    target.lineTo(x + r, y + height);
    target.quadraticCurveTo(x, y + height, x, y + height - r);
    target.lineTo(x, y + r);
    target.quadraticCurveTo(x, y, x + r, y);
    target.closePath();
}

export function createShapeFromContours2D(
    outerPts: readonly Vec2[],
    holes: readonly (readonly Vec2[] | HoleSpec2D)[] = [],
): THREE.Shape {
    const outer = cleanLoopVec2(outerPts);
    if (outer.length < 3) return new THREE.Shape();
    if (THREE.ShapeUtils.isClockWise(outer)) outer.reverse();

    const shape = new THREE.Shape();
    shape.moveTo(outer[0]!.x, outer[0]!.y);
    for (let i = 1; i < outer.length; i++) shape.lineTo(outer[i]!.x, outer[i]!.y);
    shape.closePath();

    const pushHolePoints = (pts: THREE.Vector2[]) => {
        if (pts.length < 3) return;
        if (!THREE.ShapeUtils.isClockWise(pts)) pts.reverse();
        const holePath = new THREE.Path();
        holePath.moveTo(pts[0]!.x, pts[0]!.y);
        for (let i = 1; i < pts.length; i++) holePath.lineTo(pts[i]!.x, pts[i]!.y);
        holePath.closePath();
        shape.holes.push(holePath);
    };

    for (const h of holes) {
        if (Array.isArray(h)) {
            pushHolePoints(cleanLoopVec2(h as readonly Vec2[]));
            continue;
        }
        const spec = h as HoleSpec2D;
        if (spec.kind === "polygon") {
            pushHolePoints(cleanLoopVec2(spec.points));
        } else if (spec.kind === "circle") {
            if (spec.radius <= 1e-5) continue;
            const holePath = new THREE.Path();
            holePath.absarc(spec.cx, spec.cy, spec.radius, 0, Math.PI * 2, true);
            shape.holes.push(holePath);
        } else if (spec.kind === "roundRect") {
            if (spec.width <= 1e-4 || spec.height <= 1e-4) continue;
            const tmp = new THREE.Path();
            appendRoundedRectPath(tmp, spec.x, spec.y, spec.width, spec.height, spec.radius);
            pushHolePoints(cleanLoopVec2(tmp.getPoints(spec.segments ?? 4).map((p) => [p.x, p.y] as const)));
        }
    }
    return shape;
}

export function computePlaneBasisFromContour3D(pts: readonly Vec3[], hintOutward?: Vec3): PlaneBasis3D | null {
    if (pts.length < 3) return null;
    let nx = 0, ny = 0, nz = 0;
    let ox = 0, oy = 0, oz = 0;
    for (let i = 0; i < pts.length; i++) {
        const a = pts[i]!;
        const b = pts[(i + 1) % pts.length]!;
        nx += (a[1] - b[1]) * (a[2] + b[2]);
        ny += (a[2] - b[2]) * (a[0] + b[0]);
        nz += (a[0] - b[0]) * (a[1] + b[1]);
        ox += a[0];
        oy += a[1];
        oz += a[2];
    }
    const nLen = Math.hypot(nx, ny, nz);
    if (nLen < 1e-10) return null;
    nx /= nLen;
    ny /= nLen;
    nz /= nLen;
    if (hintOutward && nx * hintOutward[0] + ny * hintOutward[1] + nz * hintOutward[2] < 0) {
        nx = -nx;
        ny = -ny;
        nz = -nz;
    }
    let rx = 0, ry = 1, rz = 0;
    if (Math.abs(ny) > 0.9) {
        rx = 1;
        ry = 0;
    }
    let ux = ry * nz - rz * ny;
    let uy = rz * nx - rx * nz;
    let uz = rx * ny - ry * nx;
    const uLen = Math.hypot(ux, uy, uz) || 1;
    ux /= uLen;
    uy /= uLen;
    uz /= uLen;
    const vx = ny * uz - nz * uy;
    const vy = nz * ux - nx * uz;
    const vz = nx * uy - ny * ux;
    const invN = 1 / pts.length;
    return {
        origin: [ox * invN, oy * invN, oz * invN],
        uAxis: [ux, uy, uz],
        vAxis: [vx, vy, vz],
        normal: [nx, ny, nz],
    };
}

export function makePlaneBasis3D(origin: Vec3, uDir: Vec3, vDirHint: Vec3): PlaneBasis3D {
    const uLen = Math.hypot(uDir[0], uDir[1], uDir[2]) || 1;
    const ux = uDir[0] / uLen, uy = uDir[1] / uLen, uz = uDir[2] / uLen;
    let nx = uy * vDirHint[2] - uz * vDirHint[1];
    let ny = uz * vDirHint[0] - ux * vDirHint[2];
    let nz = ux * vDirHint[1] - uy * vDirHint[0];
    const nLen = Math.hypot(nx, ny, nz) || 1;
    nx /= nLen;
    ny /= nLen;
    nz /= nLen;
    const vx = ny * uz - nz * uy;
    const vy = nz * ux - nx * uz;
    const vz = nx * uy - ny * ux;
    return { origin, uAxis: [ux, uy, uz], vAxis: [vx, vy, vz], normal: [nx, ny, nz] };
}

function bakeCrispFlatNormals(rawGeo: THREE.BufferGeometry): THREE.BufferGeometry {
    const nonIdx = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo.clone();
    if (nonIdx !== rawGeo) rawGeo.dispose();
    const pos = nonIdx.attributes.position as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return nonIdx;
    const uv = nonIdx.attributes.uv as THREE.BufferAttribute | undefined;
    const outPos: number[] = [];
    const outNrm: number[] = [];
    const outUv: number[] | null = uv ? [] : null;
    for (let i = 0; i + 2 < pos.count; i += 3) {
        const ax = pos.getX(i), ay = pos.getY(i), az = pos.getZ(i);
        const bx = pos.getX(i + 1), by = pos.getY(i + 1), bz = pos.getZ(i + 1);
        const cx = pos.getX(i + 2), cy = pos.getY(i + 2), cz = pos.getZ(i + 2);
        const e1x = bx - ax, e1y = by - ay, e1z = bz - az;
        const e2x = cx - ax, e2y = cy - ay, e2z = cz - az;
        let nx = e1y * e2z - e1z * e2y;
        let ny = e1z * e2x - e1x * e2z;
        let nz = e1x * e2y - e1y * e2x;
        const len = Math.hypot(nx, ny, nz);
        if (len < 1e-11 || !Number.isFinite(len)) continue;
        nx /= len;
        ny /= len;
        nz /= len;
        outPos.push(ax, ay, az, bx, by, bz, cx, cy, cz);
        outNrm.push(nx, ny, nz, nx, ny, nz, nx, ny, nz);
        if (outUv && uv) {
            outUv.push(uv.getX(i), uv.getY(i), uv.getX(i + 1), uv.getY(i + 1), uv.getX(i + 2), uv.getY(i + 2));
        }
    }
    nonIdx.dispose();
    const clean = new THREE.BufferGeometry();
    clean.setAttribute("position", new THREE.Float32BufferAttribute(outPos, 3));
    clean.setAttribute("normal", new THREE.Float32BufferAttribute(outNrm, 3));
    if (outUv) clean.setAttribute("uv", new THREE.Float32BufferAttribute(outUv, 2));
    clean.computeBoundingBox();
    clean.computeBoundingSphere();
    return clean;
}

export interface TriVertLocal {
    x: number;
    y: number;
    z: number;
    u: number;
    v: number;
}

export type Triangle3D = readonly [Vec3, Vec3, Vec3];
export type CoordAxis = "x" | "y" | "z" | "u" | "v";
type TriLocal = [TriVertLocal, TriVertLocal, TriVertLocal];
type SliceVertex = TriVertLocal | Vec3;
type SliceTriangle<V extends SliceVertex> = [V, V, V];

export interface TriangleSlicePartition<T> {
    negative: T[];
    on: T[];
    positive: T[];
    all: T[];
}

function isVec3Tuple(p: SliceVertex): p is Vec3 {
    return Array.isArray(p);
}

function vertexCoords(p: SliceVertex): [number, number, number] {
    return isVec3Tuple(p) ? [p[0], p[1], p[2]] : [p.x, p.y, p.z];
}

function sliceCoord(p: SliceVertex, axis: CoordAxis): number {
    if (axis === "u") return (p as TriVertLocal).x;
    if (axis === "v") return (p as TriVertLocal).y;
    return vertexCoords(p)[axis === "x" ? 0 : axis === "y" ? 1 : 2];
}

function copyWithSliceCoord<V extends SliceVertex>(p: V, axis: CoordAxis, value: number): V {
    if (isVec3Tuple(p)) {
        const out: [number, number, number] = [p[0], p[1], p[2]];
        out[axis === "x" ? 0 : axis === "y" ? 1 : 2] = value;
        return out as unknown as V;
    }
    const out = { ...(p as TriVertLocal) };
    if (axis === "u") out.x = value;
    else if (axis === "v") out.y = value;
    else out[axis] = value;
    return out as V;
}

function lerpSliceVertex<V extends SliceVertex>(a: V, b: V, t: number, axis: CoordAxis, planeCoord: number): V {
    let out: V;
    if (isVec3Tuple(a) && isVec3Tuple(b)) {
        out = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t] as unknown as V;
    } else {
        const av = a as TriVertLocal;
        const bv = b as TriVertLocal;
        out = {
            x: av.x + (bv.x - av.x) * t,
            y: av.y + (bv.y - av.y) * t,
            z: av.z + (bv.z - av.z) * t,
            u: av.u + (bv.u - av.u) * t,
            v: av.v + (bv.v - av.v) * t,
        } as V;
    }
    return copyWithSliceCoord(out, axis, planeCoord);
}

function sliceVertexKey(p: SliceVertex): string {
    const [x, y, z] = vertexCoords(p);
    return isVec3Tuple(p) ? `${x},${y},${z}` : `${x},${y},${z},${p.u},${p.v}`;
}

export function sliceTrianglesAtCoord<V extends SliceVertex>(
    tris: readonly (readonly [V, V, V])[],
    axis: CoordAxis,
    planeCoord: number,
): TriangleSlicePartition<SliceTriangle<V>> {
    const eps = 1e-9;
    const out: TriangleSlicePartition<SliceTriangle<V>> = { negative: [], on: [], positive: [], all: [] };
    const intersections = new Map<string, V>();
    const signedDistance = (p: V) => sliceCoord(p, axis) - planeCoord;
    const snap = (p: V): V => (Math.abs(signedDistance(p)) <= eps ? copyWithSliceCoord(p, axis, planeCoord) : p);
    const intersection = (a: V, b: V): V => {
        const ka = sliceVertexKey(a);
        const kb = sliceVertexKey(b);
        const swap = ka > kb;
        const lo = swap ? b : a;
        const hi = swap ? a : b;
        const key = swap ? `${kb}|${ka}` : `${ka}|${kb}`;
        const cached = intersections.get(key);
        if (cached !== undefined) return cached;
        const dl = signedDistance(lo);
        const dh = signedDistance(hi);
        const t = dl / (dl - dh);
        const point = lerpSliceVertex(lo, hi, t, axis, planeCoord);
        intersections.set(key, point);
        return point;
    };
    const emit = (tri: SliceTriangle<V>): void => {
        const clean = tri.map(snap) as SliceTriangle<V>;
        const d = clean.map(signedDistance);
        const hasNeg = d.some((v) => v < -eps);
        const hasPos = d.some((v) => v > eps);
        if (hasNeg && hasPos) throw new Error("sliceTrianglesAtCoord: internal clipped triangle still straddles plane");
        const [a, b, c] = clean.map(vertexCoords) as [[number, number, number], [number, number, number], [number, number, number]];
        const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
        const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
        const nx = aby * acz - abz * acy;
        const ny = abz * acx - abx * acz;
        const nz = abx * acy - aby * acx;
        if (nx * nx + ny * ny + nz * nz < 1e-20) return;
        const bucket = !hasNeg && !hasPos ? out.on : hasNeg ? out.negative : out.positive;
        bucket.push(clean);
        out.all.push(clean);
    };
    const clip = (tri: readonly [V, V, V], keepPositive: boolean): void => {
        const polygon: V[] = [];
        for (let i = 0; i < 3; i++) {
            const a = tri[i]!;
            const b = tri[(i + 1) % 3]!;
            const da = signedDistance(a);
            const db = signedDistance(b);
            const aInside = keepPositive ? da >= -eps : da <= eps;
            const bInside = keepPositive ? db >= -eps : db <= eps;
            if (aInside) polygon.push(snap(a));
            if ((da > eps && db < -eps) || (da < -eps && db > eps)) {
                polygon.push(intersection(a, b));
            } else if (aInside !== bInside && Math.abs(db) > eps && Math.abs(da) > eps) {
                polygon.push(intersection(a, b));
            }
        }
        for (let i = 1; i + 1 < polygon.length; i++) emit([polygon[0]!, polygon[i]!, polygon[i + 1]!]);
    };
    for (const source of tris) {
        const tri = source.map(snap) as SliceTriangle<V>;
        const d = tri.map(signedDistance);
        if (!d.some((v) => v < -eps) || !d.some((v) => v > eps)) {
            emit(tri);
            continue;
        }
        clip(tri, false);
        clip(tri, true);
    }
    return out;
}

function applySheetMetalBendLocal(
    rawGeo: THREE.BufferGeometry,
    totalT: number,
    bend: SheetMetalBendSpec,
): THREE.BufferGeometry {
    const clampedDeg = Math.max(-135, Math.min(135, bend.angleDeg));
    const theta = (clampedDeg * Math.PI) / 180;
    const alpha = Math.abs(theta);
    if (alpha < 1e-3) return rawGeo;

    const sigma = theta >= 0 ? 1 : -1;
    const axis: "u" | "v" = bend.axis ?? "u";
    const s0 = bend.offsetM ?? 0;
    const R = Math.max(totalT * 0.85, bend.radiusM ?? Math.max(0.028, totalT * 1.25));
    const arcLen = R * alpha;
    const arcSteps = Math.max(4, Math.min(12, Math.ceil(Math.abs(clampedDeg) / 10)));

    const nonIdx = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
    if (nonIdx !== rawGeo) rawGeo.dispose();
    const pos = nonIdx.attributes.position as THREE.BufferAttribute | undefined;
    if (!pos || pos.count < 3) return nonIdx;
    const uv = nonIdx.attributes.uv as THREE.BufferAttribute | undefined;

    let tris: TriLocal[] = [];
    for (let i = 0; i + 2 < pos.count; i += 3) {
        tris.push([
            { x: pos.getX(i), y: pos.getY(i), z: pos.getZ(i), u: uv ? uv.getX(i) : 0, v: uv ? uv.getY(i) : 0 },
            { x: pos.getX(i + 1), y: pos.getY(i + 1), z: pos.getZ(i + 1), u: uv ? uv.getX(i + 1) : 0, v: uv ? uv.getY(i + 1) : 0 },
            { x: pos.getX(i + 2), y: pos.getY(i + 2), z: pos.getZ(i + 2), u: uv ? uv.getX(i + 2) : 0, v: uv ? uv.getY(i + 2) : 0 },
        ]);
    }
    nonIdx.dispose();

    for (let k = 0; k <= arcSteps; k++) {
        tris = sliceTrianglesAtCoord(tris, axis, s0 + (arcLen * k) / arcSteps).all;
    }
    const cosA = Math.cos(alpha);
    const sinA = Math.sin(alpha);
    const bendPoint = (pt: TriVertLocal): void => {
        const s = axis === "u" ? pt.x : pt.y;
        const w = pt.z;
        if (s <= s0) return;
        const rEff = R - sigma * w;
        let sPrime: number;
        let wPrime: number;
        if (s <= s0 + arcLen) {
            const phi = (s - s0) / R;
            sPrime = s0 + rEff * Math.sin(phi);
            wPrime = sigma * R * (1 - Math.cos(phi)) + w * Math.cos(phi);
        } else {
            const ds = s - (s0 + arcLen);
            sPrime = s0 + rEff * sinA + ds * cosA;
            wPrime = sigma * R * (1 - cosA) + w * cosA + ds * sigma * sinA;
        }
        if (axis === "u") pt.x = sPrime;
        else pt.y = sPrime;
        pt.z = wPrime;
    };

    const outPos = new Float32Array(tris.length * 9);
    const outUv = uv ? new Float32Array(tris.length * 6) : null;
    for (let t = 0; t < tris.length; t++) {
        const tri = tris[t]!;
        for (let k = 0; k < 3; k++) {
            const p = { ...tri[k]! };
            bendPoint(p);
            const b3 = t * 9 + k * 3;
            outPos[b3] = p.x;
            outPos[b3 + 1] = p.y;
            outPos[b3 + 2] = p.z;
            if (outUv) {
                const b2 = t * 6 + k * 2;
                outUv[b2] = p.u;
                outUv[b2 + 1] = p.v;
            }
        }
    }
    const bent = new THREE.BufferGeometry();
    bent.setAttribute("position", new THREE.BufferAttribute(outPos, 3));
    if (outUv) bent.setAttribute("uv", new THREE.BufferAttribute(outUv, 2));
    return bent;
}

export function extrudeShapeOnPlane3D(
    shape: THREE.Shape,
    plane: PlaneBasis3D,
    thicknessM: number,
    opts?: ExtrudePlaneOptions,
): THREE.BufferGeometry {
    const totalT = Math.max(0.002, thicknessM);
    const rawBevel = opts?.bevel ?? 0;
    const useBevel = rawBevel > 0.0004;
    const b = useBevel ? Math.min(rawBevel, totalT * 0.28) : 0;
    const coreDepth = Math.max(0.0008, totalT - b * 2);
    const rawGeo = new THREE.ExtrudeGeometry(shape, {
        depth: coreDepth,
        steps: 1,
        curveSegments: opts?.curveSegments ?? 8,
        bevelEnabled: useBevel,
        bevelThickness: b,
        bevelSize: b,
        bevelOffset: 0,
        bevelSegments: opts?.bevelSegments ?? 1,
    });
    const mode = opts?.offsetMode ?? "inward";
    const zShift = mode === "inward" ? -(coreDepth + b) : mode === "centered" ? -coreDepth * 0.5 : b;
    rawGeo.translate(0, 0, zShift);
    const localGeo = opts?.bend && Math.abs(opts.bend.angleDeg) >= 0.5 ? applySheetMetalBendLocal(rawGeo, totalT, opts.bend) : rawGeo;
    const basisMat = new THREE.Matrix4().set(
        plane.uAxis[0], plane.vAxis[0], plane.normal[0], plane.origin[0],
        plane.uAxis[1], plane.vAxis[1], plane.normal[1], plane.origin[1],
        plane.uAxis[2], plane.vAxis[2], plane.normal[2], plane.origin[2],
        0, 0, 0, 1,
    );
    localGeo.applyMatrix4(basisMat);
    return bakeCrispFlatNormals(localGeo);
}

export function extrudeCoplanarPolygon3D(
    outer3D: readonly Vec3[],
    holes3D: readonly (readonly Vec3[])[],
    thicknessM: number,
    opts?: ExtrudePlaneOptions & { hintOutward?: Vec3 },
): THREE.BufferGeometry {
    const plane = computePlaneBasisFromContour3D(outer3D, opts?.hintOutward);
    if (!plane) return new THREE.BufferGeometry();
    const project = (p: Vec3): Vec2 => {
        const dx = p[0] - plane.origin[0];
        const dy = p[1] - plane.origin[1];
        const dz = p[2] - plane.origin[2];
        return [
            dx * plane.uAxis[0] + dy * plane.uAxis[1] + dz * plane.uAxis[2],
            dx * plane.vAxis[0] + dy * plane.vAxis[1] + dz * plane.vAxis[2],
        ];
    };
    const shape = createShapeFromContours2D(outer3D.map(project), holes3D.map((h) => h.map(project)));
    return extrudeShapeOnPlane3D(shape, plane, thicknessM, opts);
}

export function triangulateCoplanarShapeToFaces3D(
    outer3D: readonly Vec3[],
    holes3D: readonly (readonly Vec3[])[] = [],
    hintOutward?: Vec3,
): TriOrQuad3D[] {
    const plane = computePlaneBasisFromContour3D(outer3D, hintOutward);
    if (!plane) return [];
    const projectVec2 = (p: Vec3): THREE.Vector2 => {
        const dx = p[0] - plane.origin[0];
        const dy = p[1] - plane.origin[1];
        const dz = p[2] - plane.origin[2];
        return new THREE.Vector2(
            dx * plane.uAxis[0] + dy * plane.uAxis[1] + dz * plane.uAxis[2],
            dx * plane.vAxis[0] + dy * plane.vAxis[1] + dz * plane.vAxis[2],
        );
    };
    const outerPairs = outer3D.map((p3) => ({ p3, p2: projectVec2(p3) }));
    if (outerPairs.length < 3) return [];
    if (THREE.ShapeUtils.isClockWise(outerPairs.map((x) => x.p2))) outerPairs.reverse();
    const holeVerts3D: Vec3[][] = [];
    const holeVerts2D: THREE.Vector2[][] = [];
    for (const h3 of holes3D) {
        if (h3.length < 3) continue;
        const hPairs = h3.map((p3) => ({ p3, p2: projectVec2(p3) }));
        if (!THREE.ShapeUtils.isClockWise(hPairs.map((x) => x.p2))) hPairs.reverse();
        holeVerts3D.push(hPairs.map((x) => x.p3));
        holeVerts2D.push(hPairs.map((x) => x.p2));
    }
    const contour2D = outerPairs.map((x) => x.p2);
    const facesIdx = THREE.ShapeUtils.triangulateShape(contour2D, holeVerts2D);
    const all3D: Vec3[] = outerPairs.map((x) => x.p3);
    const all2D: THREE.Vector2[] = [...contour2D];
    for (let i = 0; i < holeVerts3D.length; i++) {
        all3D.push(...holeVerts3D[i]!);
        all2D.push(...holeVerts2D[i]!);
    }
    const out: TriOrQuad3D[] = [];
    for (const [ia, ib, ic] of facesIdx) {
        const a2 = all2D[ia!]!, b2 = all2D[ib!]!, c2 = all2D[ic!]!;
        const cross = (b2.x - a2.x) * (c2.y - a2.y) - (b2.y - a2.y) * (c2.x - a2.x);
        if (Math.abs(cross) < 1e-10) continue;
        if (cross > 0) out.push([all3D[ia!]!, all3D[ib!]!, all3D[ic!]!]);
        else out.push([all3D[ia!]!, all3D[ic!]!, all3D[ib!]!]);
    }
    return out;
}

export function buildExtrudedShapeMesh(
    name: string,
    shape: THREE.Shape,
    plane: PlaneBasis3D,
    thicknessM: number,
    mat: THREE.Material,
    opts?: ExtrudePlaneOptions,
): THREE.Mesh {
    const geo = extrudeShapeOnPlane3D(shape, plane, thicknessM, opts);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

// ============================================================================
// Loft & Mitered Quad Shells
// ============================================================================

export function mirrorFaceX(face: ShellFace): ShellFace {
    const m = (p: Vec3): Vec3 => [-p[0], p[1], p[2]];
    if (face.length === 3) return [m(face[0]), m(face[2]), m(face[1])];
    return [m(face[0]), m(face[3]), m(face[2]), m(face[1])];
}

export function mirrorFacesX(faces: readonly ShellFace[]): ShellFace[] {
    return faces.map(mirrorFaceX);
}

export function translateFaces(faces: readonly ShellFace[], origin: Vec3): ShellFace[] {
    const shift = (p: Vec3): Vec3 => [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
    return faces.map((f) =>
        f.length === 3 ? [shift(f[0]), shift(f[1]), shift(f[2])] : [shift(f[0]), shift(f[1]), shift(f[2]), shift(f[3])],
    );
}

const WELD_TOL_M = 2e-5;
const WELD_TOL_SQ = WELD_TOL_M * WELD_TOL_M;
const CELL_SIZE_M = 1e-4;
const INV_CELL_SIZE = 1 / CELL_SIZE_M;

function hashCell(cx: number, cy: number, cz: number): number {
    let h = Math.imul(cx | 0, 73856093) ^ Math.imul(cy | 0, 19349663) ^ Math.imul(cz | 0, 83492791);
    h ^= h >>> 16;
    return h;
}

export class SpatialVertexIndex {
    readonly positions: [number, number, number][] = [];
    private readonly buckets = new Map<number, number[]>();

    intern(p: Vec3): number {
        const existing = this.find(p);
        if (existing !== undefined) return existing;
        const px = p[0], py = p[1], pz = p[2];
        const cx = Math.floor(px * INV_CELL_SIZE);
        const cy = Math.floor(py * INV_CELL_SIZE);
        const cz = Math.floor(pz * INV_CELL_SIZE);
        const idx = this.positions.length;
        this.positions.push([px, py, pz]);
        const key = hashCell(cx, cy, cz);
        const bucket = this.buckets.get(key);
        if (bucket) bucket.push(idx);
        else this.buckets.set(key, [idx]);
        return idx;
    }

    find(p: Vec3): number | undefined {
        const px = p[0], py = p[1], pz = p[2];
        const gx = px * INV_CELL_SIZE, gy = py * INV_CELL_SIZE, gz = pz * INV_CELL_SIZE;
        const cx = Math.floor(gx), cy = Math.floor(gy), cz = Math.floor(gz);
        const margin = WELD_TOL_M * INV_CELL_SIZE;
        const fx = gx - cx, fy = gy - cy, fz = gz - cz;
        const dxMin = fx < margin ? -1 : 0, dxMax = fx > 1 - margin ? 1 : 0;
        const dyMin = fy < margin ? -1 : 0, dyMax = fy > 1 - margin ? 1 : 0;
        const dzMin = fz < margin ? -1 : 0, dzMax = fz > 1 - margin ? 1 : 0;
        for (let dx = dxMin; dx <= dxMax; dx++) {
            for (let dy = dyMin; dy <= dyMax; dy++) {
                for (let dz = dzMin; dz <= dzMax; dz++) {
                    const bucket = this.buckets.get(hashCell(cx + dx, cy + dy, cz + dz));
                    if (!bucket) continue;
                    for (const idx of bucket) {
                        const q = this.positions[idx]!;
                        const ex = px - q[0], ey = py - q[1], ez = pz - q[2];
                        if (ex * ex + ey * ey + ez * ez <= WELD_TOL_SQ) return idx;
                    }
                }
            }
        }
        return undefined;
    }
}

export interface SharedShellOffsets {
    readonly index: SpatialVertexIndex;
    readonly offsets: readonly Vec3[];
}

export const computeUnitFaceNormal = faceNormal;

function addUniqueNormal(list: Vec3[], fn: Vec3): void {
    for (const existing of list) {
        if (existing[0] * fn[0] + existing[1] * fn[1] + existing[2] * fn[2] > 0.999) return;
    }
    list.push([fn[0], fn[1], fn[2]]);
}

function solve3x3Sym(
    a00: number, a01: number, a02: number,
    a11: number, a12: number, a22: number,
    b0: number, b1: number, b2: number,
): [number, number, number] | null {
    const c00 = a11 * a22 - a12 * a12;
    const c01 = -(a01 * a22 - a12 * a02);
    const c02 = a01 * a12 - a11 * a02;
    const det = a00 * c00 + a01 * c01 + a02 * c02;
    if (Math.abs(det) < 1e-9) return null;
    const c11 = a00 * a22 - a02 * a02;
    const c12 = -(a00 * a12 - a01 * a02);
    const c22 = a00 * a11 - a01 * a01;
    const inv = 1 / det;
    return [
        (c00 * b0 + c01 * b1 + c02 * b2) * inv,
        (c01 * b0 + c11 * b1 + c12 * b2) * inv,
        (c02 * b0 + c12 * b1 + c22 * b2) * inv,
    ];
}

export function computeUnitThicknessOffset(fns: readonly Vec3[]): [number, number, number] {
    if (fns.length === 0) return [0, -1, 0];
    if (fns.length === 1) {
        const [nx, ny, nz] = fns[0]!;
        return [-nx, -ny, -nz];
    }
    if (fns.length === 2) {
        const [a0, a1, a2] = fns[0]!;
        const [b0, b1, b2] = fns[1]!;
        const denom = 1 + (a0 * b0 + a1 * b1 + a2 * b2);
        if (denom > 0.12) {
            const s = -1 / denom;
            const ux = (a0 + b0) * s, uy = (a1 + b1) * s, uz = (a2 + b2) * s;
            const mag = Math.hypot(ux, uy, uz);
            const cap = mag > 2.2 ? 2.2 / mag : 1;
            return [ux * cap, uy * cap, uz * cap];
        }
    }
    let g00 = 0, g01 = 0, g02 = 0, g11 = 0, g12 = 0, g22 = 0;
    let r0 = 0, r1 = 0, r2 = 0;
    for (const [nx, ny, nz] of fns) {
        g00 += nx * nx;
        g01 += nx * ny;
        g02 += nx * nz;
        g11 += ny * ny;
        g12 += ny * nz;
        g22 += nz * nz;
        r0 -= nx;
        r1 -= ny;
        r2 -= nz;
    }
    const detG = g00 * (g11 * g22 - g12 * g12) - g01 * (g01 * g22 - g12 * g02) + g02 * (g01 * g12 - g11 * g02);
    if (detG >= 0.02) {
        const exact3 = solve3x3Sym(g00, g01, g02, g11, g12, g22, r0, r1, r2);
        if (exact3) {
            const mag = Math.hypot(exact3[0], exact3[1], exact3[2]);
            if (mag > 1e-8 && mag <= 2.0) return exact3;
        }
    }
    let minDot = 2;
    let pairA = fns[0]!;
    let pairB = fns[1]!;
    for (let i = 0; i < fns.length; i++) {
        for (let j = i + 1; j < fns.length; j++) {
            const d = fns[i]![0] * fns[j]![0] + fns[i]![1] * fns[j]![1] + fns[i]![2] * fns[j]![2];
            if (d < minDot) {
                minDot = d;
                pairA = fns[i]!;
                pairB = fns[j]!;
            }
        }
    }
    if (1 + minDot > 0.15) {
        const s = -1 / (1 + minDot);
        const ux = (pairA[0] + pairB[0]) * s, uy = (pairA[1] + pairB[1]) * s, uz = (pairA[2] + pairB[2]) * s;
        const mag = Math.hypot(ux, uy, uz);
        const cap = mag > 2.0 ? 2.0 / mag : 1;
        return [ux * cap, uy * cap, uz * cap];
    }
    let sx = 0, sy = 0, sz = 0;
    for (const fn of fns) {
        sx += fn[0];
        sy += fn[1];
        sz += fn[2];
    }
    const len = Math.hypot(sx, sy, sz);
    return len < 1e-10 ? [0, -1, 0] : [-sx / len, -sy / len, -sz / len];
}

export function buildSharedShellOffsetMap(faces: readonly ShellFace[]): SharedShellOffsets {
    const index = new SpatialVertexIndex();
    const normalsById: Vec3[][] = [];
    for (const f of faces) {
        const fn = computeUnitFaceNormal(f);
        if (!fn) continue;
        for (const p of f) {
            const id = index.intern(p);
            while (normalsById.length <= id) normalsById.push([]);
            addUniqueNormal(normalsById[id]!, fn);
        }
    }
    return { index, offsets: normalsById.map((fns) => computeUnitThicknessOffset(fns)) };
}

export function tryMiteredQuadFrame(
    O0: Vec3,
    O1: Vec3,
    O2: Vec3,
    O3: Vec3,
    frameW: number,
): { frameFaces: ShellFace[]; innerQuad: ShellFace } | null {
    const outer: readonly Vec3[] = [O0, O1, O2, O3];
    const n = computeUnitFaceNormal(outer);
    if (!n) return null;
    const dirs: [number, number, number][] = [];
    const ins: [number, number, number][] = [];
    for (let i = 0; i < 4; i++) {
        const a = outer[i]!;
        const b = outer[(i + 1) % 4]!;
        const ex = b[0] - a[0], ey = b[1] - a[1], ez = b[2] - a[2];
        const elen = Math.hypot(ex, ey, ez);
        if (elen < 1e-6) return null;
        const dx = ex / elen, dy = ey / elen, dz = ez / elen;
        dirs.push([dx, dy, dz]);
        const ix = n[1] * dz - n[2] * dy;
        const iy = n[2] * dx - n[0] * dz;
        const iz = n[0] * dy - n[1] * dx;
        const ilen = Math.hypot(ix, iy, iz);
        if (ilen < 1e-6) return null;
        ins.push([ix / ilen, iy / ilen, iz / ilen]);
    }
    const inner: Vec3[] = [];
    for (let i = 0; i < 4; i++) {
        const prev = (i + 3) % 4;
        const d = dirs[i]!;
        const inCurr = ins[i]!;
        const inPrev = ins[prev]!;
        const denom = d[0] * inPrev[0] + d[1] * inPrev[1] + d[2] * inPrev[2];
        if (Math.abs(denom) < 1e-4) return null;
        const inDot = inCurr[0] * inPrev[0] + inCurr[1] * inPrev[1] + inCurr[2] * inPrev[2];
        const alpha = (frameW * (1 - inDot)) / denom;
        const o = outer[i]!;
        inner.push([o[0] + alpha * d[0] + frameW * inCurr[0], o[1] + alpha * d[1] + frameW * inCurr[1], o[2] + alpha * d[2] + frameW * inCurr[2]]);
    }
    for (let i = 0; i < 4; i++) {
        const a = inner[i]!, b = inner[(i + 1) % 4]!;
        const d = dirs[i]!;
        if ((b[0] - a[0]) * d[0] + (b[1] - a[1]) * d[1] + (b[2] - a[2]) * d[2] < 0.04) return null;
    }
    const [I0, I1, I2, I3] = inner as [Vec3, Vec3, Vec3, Vec3];
    return {
        frameFaces: [[O0, O1, I1, I0], [O1, O2, I2, I1], [O2, O3, I3, I2], [O3, O0, I0, I3]],
        innerQuad: [I0, I1, I2, I3],
    };
}

export function buildMiteredQuadFrame(O0: Vec3, O1: Vec3, O2: Vec3, O3: Vec3, frameW: number): { frameFaces: ShellFace[]; innerQuad: ShellFace } {
    const res = tryMiteredQuadFrame(O0, O1, O2, O3, frameW);
    if (!res) throw new Error("buildMiteredQuadFrame: degenerate or invalid quad frame");
    return res;
}

function distSq3(a: readonly [number, number, number], b: readonly [number, number, number]): number {
    const dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

export function buildIndexedQuadShellGeometry(
    vertices: readonly Vec3[],
    indexedFaces: readonly (readonly number[])[],
    thicknessM: number,
    sharedOffsets?: SharedShellOffsets,
    worldOrigin: Vec3 = [0, 0, 0],
): THREE.BufferGeometry {
    const vertFaceNormals: Vec3[][] = vertices.map(() => []);
    const polys: { ids: readonly number[] }[] = [];
    for (const ids of indexedFaces) {
        if (ids.length < 3) continue;
        const fn = computeUnitFaceNormal(ids.map((id) => vertices[id]!));
        if (!fn) continue;
        polys.push({ ids });
        for (const id of ids) addUniqueNormal(vertFaceNormals[id]!, fn);
    }
    const wallT = Math.max(0.004, thicknessM);
    const innerPos: [number, number, number][] = vertices.map((p, idx) => {
        const sharedIdx = sharedOffsets?.index.find([p[0] + worldOrigin[0], p[1] + worldOrigin[1], p[2] + worldOrigin[2]]);
        const off = sharedIdx !== undefined ? sharedOffsets!.offsets[sharedIdx]! : computeUnitThicknessOffset(vertFaceNormals[idx]!);
        return [p[0] + off[0] * wallT, p[1] + off[1] * wallT, p[2] + off[2] * wallT];
    });
    const positions: number[] = [];
    const normals: number[] = [];
    const emitTri = (a: readonly [number, number, number], b: readonly [number, number, number], c: readonly [number, number, number]) => {
        const e1x = b[0] - a[0], e1y = b[1] - a[1], e1z = b[2] - a[2];
        const e2x = c[0] - a[0], e2y = c[1] - a[1], e2z = c[2] - a[2];
        let nx = e1y * e2z - e1z * e2y;
        let ny = e1z * e2x - e1x * e2z;
        let nz = e1x * e2y - e1y * e2x;
        const len = Math.hypot(nx, ny, nz);
        if (len < 1e-11) return;
        nx /= len;
        ny /= len;
        nz /= len;
        positions.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
        normals.push(nx, ny, nz, nx, ny, nz, nx, ny, nz);
    };
    const stride = Math.max(1, vertices.length);
    const halfEdges = new Set<number>();
    const dirEdges: [number, number][] = [];
    for (const poly of polys) {
        const { ids } = poly;
        if (ids.length === 3) {
            const [i0, i1, i2] = ids as [number, number, number];
            emitTri(vertices[i0]!, vertices[i1]!, vertices[i2]!);
            emitTri(innerPos[i0]!, innerPos[i2]!, innerPos[i1]!);
        } else {
            const [i0, i1, i2, i3] = ids as [number, number, number, number];
            if (distSq3(vertices[i0]!, vertices[i2]!) <= distSq3(vertices[i1]!, vertices[i3]!) + 1e-7) {
                emitTri(vertices[i0]!, vertices[i1]!, vertices[i2]!);
                emitTri(vertices[i0]!, vertices[i2]!, vertices[i3]!);
                emitTri(innerPos[i0]!, innerPos[i2]!, innerPos[i1]!);
                emitTri(innerPos[i0]!, innerPos[i3]!, innerPos[i2]!);
            } else {
                emitTri(vertices[i0]!, vertices[i1]!, vertices[i3]!);
                emitTri(vertices[i1]!, vertices[i2]!, vertices[i3]!);
                emitTri(innerPos[i0]!, innerPos[i3]!, innerPos[i1]!);
                emitTri(innerPos[i1]!, innerPos[i3]!, innerPos[i2]!);
            }
        }
        for (let i = 0; i < ids.length; i++) {
            const u = ids[i]!, v = ids[(i + 1) % ids.length]!;
            if (u === v) continue;
            halfEdges.add(u * stride + v);
            dirEdges.push([u, v]);
        }
    }
    for (const [u, v] of dirEdges) {
        if (halfEdges.has(v * stride + u)) continue;
        emitTri(vertices[u]!, innerPos[u]!, innerPos[v]!);
        emitTri(vertices[u]!, innerPos[v]!, vertices[v]!);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
    geo.computeBoundingBox();
    geo.computeBoundingSphere();
    return geo;
}

export function buildQuadShellGeometry(
    faces: readonly ShellFace[],
    thicknessM: number,
    sharedOffsets?: SharedShellOffsets,
    worldOrigin: Vec3 = [0, 0, 0],
): THREE.BufferGeometry {
    const index = new SpatialVertexIndex();
    const indexedFaces = faces.map((f) => f.map((p) => index.intern(p)));
    return buildIndexedQuadShellGeometry(index.positions, indexedFaces, thicknessM, sharedOffsets, worldOrigin);
}

export function buildQuadShellMesh(
    name: string,
    faces: readonly ShellFace[],
    thicknessM: number,
    mat: THREE.Material,
    _unusedRole?: string,
    sharedOffsets?: SharedShellOffsets,
    worldOrigin: Vec3 = [0, 0, 0],
): THREE.Mesh {
    const geo = buildQuadShellGeometry(faces, thicknessM, sharedOffsets, worldOrigin);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

export function buildArchStripSolid(
    name: string,
    innerZY: readonly [number, number][],
    outerZY: readonly [number, number][],
    xInner: number,
    xOuter: number,
    mat: THREE.Material,
): THREE.Mesh {
    const n = Math.min(innerZY.length, outerZY.length);
    const xMin = Math.min(xInner, xOuter);
    const xMax = Math.max(xInner, xOuter);
    const faces: [Vec3, Vec3, Vec3, Vec3][] = [];
    for (let i = 0; i + 1 < n; i++) {
        const [iz0, iy0] = innerZY[i]!, [iz1, iy1] = innerZY[i + 1]!;
        const [oz0, oy0] = outerZY[i]!, [oz1, oy1] = outerZY[i + 1]!;
        const iMax0: Vec3 = [xMax, iy0, iz0], iMax1: Vec3 = [xMax, iy1, iz1];
        const iMin0: Vec3 = [xMin, iy0, iz0], iMin1: Vec3 = [xMin, iy1, iz1];
        const oMax0: Vec3 = [xMax, oy0, oz0], oMax1: Vec3 = [xMax, oy1, oz1];
        const oMin0: Vec3 = [xMin, oy0, oz0], oMin1: Vec3 = [xMin, oy1, oz1];
        faces.push([iMin0, iMax0, iMax1, iMin1], [oMin1, oMax1, oMax0, oMin0], [iMax0, oMax0, oMax1, iMax1], [oMin0, iMin0, iMin1, oMin1]);
    }
    const [izS, iyS] = innerZY[0]!, [ozS, oyS] = outerZY[0]!;
    faces.push([[xMin, oyS, ozS], [xMax, oyS, ozS], [xMax, iyS, izS], [xMin, iyS, izS]]);
    const [izE, iyE] = innerZY[n - 1]!, [ozE, oyE] = outerZY[n - 1]!;
    faces.push([[xMin, iyE, izE], [xMax, iyE, izE], [xMax, oyE, ozE], [xMin, oyE, ozE]]);

    const positions: number[] = [];
    for (const [a, b, c, d] of faces) {
        positions.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
        positions.push(a[0], a[1], a[2], c[0], c[1], c[2], d[0], d[1], d[2]);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    ensureOutwardWinding(geo);
    geo.computeVertexNormals();
    geo.computeBoundingBox();
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

export interface LoftSection {
    z: number;
    yBot: number;
    yTop: number;
    halfWBot: number;
    halfWTop: number;
}

export function buildLoftedCenterSolid(name: string, s0: LoftSection, s1: LoftSection, mat: THREE.Material): THREE.Mesh {
    const [a, b] = s1.z >= s0.z ? [s0, s1] : [s1, s0];
    const p: Vec3[] = [
        [a.halfWBot, a.yBot, a.z],
        [-a.halfWBot, a.yBot, a.z],
        [-a.halfWTop, a.yTop, a.z],
        [a.halfWTop, a.yTop, a.z],
        [b.halfWBot, b.yBot, b.z],
        [-b.halfWBot, b.yBot, b.z],
        [-b.halfWTop, b.yTop, b.z],
        [b.halfWTop, b.yTop, b.z],
    ];
    const quads: [number, number, number, number][] = [
        [3, 2, 6, 7],
        [0, 4, 5, 1],
        [4, 7, 6, 5],
        [0, 1, 2, 3],
        [0, 3, 7, 4],
        [2, 1, 5, 6],
    ];
    const positions: number[] = [];
    for (const [i0, i1, i2, i3] of quads) {
        const v0 = p[i0]!, v1 = p[i1]!, v2 = p[i2]!, v3 = p[i3]!;
        positions.push(v0[0], v0[1], v0[2], v1[0], v1[1], v1[2], v2[0], v2[1], v2[2]);
        positions.push(v0[0], v0[1], v0[2], v2[0], v2[1], v2[2], v3[0], v3[1], v3[2]);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geo.computeVertexNormals();
    geo.computeBoundingBox();
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

// ============================================================================
// Profiles, Shells & Hardware Primitives
// ============================================================================

export type ProfilePlane = "XY" | "XZ" | "YZ";

function signedArea2D(points: readonly Vec2[]): number {
    return (
        points.reduce((area, point, index) => {
            const next = points[(index + 1) % points.length]!;
            return area + point[0] * next[1] - next[0] * point[1];
        }, 0) / 2
    );
}

function orient2D(points: readonly Vec2[], counterClockwise: boolean): Vec2[] {
    return signedArea2D(points) > 0 === counterClockwise ? [...points] : [...points].reverse();
}

function cleanLoopTuple2D(pts: readonly Vec2[], eps = 1e-6): Vec2[] {
    const out: Vec2[] = [];
    const eps2 = eps * eps;
    for (const [x, y] of pts) {
        if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
        const prev = out[out.length - 1];
        if (!prev || (x - prev[0]) ** 2 + (y - prev[1]) ** 2 > eps2) out.push([x, y]);
    }
    while (out.length > 2) {
        const last = out[out.length - 1]!;
        const first = out[0]!;
        if ((last[0] - first[0]) ** 2 + (last[1] - first[1]) ** 2 <= eps2) out.pop();
        else break;
    }
    return out;
}

export function roundedRectProfile(
    width: number,
    height: number,
    radius = Math.min(width, height) * 0.14,
    center: Vec2 = [0, 0],
    arcSegs = 3,
): Vec2[] {
    const hw = width * 0.5;
    const hh = height * 0.5;
    const rect: Vec2[] = [
        [center[0] - hw, center[1] - hh],
        [center[0] + hw, center[1] - hh],
        [center[0] + hw, center[1] + hh],
        [center[0] - hw, center[1] + hh],
    ];
    return radius > 1e-4 ? filletPolygon2D(rect, radius, arcSegs) : rect;
}

export function ellipseProfile(radiusX: number, radiusY: number, center: Vec2 = [0, 0], segments = 24): Vec2[] {
    const count = Math.max(6, Math.round(segments));
    return Array.from({ length: count }, (_, i) => {
        const a = (i / count) * Math.PI * 2;
        return [center[0] + Math.cos(a) * radiusX, center[1] + Math.sin(a) * radiusY] as Vec2;
    });
}

export function evaluateNaca4(m: number, p: number, t: number, uRaw: number): { yc: number; dyc: number; yt: number } {
    const u = THREE.MathUtils.clamp(uRaw, 0, 1);
    const yt = 5 * t * (0.2969 * Math.sqrt(u) - 0.126 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1015 * u * u * u * u);
    if (m <= 1e-6 || p <= 1e-4 || p >= 0.9999) return { yc: 0, dyc: 0, yt };
    if (u < p) {
        return { yc: (m / (p * p)) * (2 * p * u - u * u), dyc: ((2 * m) / (p * p)) * (p - u), yt };
    }
    const denom = (1 - p) * (1 - p);
    return { yc: (m / denom) * (1 - 2 * p + 2 * p * u - u * u), dyc: ((2 * m) / denom) * (p - u), yt };
}

export function naca00Profile(chord: number, thicknessRatio = 0.12, samplesPerSide = 10, leadX = -chord * 0.5): Vec2[] {
    const n = Math.max(4, Math.round(samplesPerSide));
    const upper: Vec2[] = [];
    const lower: Vec2[] = [];
    for (let i = 0; i <= n; i += 1) {
        const beta = (i / n) * Math.PI;
        const u = 0.5 * (1 - Math.cos(beta));
        const rawYt =
            5 *
            thicknessRatio *
            chord *
            (0.2969 * Math.sqrt(u) - 0.126 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);
        const yt = i > 0 && i < n ? Math.max(rawYt, 0.0015) : rawYt;
        const x = leadX + (1 - u) * chord;
        upper.push([x, yt]);
        if (i > 0 && i < n) lower.unshift([x, -yt]);
    }
    return [...upper, ...lower];
}

function pointOnPlane(point: Vec2, depth: number, plane: ProfilePlane): Vec3 {
    if (plane === "XZ") return [point[0], depth, -point[1]];
    if (plane === "YZ") return [depth, point[0], point[1]];
    return [point[0], point[1], depth];
}

function insetConvexOrGentleLoop(ccwLoop: readonly Vec2[], insetM: number): Vec2[] | null {
    const n = ccwLoop.length;
    if (n < 3 || !(insetM > 1e-5)) return null;
    let minEdge = Infinity;
    for (let i = 0; i < n; i += 1) {
        const a = ccwLoop[i]!, b = ccwLoop[(i + 1) % n]!;
        minEdge = Math.min(minEdge, Math.hypot(b[0] - a[0], b[1] - a[1]));
    }
    if (insetM > minEdge * 0.36) return null;
    const result: Vec2[] = [];
    for (let i = 0; i < n; i += 1) {
        const prev = ccwLoop[(i - 1 + n) % n]!, curr = ccwLoop[i]!, next = ccwLoop[(i + 1) % n]!;
        const e0x = curr[0] - prev[0], e0y = curr[1] - prev[1];
        const e1x = next[0] - curr[0], e1y = next[1] - curr[1];
        const l0 = Math.hypot(e0x, e0y), l1 = Math.hypot(e1x, e1y);
        if (l0 < 1e-6 || l1 < 1e-6) return null;
        const n0x = -e0y / l0, n0y = e0x / l0;
        const n1x = -e1y / l1, n1y = e1x / l1;
        let bx = n0x + n1x, by = n0y + n1y;
        const bLen = Math.hypot(bx, by);
        if (bLen < 1e-4) {
            bx = n0x;
            by = n0y;
        } else {
            bx /= bLen;
            by /= bLen;
        }
        const denom = Math.max(0.45, bx * n0x + by * n0y);
        const scale = Math.min(insetM * 1.8, insetM / denom);
        result.push([curr[0] + bx * scale, curr[1] + by * scale]);
    }
    return signedArea2D(result) <= 1e-7 ? null : result;
}

export function extrudeProfileGeometry(
    contour: readonly Vec2[],
    holes: readonly (readonly Vec2[])[] = [],
    depthM = 0.05,
    plane: ProfilePlane = "XY",
    offsetM = 0,
    options?: SharedCadOptions,
): THREE.BufferGeometry {
    if (contour.length < 3 || !Number.isFinite(depthM) || !(depthM > 0) || !Number.isFinite(offsetM)) {
        throw new Error("Profile needs three points and finite positive depth");
    }
    const filleted =
        options?.cornerRadiusM && options.cornerRadiusM > 1e-4
            ? filletPolygon2D(contour, options.cornerRadiusM, options.cornerSegs ?? 3)
            : cleanLoopTuple2D(contour);
    const outer = orient2D(filleted.length >= 3 ? filleted : contour, true);
    const inner = holes.map((hole) => orient2D(cleanLoopTuple2D(hole), false));
    const requestedBevel = options?.bevelM ?? 0;
    const bevel = inner.length === 0 && requestedBevel > 1e-4 ? Math.min(requestedBevel, depthM * 0.34) : 0;
    const insetOuter = bevel > 0 ? insetConvexOrGentleLoop(outer, bevel) : null;
    const triangles: [Vec3, Vec3, Vec3][] = [];

    if (insetOuter && insetOuter.length === outer.length) {
        const cap = THREE.ShapeUtils.triangulateShape(insetOuter.map((p) => new THREE.Vector2(p[0], p[1])), []);
        const zMin = offsetM - depthM * 0.5;
        const zMinIn = zMin + bevel;
        const zMaxIn = offsetM + depthM * 0.5 - bevel;
        const zMax = offsetM + depthM * 0.5;
        const ringLowCap = insetOuter.map((p) => pointOnPlane(p, zMin, plane));
        const ringLowBody = outer.map((p) => pointOnPlane(p, zMinIn, plane));
        const ringHighBody = outer.map((p) => pointOnPlane(p, zMaxIn, plane));
        const ringHighCap = insetOuter.map((p) => pointOnPlane(p, zMax, plane));
        for (const [a, b, c] of cap) {
            triangles.push([ringLowCap[a!]!, ringLowCap[c!]!, ringLowCap[b!]!]);
            triangles.push([ringHighCap[a!]!, ringHighCap[b!]!, ringHighCap[c!]!]);
        }
        const n = outer.length;
        for (let i = 0; i < n; i += 1) {
            const j = (i + 1) % n;
            triangles.push([ringLowCap[i]!, ringLowCap[j]!, ringLowBody[j]!], [ringLowCap[i]!, ringLowBody[j]!, ringLowBody[i]!]);
            if (zMaxIn - zMinIn > 1e-6) {
                triangles.push([ringLowBody[i]!, ringLowBody[j]!, ringHighBody[j]!], [ringLowBody[i]!, ringHighBody[j]!, ringHighBody[i]!]);
            }
            triangles.push([ringHighBody[i]!, ringHighBody[j]!, ringHighCap[j]!], [ringHighBody[i]!, ringHighCap[j]!, ringHighCap[i]!]);
        }
    } else {
        const cap = THREE.ShapeUtils.triangulateShape(
            outer.map((point) => new THREE.Vector2(...point)),
            inner.map((hole) => hole.map((point) => new THREE.Vector2(...point))),
        );
        const rings = [outer, ...inner];
        const flat = rings.flat();
        const low = flat.map((point) => pointOnPlane(point, offsetM - depthM / 2, plane));
        const high = flat.map((point) => pointOnPlane(point, offsetM + depthM / 2, plane));
        for (const [a, b, c] of cap) {
            triangles.push([low[a!]!, low[c!]!, low[b!]!]);
            triangles.push([high[a!]!, high[b!]!, high[c!]!]);
        }
        let base = 0;
        for (const ring of rings) {
            for (let index = 0; index < ring.length; index += 1) {
                const a = base + index;
                const b = base + ((index + 1) % ring.length);
                triangles.push([low[a]!, low[b]!, high[b]!], [low[a]!, high[b]!, high[a]!]);
            }
            base += ring.length;
        }
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

function unitThicknessOffsetAvg(normals: readonly Vec3[]): Vec3 {
    if (normals.length === 0) return [0, -1, 0];
    const sum = normals.reduce((value, normal) => value.add(new THREE.Vector3(...normal)), new THREE.Vector3());
    if (sum.lengthSq() < 1e-20) return [0, -1, 0];
    sum.normalize();
    const averageDot =
        normals.reduce((total, normal) => total + Math.max(0.35, sum.dot(new THREE.Vector3(...normal))), 0) / normals.length;
    const miter = Math.min(1.85, 1 / Math.max(0.45, averageDot));
    return [-sum.x * miter, -sum.y * miter, -sum.z * miter];
}

export function buildLatticeShellOffsetMap(faces: readonly ShellFace[]): Map<string, Vec3> {
    const normals = new Map<string, Vec3[]>();
    for (const face of faces) {
        const normal = faceNormal(face);
        if (!normal) continue;
        for (const point of face) {
            const key = vertexKey(point);
            const list = normals.get(key) ?? [];
            addUniqueNormal(list, normal);
            normals.set(key, list);
        }
    }
    return new Map([...normals].map(([key, value]) => [key, unitThicknessOffsetAvg(value)]));
}

export function buildLatticeQuadShellGeometry(
    faces: readonly ShellFace[],
    thicknessM: number,
    sharedOffsets?: ReadonlyMap<string, Vec3>,
    worldOrigin: Vec3 = [0, 0, 0],
    options?: SharedCadOptions,
): THREE.BufferGeometry {
    const outer: Vec3[] = [];
    const vertexNormals: Vec3[][] = [];
    const byKey = new Map<string, number>();
    const polygons: number[][] = [];
    const indexFor = (point: Vec3): number => {
        const key = vertexKey(point);
        const existing = byKey.get(key);
        if (existing !== undefined) return existing;
        const index = outer.length;
        outer.push(point);
        vertexNormals.push([]);
        byKey.set(key, index);
        return index;
    };
    for (const face of faces) {
        const ids = face.map(indexFor);
        const normal = faceNormal(face);
        if (!normal) continue;
        polygons.push(ids);
        ids.forEach((id) => addUniqueNormal(vertexNormals[id]!, normal));
    }
    const thickness = Math.max(0.001, thicknessM);
    const inner = outer.map((point, index) => {
        const key = vertexKey([point[0] + worldOrigin[0], point[1] + worldOrigin[1], point[2] + worldOrigin[2]]);
        const offset = sharedOffsets?.get(key) ?? unitThicknessOffsetAvg(vertexNormals[index]!);
        return [point[0] + offset[0] * thickness, point[1] + offset[1] * thickness, point[2] + offset[2] * thickness] as Vec3;
    });
    const triangles: [Vec3, Vec3, Vec3][] = [];
    const edges: [number, number][] = [];
    const directed = new Set<string>();
    const ab = new THREE.Vector3();
    const ac = new THREE.Vector3();
    const emit = (a: Vec3, b: Vec3, c: Vec3): void => {
        ab.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
        ac.set(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
        if (ab.cross(ac).lengthSq() > 1e-20) triangles.push([a, b, c]);
    };
    const split = (ids: number[], points: Vec3[], reverse: boolean): void => {
        const order = reverse ? [...ids].reverse() : ids;
        if (order.length === 3) {
            emit(points[order[0]!]!, points[order[1]!]!, points[order[2]!]!);
            return;
        }
        const [a, b, c, d] = order as [number, number, number, number];
        if (distSq3(points[a]!, points[c]!) <= distSq3(points[b]!, points[d]!) + 1e-7) {
            emit(points[a]!, points[b]!, points[c]!);
            emit(points[a]!, points[c]!, points[d]!);
        } else {
            emit(points[a]!, points[b]!, points[d]!);
            emit(points[b]!, points[c]!, points[d]!);
        }
    };
    for (const ids of polygons) {
        split(ids, outer, false);
        split(ids, inner, true);
        for (let index = 0; index < ids.length; index += 1) {
            const from = ids[index]!;
            const to = ids[(index + 1) % ids.length]!;
            if (from === to) continue;
            edges.push([from, to]);
            directed.add(`${from}:${to}`);
        }
    }
    for (const [from, to] of edges) {
        if (directed.has(`${to}:${from}`)) continue;
        emit(outer[from]!, inner[from]!, inner[to]!);
        emit(outer[from]!, inner[to]!, outer[to]!);
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

function triangleSignedVolume6(a: Vec3, b: Vec3, c: Vec3): number {
    return a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
}

export interface LoftedSolidOptions extends SharedCadOptions {
    capStart?: boolean;
    capEnd?: boolean;
}

export function buildLoftedSolid(rings: readonly (readonly Vec3[])[], options?: LoftedSolidOptions): THREE.BufferGeometry {
    if (rings.length < 2) throw new Error("Lofted solid requires at least two cross-section rings");
    const ringLen = rings[0]!.length;
    if (ringLen < 3 || rings.some((r) => r.length !== ringLen)) {
        throw new Error("All lofted solid rings must share the same vertex count >= 3");
    }
    const capStart = options?.capStart !== false;
    const capEnd = options?.capEnd !== false;
    const triangles: [Vec3, Vec3, Vec3][] = [];
    const pushValid = (target: [Vec3, Vec3, Vec3][], a: Vec3, b: Vec3, c: Vec3): void => {
        const abx = b[0] - a[0], aby = b[1] - a[1], abz = b[2] - a[2];
        const acx = c[0] - a[0], acy = c[1] - a[1], acz = c[2] - a[2];
        const nx = aby * acz - abz * acy;
        const ny = abz * acx - abx * acz;
        const nz = abx * acy - aby * acx;
        if (nx * nx + ny * ny + nz * nz > 1e-20) target.push([a, b, c]);
    };
    for (let s = 0; s + 1 < rings.length; s += 1) {
        const r0 = rings[s]!;
        const r1 = rings[s + 1]!;
        for (let i = 0; i < ringLen; i += 1) {
            const j = (i + 1) % ringLen;
            pushValid(triangles, r0[i]!, r0[j]!, r1[j]!);
            pushValid(triangles, r0[i]!, r1[j]!, r1[i]!);
        }
    }
    const buildCapFan = (ring: readonly Vec3[], reverse: boolean): [Vec3, Vec3, Vec3][] => {
        const fan: [Vec3, Vec3, Vec3][] = [];
        let rx = 0, ry = 0, rz = 0;
        for (const p of ring) {
            rx += p[0];
            ry += p[1];
            rz += p[2];
        }
        const center: Vec3 = [rx / ring.length, ry / ring.length, rz / ring.length];
        for (let i = 0; i < ring.length; i += 1) {
            const j = (i + 1) % ring.length;
            if (reverse) pushValid(fan, center, ring[j]!, ring[i]!);
            else pushValid(fan, center, ring[i]!, ring[j]!);
        }
        return fan;
    };
    const startCapTris = buildCapFan(rings[0]!, true);
    const endCapTris = buildCapFan(rings[rings.length - 1]!, false);
    let signedVol6 = 0;
    for (const tri of triangles) signedVol6 += triangleSignedVolume6(tri[0], tri[1], tri[2]);
    for (const tri of startCapTris) signedVol6 += triangleSignedVolume6(tri[0], tri[1], tri[2]);
    for (const tri of endCapTris) signedVol6 += triangleSignedVolume6(tri[0], tri[1], tri[2]);
    if (capStart) triangles.push(...startCapTris);
    if (capEnd) triangles.push(...endCapTris);
    if (signedVol6 < 0) {
        for (let i = 0; i < triangles.length; i += 1) {
            const tri = triangles[i]!;
            triangles[i] = [tri[0], tri[2], tri[1]];
        }
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

export interface CamberedSailOptions {
    tack: Vec3;
    clew: Vec3;
    head: Vec3;
    peak?: Vec3;
    camberM: number;
    billowDir?: Vec3;
    roachM?: number;
    cols?: number;
    rows?: number;
    thicknessM?: number;
    cad?: SharedCadOptions;
}

export function buildCamberedSailGeometry(opts: CamberedSailOptions): THREE.BufferGeometry {
    const cols = Math.max(3, Math.round(opts.cols ?? 7));
    const rows = Math.max(4, Math.round(opts.rows ?? 9));
    const thickness = opts.thicknessM ?? 0.008;
    const roach = opts.roachM ?? 0.06;
    const pTack = new THREE.Vector3(...opts.tack);
    const pClew = new THREE.Vector3(...opts.clew);
    const pHead = new THREE.Vector3(...opts.head);
    const pPeak = opts.peak ? new THREE.Vector3(...opts.peak) : null;
    const baseNormal = new THREE.Vector3().subVectors(pClew, pTack).cross(new THREE.Vector3().subVectors(pHead, pTack));
    if (baseNormal.lengthSq() < 1e-10) baseNormal.set(1, 0, 0);
    baseNormal.normalize();
    const billow = opts.billowDir ? new THREE.Vector3(...opts.billowDir).normalize() : baseNormal;
    const evalPoint = (u: number, v: number): Vec3 => {
        const luff = new THREE.Vector3().lerpVectors(pTack, pHead, v);
        const leech = pPeak ? new THREE.Vector3().lerpVectors(pClew, pPeak, v) : new THREE.Vector3().lerpVectors(pClew, pHead, v);
        const chordVec = new THREE.Vector3().subVectors(leech, luff);
        const chordLen = chordVec.length();
        const p = new THREE.Vector3().lerpVectors(luff, leech, u);
        if (roach !== 0 && chordLen > 1e-3 && u > 0.5) {
            p.addScaledVector(chordVec.normalize(), roach * Math.sin(Math.PI * v) * Math.max(0, (u - 0.5) * 2));
        }
        const uDraft = u <= 0.38 ? Math.sin(((u / 0.38) * Math.PI) / 2) : Math.cos((((u - 0.38) / 0.62) * Math.PI) / 2);
        const vEnv = pPeak
            ? 0.35 + 0.65 * Math.sin(Math.PI * v)
            : Math.pow(Math.sin(Math.PI * Math.min(0.98, v * 0.92 + 0.04)), 0.72) * (1 - 0.55 * v);
        p.addScaledVector(billow, opts.camberM * uDraft * vEnv);
        return [p.x, p.y, p.z];
    };
    const grid: Vec3[][] = [];
    for (let r = 0; r <= rows; r += 1) {
        const v = r / rows;
        if (!pPeak && r === rows) {
            grid.push([evalPoint(0, 1)]);
            continue;
        }
        const rowPts: Vec3[] = [];
        for (let c = 0; c <= cols; c += 1) rowPts.push(evalPoint(c / cols, v));
        grid.push(rowPts);
    }
    const faces: ShellFace[] = [];
    for (let r = 0; r < rows; r += 1) {
        const lower = grid[r]!;
        const upper = grid[r + 1]!;
        if (upper.length === 1) {
            const apex = upper[0]!;
            for (let c = 0; c < cols; c += 1) faces.push([lower[c]!, lower[c + 1]!, apex]);
        } else {
            for (let c = 0; c < cols; c += 1) faces.push([lower[c]!, lower[c + 1]!, upper[c + 1]!, upper[c]!]);
        }
    }
    return buildLatticeQuadShellGeometry(faces, thickness, undefined, [0, 0, 0], opts.cad);
}

export function makeChamferBox(size: Vec3, bevelM?: number, options?: SharedCadOptions): THREE.BufferGeometry {
    const [w, h, d] = size;
    if (!(w > 0 && h > 0 && d > 0)) throw new Error("ChamferBox dimensions must be positive");
    const minDim = Math.min(w, h, d);
    const minB = Math.min(0.0015, minDim * 0.12);
    const b = THREE.MathUtils.clamp(bevelM ?? options?.bevelM ?? minDim * 0.11, minB, minDim * 0.34);
    const hw = w * 0.5, hh = h * 0.5, hd = d * 0.5;
    const octRing = (rx: number, ry: number, c: number, z: number): Vec3[] => {
        const xIn = Math.max(1e-4, rx - c);
        const yIn = Math.max(1e-4, ry - c);
        return [
            [-xIn, -ry, z],
            [xIn, -ry, z],
            [rx, -yIn, z],
            [rx, yIn, z],
            [xIn, ry, z],
            [-xIn, ry, z],
            [-rx, yIn, z],
            [-rx, -yIn, z],
        ];
    };
    const endRx = Math.max(2e-4, hw - b);
    const endRy = Math.max(2e-4, hh - b);
    const endC = Math.min(b * 0.5, Math.min(endRx, endRy) * 0.45);
    const zIn = Math.max(0, hd - b);
    const rings: Vec3[][] =
        zIn > 1e-5
            ? [octRing(endRx, endRy, endC, -hd), octRing(hw, hh, b, -zIn), octRing(hw, hh, b, zIn), octRing(endRx, endRy, endC, hd)]
            : [octRing(endRx, endRy, endC, -hd), octRing(hw, hh, b, 0), octRing(endRx, endRy, endC, hd)];
    const geo = buildLoftedSolid(rings, options);
    if (!options?.rotate && !options?.translate) {
        declarePrimitive(geo, { type: "box", size: [w, h, d] });
    }
    return geo;
}

export function makeTaperedStrut(
    start: Vec3,
    end: Vec3,
    startRadius: number,
    endRadius = startRadius,
    sides = 10,
    options?: SharedCadOptions,
): THREE.BufferGeometry {
    if (!Number.isInteger(sides) || sides < 3 || !Number.isFinite(startRadius) || !(startRadius > 0) || !Number.isFinite(endRadius) || !(endRadius > 0)) {
        throw new Error("Strut requires finite positive radii and at least three integer sides");
    }
    const origin = new THREE.Vector3(...start);
    const axis = new THREE.Vector3(...end).sub(origin);
    if (axis.lengthSq() < 1e-12) throw new Error("Strut endpoints must be distinct");
    axis.normalize();
    const reference = Math.abs(axis.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
    const u = new THREE.Vector3().crossVectors(reference, axis).normalize();
    const v = new THREE.Vector3().crossVectors(axis, u).normalize();
    const ring = (center: THREE.Vector3, radius: number): Vec3[] =>
        Array.from({ length: sides }, (_, index) => {
            const angle = (index / sides) * Math.PI * 2;
            const point = center.clone().addScaledVector(u, Math.cos(angle) * radius).addScaledVector(v, Math.sin(angle) * radius);
            return [point.x, point.y, point.z];
        });
    const lower = ring(origin, startRadius);
    const upper = ring(new THREE.Vector3(...end), endRadius);
    const triangles: [Vec3, Vec3, Vec3][] = [];
    for (let index = 0; index < sides; index += 1) {
        const next = (index + 1) % sides;
        triangles.push([lower[index]!, lower[next]!, upper[next]!], [lower[index]!, upper[next]!, upper[index]!]);
        triangles.push([start, lower[next]!, lower[index]!]);
        triangles.push([end, upper[index]!, upper[next]!]);
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

function signedVolume6Tris(triangles: readonly [Vec3, Vec3, Vec3][]): number {
    let vol = 0;
    for (const [a, b, c] of triangles) vol += triangleSignedVolume6(a, b, c);
    return vol;
}

export function makeLathe(profile: readonly Vec2[], sides = 16, options?: SharedCadOptions): THREE.BufferGeometry {
    if (profile.length < 2 || !Number.isInteger(sides) || sides < 3) throw new Error("Lathe profile and sides are too small");
    const rings = profile.map(([radius, height]) => {
        if (!Number.isFinite(radius) || !(radius >= 0) || !Number.isFinite(height)) {
            throw new Error("Lathe radii must be finite and nonnegative");
        }
        if (radius < 1e-9) return [[0, height, 0] as Vec3];
        return Array.from({ length: sides }, (_, index) => {
            const angle = (index / sides) * Math.PI * 2;
            return [Math.cos(angle) * radius, height, Math.sin(angle) * radius] as Vec3;
        });
    });
    const triangles: [Vec3, Vec3, Vec3][] = [];
    for (let row = 0; row + 1 < rings.length; row += 1) {
        const lower = rings[row]!;
        const upper = rings[row + 1]!;
        if (lower.length === 1 && upper.length === 1) continue;
        for (let index = 0; index < sides; index += 1) {
            const next = (index + 1) % sides;
            if (lower.length === 1) triangles.push([lower[0]!, upper[index]!, upper[next]!]);
            else if (upper.length === 1) triangles.push([lower[index]!, upper[0]!, lower[next]!]);
            else triangles.push([lower[index]!, upper[index]!, upper[next]!], [lower[index]!, upper[next]!, lower[next]!]);
        }
    }
    if (signedVolume6Tris(triangles) < 0) {
        for (let i = 0; i < triangles.length; i += 1) {
            const [a, b, c] = triangles[i]!;
            triangles[i] = [a, c, b];
        }
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

export function makeRing(
    outerRadius: number,
    innerRadius: number,
    depth: number,
    sides = 18,
    options?: SharedCadOptions,
): THREE.BufferGeometry {
    if (
        !Number.isFinite(outerRadius) ||
        !Number.isFinite(innerRadius) ||
        !Number.isFinite(depth) ||
        !(outerRadius > innerRadius && innerRadius > 0 && depth > 0) ||
        !Number.isInteger(sides) ||
        sides < 3
    ) {
        throw new Error("Ring radii, depth, or sides are invalid");
    }
    const points = Array.from({ length: sides }, (_, index) => {
        const angle = (index / sides) * Math.PI * 2;
        return [Math.cos(angle), Math.sin(angle)] as Vec2;
    });
    const outer = points.map(([x, y]) => [x * outerRadius, y * outerRadius] as Vec2);
    const inner = points.map(([x, y]) => [x * innerRadius, y * innerRadius] as Vec2);
    return extrudeProfileGeometry(outer, [inner], depth, "XY", 0, options);
}

export function makeSweptTube(
    points: readonly Vec3[],
    radius: number,
    opts?: { tubularSegments?: number; radialSegments?: number; closed?: boolean; cad?: SharedCadOptions },
): THREE.BufferGeometry {
    if (points.length < 2 || !(radius > 0)) throw new Error("Swept tube requires >= 2 points and positive radius");
    const radial = Math.max(5, Math.round(opts?.radialSegments ?? 8));
    const tubular = Math.max(points.length * 3, Math.round(opts?.tubularSegments ?? Math.max(12, points.length * 5)));
    const closed = opts?.closed ?? false;
    const curve = new THREE.CatmullRomCurve3(points.map((p) => new THREE.Vector3(p[0], p[1], p[2])), closed, "centripetal");
    const centers: THREE.Vector3[] = [];
    const tangents: THREE.Vector3[] = [];
    for (let i = 0; i <= tubular; i += 1) {
        const t = i / tubular;
        centers.push(curve.getPointAt(t));
        tangents.push(curve.getTangentAt(t).normalize());
    }
    const normals: THREE.Vector3[] = [];
    const binormals: THREE.Vector3[] = [];
    const t0 = tangents[0]!;
    const refAxis = Math.abs(t0.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
    const n0 = new THREE.Vector3().crossVectors(refAxis, t0).normalize();
    normals.push(n0);
    binormals.push(new THREE.Vector3().crossVectors(t0, n0).normalize());

    const rotQ = new THREE.Quaternion();
    for (let i = 1; i <= tubular; i += 1) {
        const prevT = tangents[i - 1]!, currT = tangents[i]!, prevN = normals[i - 1]!;
        rotQ.setFromUnitVectors(prevT, currT);
        const currN = prevN.clone().applyQuaternion(rotQ);
        currN.addScaledVector(currT, -currN.dot(currT)).normalize();
        normals.push(currN);
        binormals.push(new THREE.Vector3().crossVectors(currT, currN).normalize());
    }
    if (closed) {
        const nEnd = normals[tubular]!, b0 = binormals[0]!;
        const twistAngle = Math.atan2(nEnd.dot(b0), nEnd.dot(n0));
        if (Math.abs(twistAngle) > 1e-6) {
            const twistQ = new THREE.Quaternion();
            for (let i = 1; i <= tubular; i += 1) {
                twistQ.setFromAxisAngle(tangents[i]!, -twistAngle * (i / tubular));
                normals[i]!.applyQuaternion(twistQ).normalize();
                binormals[i]!.crossVectors(tangents[i]!, normals[i]!).normalize();
            }
        }
    }
    const ringCount = closed ? tubular : tubular + 1;
    const rings: Vec3[][] = [];
    for (let i = 0; i < ringCount; i += 1) {
        const center = centers[i]!, n = normals[i]!, b = binormals[i]!;
        const ring: Vec3[] = [];
        for (let j = 0; j < radial; j += 1) {
            const a = (j / radial) * Math.PI * 2;
            const ca = Math.cos(a) * radius, sa = Math.sin(a) * radius;
            ring.push([center.x + n.x * ca + b.x * sa, center.y + n.y * ca + b.y * sa, center.z + n.z * ca + b.z * sa]);
        }
        rings.push(ring);
    }
    const triangles: [Vec3, Vec3, Vec3][] = [];
    for (let s = 0; s < tubular; s += 1) {
        const r0 = rings[s]!, r1 = rings[(s + 1) % ringCount]!;
        for (let j = 0; j < radial; j += 1) {
            const k = (j + 1) % radial;
            triangles.push([r0[j]!, r0[k]!, r1[k]!], [r0[j]!, r1[k]!, r1[j]!]);
        }
    }
    if (!closed) {
        const cStart = centers[0]!, cEnd = centers[tubular]!;
        const startPt: Vec3 = [cStart.x, cStart.y, cStart.z];
        const endPt: Vec3 = [cEnd.x, cEnd.y, cEnd.z];
        const rStart = rings[0]!, rEnd = rings[ringCount - 1]!;
        for (let j = 0; j < radial; j += 1) {
            const k = (j + 1) % radial;
            triangles.push([startPt, rStart[k]!, rStart[j]!]);
            triangles.push([endPt, rEnd[j]!, rEnd[k]!]);
        }
    }
    if (signedVolume6Tris(triangles) < 0) {
        for (let i = 0; i < triangles.length; i += 1) {
            const [a, b, c] = triangles[i]!;
            triangles[i] = [a, c, b];
        }
    }
    return finalizeCadGeometry(geometryFromTriangles(triangles, opts?.cad?.snapToLattice !== false), opts?.cad);
}

export interface NacaFoilOptions {
    rootChord: number;
    tipChord: number;
    span: number;
    thicknessRatio?: number;
    sweepM?: number;
    cantM?: number;
    spanSteps?: number;
    chordSamples?: number;
    upward?: boolean;
    cad?: SharedCadOptions;
}

export function makeNacaFoil(opts: NacaFoilOptions): THREE.BufferGeometry {
    const steps = Math.max(2, Math.round(opts.spanSteps ?? 5));
    const samples = Math.max(6, Math.round(opts.chordSamples ?? 9));
    const tRatio = opts.thicknessRatio ?? 0.12;
    const sweep = opts.sweepM ?? 0;
    const cant = opts.cantM ?? 0;
    const dirY = opts.upward ? 1 : -1;
    const rings: Vec3[][] = [];
    for (let s = 0; s <= steps; s += 1) {
        const v = s / steps;
        const tipEase = v > 0.85 ? 1 - 0.32 * ((v - 0.85) / 0.15) ** 2 : 1;
        const chord = THREE.MathUtils.lerp(opts.rootChord, opts.tipChord, v) * tipEase;
        const thick = tRatio * (1 - 0.2 * v);
        const y = dirY * opts.span * v;
        const zShift = -sweep * (v * (0.65 + 0.35 * v));
        const xShift = cant * v;
        const section = naca00Profile(chord, thick, samples, -chord * 0.5);
        rings.push(section.map(([zLocal, xHalf]) => [xShift + xHalf, y, zShift + zLocal] as Vec3));
    }
    return buildLoftedSolid(rings, opts.cad);
}

export function boxPart(
    name: string,
    size: [number, number, number],
    pos: [number, number, number],
    material: THREE.Material,
    flatShading = true,
): THREE.Mesh {
    const minDim = Math.min(size[0], size[1], size[2]);
    const bevel = Math.min(0.004, Math.max(0.0005, minDim * 0.08));
    const geo = makeChamferBox(size, bevel, {
        snapToLattice: false,
        flatShading,
        forceBoxUVs: true,
        uvTileM: 0.55,
    });
    declarePrimitive(geo, { type: "box", size: [size[0], size[1], size[2]] });
    const mesh = new THREE.Mesh(geo, material);
    mesh.name = name;
    mesh.position.set(pos[0], pos[1], pos[2]);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

export function makeSocket(name: string, pos: readonly [number, number, number]): THREE.Object3D {
    const o = new THREE.Object3D();
    o.name = name;
    o.position.set(pos[0], pos[1], pos[2]);
    return o;
}

export function extrudeProfile(
    name: string,
    outer: readonly Vec2[],
    holes: readonly (readonly Vec2[] | HoleSpec2D)[],
    basis: PlaneBasis3D,
    depthM: number,
    material: THREE.Material,
    opts?: ExtrudePlaneOptions & { cornerRadiusM?: number; cornerSegs?: number; flatShading?: boolean },
): THREE.Mesh {
    const contour = opts?.cornerRadiusM && opts.cornerRadiusM > 1e-4 ? filletPolygon2D(outer, opts.cornerRadiusM, opts.cornerSegs ?? 2) : outer;
    const shape = createShapeFromContours2D(contour, holes);
    const mesh = buildExtrudedShapeMesh(name, shape, basis, depthM, material, opts);
    mesh.geometry = finalizeGeometry(mesh.geometry, { flatShading: opts?.flatShading ?? true, forceBoxUVs: true });
    return mesh;
}

export function filletedPlate(
    name: string,
    size: [number, number, number],
    pos: [number, number, number],
    material: THREE.Material,
    filletFrac = 0.18,
    flatShading = true,
): THREE.Mesh {
    const [w, h, d] = size;
    const hw = w * 0.5, hh = h * 0.5;
    const r = Math.min(hw, hh) * THREE.MathUtils.clamp(filletFrac, 0.02, 0.45);
    return extrudeProfile(
        name,
        [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]],
        [],
        makePlaneBasis3D([pos[0], pos[1], pos[2]], [1, 0, 0], [0, 1, 0]),
        d,
        material,
        { offsetMode: "centered", cornerRadiusM: r, cornerSegs: 2, flatShading },
    );
}

export function loftSections(
    name: string,
    rear: LoftSection,
    front: LoftSection,
    material: THREE.Material,
    flatShading = true,
): THREE.Mesh {
    const mesh = buildLoftedCenterSolid(name, rear, front, material);
    mesh.geometry = finalizeGeometry(mesh.geometry, { flatShading, forceBoxUVs: true });
    return mesh;
}

export function quadShellPart(
    name: string,
    faces: readonly ShellFace[],
    thicknessM: number,
    material: THREE.Material,
    role = "static_part",
    flatShading = true,
): THREE.Mesh {
    const mesh = buildQuadShellMesh(name, faces, thicknessM, material, role);
    mesh.geometry = finalizeGeometry(mesh.geometry, { flatShading, forceBoxUVs: true });
    return mesh;
}

export function revolvePart(
    name: string,
    profile2D: readonly Vec2[],
    segments: number,
    material: THREE.Material,
    flatShading = true,
): THREE.Mesh {
    const closedProfile: Vec2[] = profile2D.map(([r, y]) => [Math.max(0, r), y]);
    if (closedProfile.length >= 2) {
        const first = closedProfile[0]!;
        const last = closedProfile[closedProfile.length - 1]!;
        const isClosed = Math.hypot(first[0] - last[0], first[1] - last[1]) < 1e-5;
        if (!isClosed) {
            if (first[0] > 1e-5 && last[0] > 1e-5) {
                if (closedProfile.length >= 3) closedProfile.push([first[0], first[1]]);
                else {
                    closedProfile.unshift([0, first[1]]);
                    closedProfile.push([0, last[1]]);
                }
            } else if (first[0] > 1e-5) closedProfile.unshift([0, first[1]]);
            else if (last[0] > 1e-5) closedProfile.push([0, last[1]]);
        }
    }
    const geo = makeLathe(closedProfile, Math.max(6, Math.round(segments)), {
        snapToLattice: false,
        flatShading,
        forceBoxUVs: true,
        uvTileM: 0.55,
    });
    const mesh = new THREE.Mesh(geo, material);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

export function sweepPipe(
    name: string,
    points: readonly Vec3[],
    radius: number,
    material: THREE.Material,
    opts?: { tubularSegments?: number; radialSegments?: number; flatShading?: boolean },
): THREE.Mesh {
    const geo = makeSweptTube(points, radius, {
        tubularSegments: opts?.tubularSegments ?? 12,
        radialSegments: Math.max(5, opts?.radialSegments ?? 8),
        closed: false,
        cad: { snapToLattice: false, flatShading: opts?.flatShading ?? true, forceBoxUVs: true, uvTileM: 0.55 },
    });
    const mesh = new THREE.Mesh(geo, material);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    return mesh;
}

export interface TransformOpts {
    pos?: Vec3;
    rot?: Vec3;
}

const DEFAULT_MESH_CAD_OPTS = {
    snapToLattice: false,
    flatShading: true,
    uvTileM: 1 / 0.65,
    edgeInkDeg: 23,
    forceBoxUVs: true,
} as const;

function wrapCadMesh(name: string, geo: THREE.BufferGeometry, mat: THREE.Material, opts?: TransformOpts): THREE.Mesh {
    const mesh = new THREE.Mesh(geo, mat);
    mesh.name = name;
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    if (opts?.pos) mesh.position.set(qMm(opts.pos[0]), qMm(opts.pos[1]), qMm(opts.pos[2]));
    if (opts?.rot) mesh.rotation.set(opts.rot[0], opts.rot[1], opts.rot[2]);
    return mesh;
}

export function loftClosedSectionRings(
    name: string,
    ringsInput: readonly (readonly Vec3[])[],
    mat: THREE.Material,
    opts?: TransformOpts & { capStart?: boolean; capEnd?: boolean },
): THREE.Mesh {
    const rings: Vec3[][] = ringsInput.map((r) => r.map((p) => [qMm(p[0]), qMm(p[1]), qMm(p[2])] as Vec3));
    const geo = buildLoftedSolid(rings, { ...DEFAULT_MESH_CAD_OPTS, capStart: opts?.capStart, capEnd: opts?.capEnd });
    return wrapCadMesh(name, geo, mat, opts);
}

export function revolveProfile(
    name: string,
    profileRY: readonly [number, number][],
    segments: number,
    mat: THREE.Material,
    opts?: TransformOpts & { rotateX?: number; rotateZ?: number },
): THREE.Mesh {
    const closedProfile: Vec2[] = profileRY.map(([r, y]) => [Math.max(0, qMm(r)), qMm(y)]);
    if (closedProfile.length >= 3) {
        const first = closedProfile[0]!;
        const last = closedProfile[closedProfile.length - 1]!;
        if (first[0] > 1e-4 && last[0] > 1e-4 && Math.hypot(first[0] - last[0], first[1] - last[1]) >= 1e-4) {
            closedProfile.push([first[0], first[1]]);
        }
    }
    const rotate: Vec3 | undefined = opts?.rotateX || opts?.rotateZ ? [opts.rotateX ?? 0, 0, opts.rotateZ ?? 0] : undefined;
    const geo = makeLathe(closedProfile, Math.max(6, Math.round(segments)), {
        ...DEFAULT_MESH_CAD_OPTS,
        ...(rotate ? { rotate } : {}),
    });
    return wrapCadMesh(name, geo, mat, opts);
}

export function sweepTube(
    name: string,
    pathPts: readonly Vec3[],
    radius: number,
    tubularSegments: number,
    radialSegments: number,
    mat: THREE.Material,
    opts?: TransformOpts,
): THREE.Mesh {
    const snappedPts: Vec3[] = pathPts.map((p) => [qMm(p[0]), qMm(p[1]), qMm(p[2])]);
    const geo = makeSweptTube(snappedPts, Math.max(0.004, radius), {
        tubularSegments: Math.max(2, Math.round(tubularSegments)),
        radialSegments: Math.max(5, Math.round(radialSegments)),
        closed: false,
        cad: DEFAULT_MESH_CAD_OPTS,
    });
    return wrapCadMesh(name, geo, mat, opts);
}

export function buildChamferBox(name: string, size: Vec3, chamfer: number, mat: THREE.Material, opts?: TransformOpts): THREE.Mesh {
    const safeSize: Vec3 = [Math.max(0.01, size[0]), Math.max(0.01, size[1]), Math.max(0.01, size[2])];
    const geo = makeChamferBox(safeSize, Math.max(0.001, chamfer), DEFAULT_MESH_CAD_OPTS);
    return wrapCadMesh(name, geo, mat, opts);
}

export interface AirfoilStationSpec {
    x: number;
    y: number;
    zLead: number;
    zTrail: number;
    thicknessRatio: number;
}

export function sampleAirfoilLoop(
    st: AirfoilStationSpec,
    m: number,
    p: number,
    uCoords: readonly number[],
    hasCoveStep = false,
): Vec3[] {
    const chord = Math.max(0.06, st.zLead - st.zTrail);
    const upper: Vec3[] = [];
    const lower: Vec3[] = [];
    for (let i = 0; i < uCoords.length; i++) {
        const u = uCoords[i]!;
        const { yc, yt } = evaluateNaca4(m, p, st.thicknessRatio, u);
        const z = qMm(st.zLead - u * chord);
        const yC = st.y + yc * chord;
        const yT = yt * chord;
        if (i === 0 && u <= 1e-4) {
            upper.push([qMm(st.x), qMm(yC), z]);
        } else if (i === uCoords.length - 1 && u >= 0.999) {
            const teHalf = Math.max(0.002, chord * 0.004);
            upper.push([qMm(st.x), qMm(yC + teHalf), z]);
            lower.push([qMm(st.x), qMm(yC - teHalf), z]);
        } else {
            upper.push([qMm(st.x), qMm(yC + yT), z]);
            lower.push([qMm(st.x), qMm(yC - yT), z]);
        }
    }
    if (hasCoveStep) {
        const uCove = uCoords[uCoords.length - 1]!;
        const { yc } = evaluateNaca4(m, p, st.thicknessRatio, uCove);
        const zCove = qMm(st.zLead - (uCove - 0.015) * chord);
        const yMid = qMm(st.y + yc * chord);
        return [...upper, [qMm(st.x), yMid, zCove], ...lower.reverse()];
    }
    return [...upper, ...lower.reverse()];
}

export interface CadFoilLoftOptions {
    camberM?: number;
    camberP?: number;
    uCoords?: readonly number[];
    capStart?: boolean;
    capEnd?: boolean;
    material: THREE.Material;
}

const DEFAULT_FOIL_U: readonly number[] = [0, 0.06, 0.18, 0.36, 0.56, 0.78, 1.0];

export function buildCadFoilLoftMesh(name: string, stations: readonly AirfoilStationSpec[], opts: CadFoilLoftOptions): THREE.Mesh {
    const m = opts.camberM ?? 0.024;
    const p = opts.camberP ?? 0.4;
    const uCoords = opts.uCoords ?? DEFAULT_FOIL_U;
    const rings = stations.map((st) => sampleAirfoilLoop(st, m, p, uCoords));
    return loftClosedSectionRings(name, rings, opts.material, { capStart: opts.capStart, capEnd: opts.capEnd });
}

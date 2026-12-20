import * as THREE from 'three';
import { mergeGeometries, mergeVertices, toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { snapGeometryToLattice, VERTEX_LATTICE_STEPS_PER_M } from './lattice.js';
import type { Vec3 } from './types.js';
import { resolveCadOptions, type SharedCadOptions } from './options.js';

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vC = new THREE.Vector3();
const _e1 = new THREE.Vector3();
const _e2 = new THREE.Vector3();
const _nrm = new THREE.Vector3();

/**
 * Generates deterministic world-scale triplanar / box UVs on any non-indexed or indexed
 * `BufferGeometry` based on each triangle's dominant face normal axis.
 * Guarantees procedural roughness/grime textures map with zero stretching across all CAD shells.
 */
export function applyBoxUVs(geometry: THREE.BufferGeometry, tileMeters = 0.55): THREE.BufferGeometry {
  const pos = geometry.getAttribute('position') as THREE.BufferAttribute | undefined;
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

  geometry.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
  return geometry;
}

/**
 * Computes non-indexed barycentric coordinates (`_cadBary`) and sharp-crease edge masks (`_cadEdge`)
 * so CAD materials can render an exact `1.0 px` `fwidth()` screen-space border along real 3D creases
 * and panel boundaries while hiding coplanar internal quad diagonals.
 */
export function applyCadCreaseAttributes(
  rawGeo: THREE.BufferGeometry,
  creaseDeg = 18,
  stepsPerMeter = 5000,
): THREE.BufferGeometry {
  const geo = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
  if (geo !== rawGeo) rawGeo.dispose();
  const pos = geo.getAttribute('position') as THREE.BufferAttribute | undefined;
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
    if (!list || list.length !== 2) return 1; // open boundary or non-manifold seam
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
    // Edge m0 is opposite v0 (k1-k2, where bary.x == 0); m1 opposite v1 (k2-k0); m2 opposite v2 (k0-k1)
    const m0 = isCreaseEdge(t, makeEdgeKey(k1, k2));
    const m1 = isCreaseEdge(t, makeEdgeKey(k2, k0));
    const m2 = isCreaseEdge(t, makeEdgeKey(k0, k1));

    bary[i0 * 3] = 1; bary[i0 * 3 + 1] = 0; bary[i0 * 3 + 2] = 0;
    bary[i1 * 3] = 0; bary[i1 * 3 + 1] = 1; bary[i1 * 3 + 2] = 0;
    bary[i2 * 3] = 0; bary[i2 * 3 + 1] = 0; bary[i2 * 3 + 2] = 1;

    for (const vi of [i0, i1, i2]) {
      edgeMask[vi * 3] = m0;
      edgeMask[vi * 3 + 1] = m1;
      edgeMask[vi * 3 + 2] = m2;
    }
  }

  geo.setAttribute('_cadBary', new THREE.BufferAttribute(bary, 3));
  geo.setAttribute('_cadEdge', new THREE.BufferAttribute(edgeMask, 3));
  return geo;
}

export interface FinalizeGeometryOptions {
  /** Crisp faceted flat shading (default `true`); when `false`, computes creased smooth normals via Three.js `toCreasedNormals`. */
  flatShading?: boolean;
  /** Crease angle threshold in degrees when `flatShading` is `false` (default `38°`). */
  creaseDeg?: number;
  /** World-space UV tile size in meters (default `0.55`). */
  uvTileM?: number;
  /** Optional translation into a local pivot coordinate frame. */
  translate?: Vec3;
  /** Recompute UVs even if an existing `uv` attribute is present. */
  forceBoxUVs?: boolean;
}

/**
 * Standard Three.js CAD geometry finisher:
 * - Translates into pivot frame if requested
 * - Generates flat non-indexed face normals (flat mode) or `BufferGeometryUtils.toCreasedNormals` (smooth mode)
 * - Guarantees clean box UVs for Bayer roughness/grime textures
 * - Recomputes bounding box & bounding sphere
 */
export function finalizeGeometry(
  rawGeo: THREE.BufferGeometry,
  opts: FinalizeGeometryOptions = {},
): THREE.BufferGeometry {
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

  if (opts.forceBoxUVs || !geo.getAttribute('uv')) {
    applyBoxUVs(geo, uvTileM);
  }
  geo = applyCadCreaseAttributes(geo, 18);
  geo.computeBoundingBox();
  geo.computeBoundingSphere();
  return geo;
}

function pruneDegenerateSnappedTriangles(rawGeo: THREE.BufferGeometry): THREE.BufferGeometry {
  const geo = rawGeo.index ? rawGeo.toNonIndexed() : rawGeo;
  const pos = geo.getAttribute('position') as THREE.BufferAttribute | undefined;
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
      for (let k = 0; k < 3 * itemSize; k += 1) {
        outArr[dstBase + k] = srcArr[srcBase + k]!;
      }
      w += 1;
    }
    clean.setAttribute(attrName, new THREE.BufferAttribute(outArr, itemSize, attr.normalized));
  }
  if (geo !== rawGeo) geo.dispose();
  return clean;
}

/**
 * Lattice-snapped CAD geometry finisher (Marina / modular CAD pipeline):
 * - Applies optional `rotate` and `translate` transforms
 * - Snaps vertices onto the exact IEEE-754 dyadic integer sub-lattice (`1/1024 m`)
 * - Prunes degenerate snapped triangles
 * - Computes flat non-indexed face normals or `toCreasedNormals`
 * - Applies tri-planar box UVs (`applyBoxUVs`) and `_cadBary` / `_cadEdge` crease attributes
 */
export function finalizeCadGeometry(
  rawGeo: THREE.BufferGeometry,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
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
    if (opts.snapToLattice) {
      snapGeometryToLattice(rawGeo);
    }
    return rawGeo;
  }
  if (opts.snapToLattice) {
    snapGeometryToLattice(rawGeo);
  }
  const pruned = pruneDegenerateSnappedTriangles(rawGeo);
  if (pruned !== rawGeo) rawGeo.dispose();

  let geo: THREE.BufferGeometry;
  if (opts.flatShading) {
    geo = pruned.index ? pruned.toNonIndexed() : pruned;
    if (geo !== pruned) pruned.dispose();
    if (opts.snapToLattice) {
      snapGeometryToLattice(geo);
    }
    geo.computeVertexNormals();
  } else {
    const creased = toCreasedNormals(pruned, THREE.MathUtils.degToRad(opts.creaseDeg));
    if (creased !== pruned) pruned.dispose();
    geo = opts.snapToLattice ? snapGeometryToLattice(creased) : creased;
  }

  if (opts.forceBoxUVs || !geo.getAttribute('uv')) {
    applyBoxUVs(geo, opts.uvTileM);
  }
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

/**
 * Welds duplicate vertices with identical attributes into a compact indexed shared-vertex `BufferGeometry`.
 * Preserves position, normal, UV, color, and skinning attributes while reducing GPU and `.glb` vertex counts.
 */
export function weldSharedVertices(
  rawGeo: THREE.BufferGeometry,
  tolerance = 1e-5,
): THREE.BufferGeometry {
  if (rawGeo.index) return rawGeo;
  const pos = rawGeo.getAttribute('position');
  if (!pos || pos.count < 3) return rawGeo;
  const welded = mergeVertices(rawGeo, tolerance);
  welded.computeBoundingBox();
  welded.computeBoundingSphere();
  return welded;
}

/** Prepares a cloned root hierarchy for compact shared-vertex glTF 2.0 export without internal shader attributes. */
export function prepareRootForGltfExport(root: THREE.Object3D): THREE.BufferGeometry[] {
  const tempGeometries: THREE.BufferGeometry[] = [];
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh) || !(obj.geometry instanceof THREE.BufferGeometry)) return;
    const cloned = obj.geometry.clone();
    cloned.deleteAttribute('_cadBary');
    cloned.deleteAttribute('_cadEdge');
    if (!cloned.getAttribute('normal')) cloned.computeVertexNormals();
    const welded = weldSharedVertices(cloned);
    if (welded !== cloned) cloned.dispose();
    obj.geometry = welded;
    tempGeometries.push(welded);
  });
  return tempGeometries;
}

/** Consumes owned inputs and temporary conversions, including when preparation or merging fails. */
export function mergeOwnedGeometries(
  geometries: readonly THREE.BufferGeometry[],
  options: {
    groups?: boolean;
    prepare?: (geometry: THREE.BufferGeometry, index: number) => THREE.BufferGeometry;
  } = {},
): THREE.BufferGeometry {
  if (!geometries.length) throw new Error('Cannot merge zero geometries');
  const owned = new Set(geometries);
  try {
    const parts = geometries.map((geometry, index) => {
      const part = options.prepare ? options.prepare(geometry, index) : geometry;
      owned.add(part);
      return part;
    });
    const merged = mergeGeometries(parts, options.groups);
    if (!merged) throw new Error('Incompatible geometry attributes or indices in CAD merge');
    return merged;
  } finally {
    owned.forEach(geometry => geometry.dispose());
  }
}

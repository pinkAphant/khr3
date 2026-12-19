import * as THREE from 'three';
import { finalizeCadGeometry } from './finalize.js';
import type { SharedCadOptions } from './options.js';
import { faceNormal, geometryFromTriangles, vertexKey, type ShellFace, type Vec3 } from './types.js';

function addUniqueNormal(list: Vec3[], normal: Vec3): void {
  if (!list.some((entry) => entry[0] * normal[0] + entry[1] * normal[1] + entry[2] * normal[2] > 0.999)) {
    list.push(normal);
  }
}

function unitThicknessOffset(normals: readonly Vec3[]): Vec3 {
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
  return new Map([...normals].map(([key, value]) => [key, unitThicknessOffset(value)]));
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
    const offset = sharedOffsets?.get(key) ?? unitThicknessOffset(vertexNormals[index]!);
    return [point[0] + offset[0] * thickness, point[1] + offset[1] * thickness, point[2] + offset[2] * thickness] as Vec3;
  });
  const triangles: [Vec3, Vec3, Vec3][] = [];
  const edges: [number, number][] = [];
  const directed = new Set<string>();
  const _ab = new THREE.Vector3();
  const _ac = new THREE.Vector3();
  const emit = (a: Vec3, b: Vec3, c: Vec3): void => {
    _ab.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    _ac.set(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
    if (_ab.cross(_ac).lengthSq() > 1e-20) triangles.push([a, b, c]);
  };
  const distSq = (p: Vec3, q: Vec3): number =>
    (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2 + (p[2] - q[2]) ** 2;
  const split = (ids: number[], points: Vec3[], reverse: boolean): void => {
    const order = reverse ? [...ids].reverse() : ids;
    if (order.length === 3) {
      emit(points[order[0]!]!, points[order[1]!]!, points[order[2]!]!);
      return;
    }
    const [a, b, c, d] = order;
    if (distSq(points[a!]!, points[c!]!) <= distSq(points[b!]!, points[d!]!) + 1e-7) {
      emit(points[a!]!, points[b!]!, points[c!]!);
      emit(points[a!]!, points[c!]!, points[d!]!);
    } else {
      emit(points[a!]!, points[b!]!, points[d!]!);
      emit(points[b!]!, points[c!]!, points[d!]!);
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
  const bx = b[0],
    by = b[1],
    bz = b[2];
  const cx = c[0],
    cy = c[1],
    cz = c[2];
  return a[0] * (by * cz - bz * cy) + a[1] * (bz * cx - bx * cz) + a[2] * (bx * cy - by * cx);
}

export interface LoftedSolidOptions extends SharedCadOptions {
  /** Emit start cap on `rings[0]` (default `true`; set `false` for contiguous multi-bay loft joints). */
  capStart?: boolean;
  /** Emit end cap on `rings[rings.length - 1]` (default `true`; set `false` for contiguous multi-bay loft joints). */
  capEnd?: boolean;
}

/**
 * Lofts a sequence of closed 3D rings (all sharing the same vertex count `>= 3`)
 * into a manifold solid with optional start/end caps, oriented consistently outward
 * via the Divergence Theorem total signed volume (computed with virtual end caps so
 * open-ended multi-bay sections still wind outward cleanly).
 */
export function buildLoftedSolid(
  rings: readonly (readonly Vec3[])[],
  options?: LoftedSolidOptions,
): THREE.BufferGeometry {
  if (rings.length < 2) throw new Error('Lofted solid requires at least two cross-section rings');
  const ringLen = rings[0]!.length;
  if (ringLen < 3 || rings.some((r) => r.length !== ringLen)) {
    throw new Error('All lofted solid rings must share the same vertex count >= 3');
  }

  const capStart = options?.capStart !== false;
  const capEnd = options?.capEnd !== false;

  const triangles: [Vec3, Vec3, Vec3][] = [];
  const pushValid = (target: [Vec3, Vec3, Vec3][], a: Vec3, b: Vec3, c: Vec3): void => {
    const abx = b[0] - a[0];
    const aby = b[1] - a[1];
    const abz = b[2] - a[2];
    const acx = c[0] - a[0];
    const acy = c[1] - a[1];
    const acz = c[2] - a[2];
    const nx = aby * acz - abz * acy;
    const ny = abz * acx - abx * acz;
    const nz = abx * acy - aby * acx;
    if (nx * nx + ny * ny + nz * nz > 1e-20) {
      target.push([a, b, c]);
    }
  };

  // Emit all side strips with 100% consistent half-edge orientation
  for (let s = 0; s + 1 < rings.length; s += 1) {
    const r0 = rings[s]!;
    const r1 = rings[s + 1]!;
    for (let i = 0; i < ringLen; i += 1) {
      const j = (i + 1) % ringLen;
      pushValid(triangles, r0[i]!, r0[j]!, r1[j]!);
      pushValid(triangles, r0[i]!, r1[j]!, r1[i]!);
    }
  }

  // Build start & end cap fans (used for orientation test even when omitted from emitted geometry)
  const buildCapFan = (ring: readonly Vec3[], reverse: boolean): [Vec3, Vec3, Vec3][] => {
    const fan: [Vec3, Vec3, Vec3][] = [];
    let rx = 0;
    let ry = 0;
    let rz = 0;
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
  /** Tack (lower-forward corner) */
  tack: Vec3;
  /** Clew (lower-aft corner) */
  clew: Vec3;
  /** Head (upper-forward corner) */
  head: Vec3;
  /** Optional Peak/Upper-aft corner (`undefined` for triangular fore-and-aft sails, defined for 4-corner square/gaff sails) */
  peak?: Vec3;
  /** Lateral aerodynamic draft / billow amplitude in meters (+X or -X, or perpendicular to sail plane) */
  camberM: number;
  /** Direction vector for billow displacement (defaults to surface normal) */
  billowDir?: Vec3;
  /** Aft leech roach curvature in meters (default `0.08`) */
  roachM?: number;
  /** Chordwise subdivisions (default `7`) */
  cols?: number;
  /** Spanwise subdivisions (default `9`) */
  rows?: number;
  /** Sailcloth shell thickness in meters (default `0.008`) */
  thicknessM?: number;
  cad?: SharedCadOptions;
}

/**
 * Generates a multi-panel aerodynamically cambered 3D sail shell (triangular or quadrilateral)
 * with realistic 38%-chord NACA parabolic draft, vertical twist, and leech roach.
 */
export function buildCamberedSailGeometry(opts: CamberedSailOptions): THREE.BufferGeometry {
  const cols = Math.max(3, Math.round(opts.cols ?? 7));
  const rows = Math.max(4, Math.round(opts.rows ?? 9));
  const thickness = opts.thicknessM ?? 0.008;
  const roach = opts.roachM ?? 0.06;

  const pTack = new THREE.Vector3(...opts.tack);
  const pClew = new THREE.Vector3(...opts.clew);
  const pHead = new THREE.Vector3(...opts.head);
  const pPeak = opts.peak ? new THREE.Vector3(...opts.peak) : null;

  const baseNormal = new THREE.Vector3()
    .subVectors(pClew, pTack)
    .cross(new THREE.Vector3().subVectors(pHead, pTack));
  if (baseNormal.lengthSq() < 1e-10) baseNormal.set(1, 0, 0);
  baseNormal.normalize();
  const billow = opts.billowDir ? new THREE.Vector3(...opts.billowDir).normalize() : baseNormal;

  const evalPoint = (u: number, v: number): Vec3 => {
    const luff = new THREE.Vector3().lerpVectors(pTack, pHead, v);
    const leech = pPeak
      ? new THREE.Vector3().lerpVectors(pClew, pPeak, v)
      : new THREE.Vector3().lerpVectors(pClew, pHead, v);
    const chordVec = new THREE.Vector3().subVectors(leech, luff);
    const chordLen = chordVec.length();
    const p = new THREE.Vector3().lerpVectors(luff, leech, u);

    if (roach !== 0 && chordLen > 1e-3 && u > 0.5) {
      const roachEnv = Math.sin(Math.PI * v) * Math.max(0, (u - 0.5) * 2);
      p.addScaledVector(chordVec.normalize(), roach * roachEnv);
    }

    const uDraft = u <= 0.38 ? Math.sin(((u / 0.38) * Math.PI) / 2) : Math.cos((((u - 0.38) / 0.62) * Math.PI) / 2);
    const vEnv = pPeak
      ? 0.35 + 0.65 * Math.sin(Math.PI * v)
      : Math.pow(Math.sin(Math.PI * Math.min(0.98, v * 0.92 + 0.04)), 0.72) * (1 - 0.55 * v);
    const offset = opts.camberM * uDraft * vEnv;
    p.addScaledVector(billow, offset);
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
    for (let c = 0; c <= cols; c += 1) {
      rowPts.push(evalPoint(c / cols, v));
    }
    grid.push(rowPts);
  }

  const faces: ShellFace[] = [];
  for (let r = 0; r < rows; r += 1) {
    const lower = grid[r]!;
    const upper = grid[r + 1]!;
    if (upper.length === 1) {
      const apex = upper[0]!;
      for (let c = 0; c < cols; c += 1) {
        faces.push([lower[c]!, lower[c + 1]!, apex]);
      }
    } else {
      for (let c = 0; c < cols; c += 1) {
        faces.push([lower[c]!, lower[c + 1]!, upper[c + 1]!, upper[c]!]);
      }
    }
  }
  return buildLatticeQuadShellGeometry(faces, thickness, undefined, [0, 0, 0], opts.cad);
}

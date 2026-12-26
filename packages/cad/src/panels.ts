import type { KhrColliderSpec } from '@khr3/core';
import { BufferAttribute, BufferGeometry } from 'three';

function assertFiniteMeters(value: number): number {
  if (!Number.isFinite(value)) throw new RangeError('Expected finite panel coordinate in meters');
  return Object.is(value, -0) ? 0 : value;
}

type Triple = [number, number, number];
export interface ControlSurface<Tag extends string> {
  positions: readonly Triple[];
  offsets: readonly Triple[];
  triangles: readonly Triple[];
  faceTags: readonly Tag[];
}

function solvePlaneOffset(planes: readonly Triple[], minCos: number): Triple {
  if (planes.length === 0) return [0, -1, 0];
  const clampMiter = (dx: number, dy: number, dz: number): Triple => {
    const maxLen = 1 / minCos;
    const len = Math.hypot(dx, dy, dz);
    if (!(len > 1e-12)) return [-planes[0]![0], -planes[0]![1], -planes[0]![2]];
    if (len > maxLen) {
      const s = maxLen / len;
      return [dx * s, dy * s, dz * s];
    }
    return [dx, dy, dz];
  };

  if (planes.length === 1) {
    const n = planes[0]!;
    return [-n[0], -n[1], -n[2]];
  }

  if (planes.length === 2) {
    const n0 = planes[0]!, n1 = planes[1]!;
    const c = n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2];
    const denom = Math.max(2 * minCos * minCos, 1 + c);
    return clampMiter(-(n0[0] + n1[0]) / denom, -(n0[1] + n1[1]) / denom, -(n0[2] + n1[2]) / denom);
  }

  // Solve minimum-norm / least-squares system (N^T N) * delta = -N^T * 1 over distinct incident planes.
  let g00 = 0, g01 = 0, g02 = 0, g11 = 0, g12 = 0, g22 = 0;
  let bx = 0, by = 0, bz = 0;
  for (const [nx, ny, nz] of planes) {
    g00 += nx * nx; g01 += nx * ny; g02 += nx * nz;
    g11 += ny * ny; g12 += ny * nz; g22 += nz * nz;
    bx -= nx; by -= ny; bz -= nz;
  }
  const c00 = g11 * g22 - g12 * g12;
  const c01 = g02 * g12 - g01 * g22;
  const c02 = g01 * g12 - g02 * g11;
  const det = g00 * c00 + g01 * c01 + g02 * c02;
  if (Math.abs(det) > 1e-9) {
    const c11 = g00 * g22 - g02 * g02;
    const c12 = g01 * g02 - g00 * g12;
    const c22 = g00 * g11 - g01 * g01;
    const inv = 1 / det;
    return clampMiter(
      (c00 * bx + c01 * by + c02 * bz) * inv,
      (c01 * bx + c11 * by + c12 * bz) * inv,
      (c02 * bx + c12 * by + c22 * bz) * inv,
    );
  }

  // Rank-2 pencil of >2 planes sharing a crease axis: solve with Tikhonov regularization in span(planes).
  const reg = 1e-6;
  const r00 = g00 + reg, r11 = g11 + reg, r22 = g22 + reg;
  const rc00 = r11 * r22 - g12 * g12;
  const rc01 = g02 * g12 - g01 * r22;
  const rc02 = g01 * g12 - g02 * r11;
  const rDet = r00 * rc00 + g01 * rc01 + g02 * rc02;
  if (Math.abs(rDet) > 1e-18) {
    const rc11 = r00 * r22 - g02 * g02;
    const rc12 = g01 * g02 - r00 * g12;
    const rc22 = r00 * r11 - g01 * g01;
    const inv = 1 / rDet;
    return clampMiter(
      (rc00 * bx + rc01 * by + rc02 * bz) * inv,
      (rc01 * bx + rc11 * by + rc12 * bz) * inv,
      (rc02 * bx + rc12 * by + rc22 * bz) * inv,
    );
  }
  return clampMiter(bx / planes.length, by / planes.length, bz / planes.length);
}

/**
 * Compute triangulation-invariant inward unit-thickness miter offsets on an indexed triangle surface
 * by solving `n_i · offset = -1` across the distinct incident plane normals at each vertex, clamped
 * by `1 / minCos` on sharp folds.
 */
export function computeSurfaceOffsets(
  positions: readonly (readonly [number, number, number])[],
  triangles: readonly (readonly [number, number, number])[],
  minCos = 0.25,
): [number, number, number][] {
  if (!(minCos > 0 && minCos <= 1 && Number.isFinite(minCos))) {
    throw new RangeError('minCos must be in (0, 1]');
  }
  const nVerts = positions.length;
  for (let i = 0; i < nVerts; i++) {
    const p = positions[i]!;
    assertFiniteMeters(p[0]);
    assertFiniteMeters(p[1]);
    assertFiniteMeters(p[2]);
  }
  const distinctPlanes = Array.from({ length: nVerts }, (): Triple[] => []);

  for (const [ia, ib, ic] of triangles) {
    if (
      !Number.isInteger(ia) || !Number.isInteger(ib) || !Number.isInteger(ic) ||
      ia < 0 || ib < 0 || ic < 0 || ia >= nVerts || ib >= nVerts || ic >= nVerts
    ) {
      throw new RangeError('Triangle vertex index out of bounds');
    }
    const a = positions[ia]!, b = positions[ib]!, c = positions[ic]!;
    const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
    const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
    const cx = uy * vz - uz * vy;
    const cy = uz * vx - ux * vz;
    const cz = ux * vy - uy * vx;
    const area2 = Math.hypot(cx, cy, cz);
    if (!(area2 > 1e-12)) continue;
    const fn: Triple = [cx / area2, cy / area2, cz / area2];

    for (const vid of [ia, ib, ic]) {
      const list = distinctPlanes[vid]!;
      const already = list.some(
        (n) => n[0] * fn[0] + n[1] * fn[1] + n[2] * fn[2] > 1 - 1e-9,
      );
      if (!already) list.push(fn);
    }
  }

  return distinctPlanes.map((planes) => solvePlaneOffset(planes, minCos));
}

export interface PanelSolid {
  id: string;
  positions: [number, number, number][];
  triangles: [number, number, number][];
  sourceIds: number[];
}

/** Extrude a face partition using shared vertex offsets. Source i has inner twin -1-i. */
export function panelSolid<Tag extends string>(
  hull: ControlSurface<Tag>,
  id: Tag,
  thicknessM: number,
  quantize: (meters: number) => number = assertFiniteMeters,
): PanelSolid | null {
  if (!(thicknessM > 0 && Number.isFinite(thicknessM))) throw new RangeError('Expected positive panel thickness');
  if (hull.triangles.length !== hull.faceTags.length || hull.positions.length !== hull.offsets.length)
    throw new RangeError('Every triangle needs an owner and every vertex needs an offset');
  const faces = hull.triangles.filter((_, i) => hull.faceTags[i] === id);
  if (faces.length === 0) return null;
  const local = new Map<number, number>();
  const positions: [number, number, number][] = [];
  const sourceIds: number[] = [];
  const outer = (g: number): number => {
    let l = local.get(g);
    if (l === undefined) {
      const p = hull.positions[g]!;
      assertFiniteMeters(p[0]);
      assertFiniteMeters(p[1]);
      assertFiniteMeters(p[2]);
      l = positions.push([p[0], p[1], p[2]]) - 1;
      sourceIds.push(g);
      local.set(g, l);
    }
    return l;
  };
  const innerMap = new Map<number, number>();
  const inner = (g: number): number => {
    let l = innerMap.get(g);
    if (l === undefined) {
      const p = hull.positions[g]!;
      const o = hull.offsets[g]!;
      assertFiniteMeters(o[0]);
      assertFiniteMeters(o[1]);
      assertFiniteMeters(o[2]);
      l =
        positions.push([
          assertFiniteMeters(quantize(p[0] + o[0] * thicknessM)),
          assertFiniteMeters(quantize(p[1] + o[1] * thicknessM)),
          assertFiniteMeters(quantize(p[2] + o[2] * thicknessM)),
        ]) - 1;
      sourceIds.push(-1 - g);
      innerMap.set(g, l);
    }
    return l;
  };
  const triangles: [number, number, number][] = [];
  const directed = new Set<string>();
  for (const [a, b, c] of faces) {
    directed.add(`${a},${b}`);
    directed.add(`${b},${c}`);
    directed.add(`${c},${a}`);
  }
  for (const [a, b, c] of faces) {
    triangles.push([outer(a), outer(b), outer(c)]);
    triangles.push([inner(a), inner(c), inner(b)]);
    for (const [u, v] of [
      [a, b],
      [b, c],
      [c, a],
    ] as const) {
      if (directed.has(`${v},${u}`)) continue;
      triangles.push([outer(v), outer(u), inner(u)]);
      triangles.push([outer(v), inner(u), inner(v)]);
    }
  }
  return { id, positions, triangles, sourceIds };
}

function isConvexPrismPatch(
  outerFaces: readonly Triple[],
  faceIndices: readonly number[],
  outerPos: readonly Triple[],
  innerByOuterIdx: ReadonlyMap<number, Triple>,
): boolean {
  const directed = new Set<string>();
  const vertIndices = new Set<number>();
  for (const fi of faceIndices) {
    const [a, b, c] = outerFaces[fi]!;
    directed.add(`${a},${b}`);
    directed.add(`${b},${c}`);
    directed.add(`${c},${a}`);
    vertIndices.add(a);
    vertIndices.add(b);
    vertIndices.add(c);
  }

  const pts: Triple[] = [];
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (const vi of vertIndices) {
    const o = outerPos[vi]!;
    const inn = innerByOuterIdx.get(vi)!;
    for (const p of [o, inn]) {
      pts.push(p);
      if (p[0] < minX) minX = p[0];
      if (p[1] < minY) minY = p[1];
      if (p[2] < minZ) minZ = p[2];
      if (p[0] > maxX) maxX = p[0];
      if (p[1] > maxY) maxY = p[1];
      if (p[2] > maxZ) maxZ = p[2];
    }
  }
  const scale = Math.max(1e-6, Math.hypot(maxX - minX, maxY - minY, maxZ - minZ));
  const tol = 1e-7 * scale;

  const boundaryTris: [Triple, Triple, Triple][] = [];
  for (const fi of faceIndices) {
    const [a, b, c] = outerFaces[fi]!;
    const oa = outerPos[a]!, ob = outerPos[b]!, oc = outerPos[c]!;
    const ia = innerByOuterIdx.get(a)!, ib = innerByOuterIdx.get(b)!, ic = innerByOuterIdx.get(c)!;
    boundaryTris.push([oa, ob, oc], [ia, ic, ib]);
    for (const [u, v] of [[a, b], [b, c], [c, a]] as const) {
      if (directed.has(`${v},${u}`)) continue;
      const ou = outerPos[u]!, ov = outerPos[v]!;
      const iu = innerByOuterIdx.get(u)!, iv = innerByOuterIdx.get(v)!;
      boundaryTris.push([ov, ou, iu], [ov, iu, iv]);
    }
  }

  let vol6 = 0;
  for (const [p0, p1, p2] of boundaryTris) {
    vol6 +=
      p0[0] * (p1[1] * p2[2] - p1[2] * p2[1]) +
      p0[1] * (p1[2] * p2[0] - p1[0] * p2[2]) +
      p0[2] * (p1[0] * p2[1] - p1[1] * p2[0]);
  }
  const sign = vol6 < 0 ? -1 : 1;

  for (const [p0, p1, p2] of boundaryTris) {
    const ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
    const vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
    const cx = (uy * vz - uz * vy) * sign;
    const cy = (uz * vx - ux * vz) * sign;
    const cz = (ux * vy - uy * vx) * sign;
    const area2 = Math.hypot(cx, cy, cz);
    if (!(area2 > 1e-14 * scale * scale)) continue;
    const nx = cx / area2, ny = cy / area2, nz = cz / area2;
    for (const q of pts) {
      const dist = nx * (q[0] - p0[0]) + ny * (q[1] - p0[1]) + nz * (q[2] - p0[2]);
      if (dist > tol) return false;
    }
  }
  return true;
}

function partitionConvexPanelCells(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds: readonly number[];
  },
  pivot: readonly number[],
  baseName: string,
): { name: string; vertices: Float32Array<ArrayBuffer> }[] {
  const innerBySrc = new Map<number, Triple>();
  solid.sourceIds.forEach((id, i) => {
    if (id < 0) innerBySrc.set(-1 - id, solid.positions[i]!);
  });
  const innerByOuterIdx = new Map<number, Triple>();
  const outerFaces: Triple[] = [];
  for (const face of solid.triangles) {
    if (face.some((i) => solid.sourceIds[i]! < 0)) continue;
    for (const i of face) {
      if (!innerByOuterIdx.has(i)) {
        const twin = innerBySrc.get(solid.sourceIds[i]!);
        if (!twin) throw new RangeError('Panel vertex has no inner offset');
        innerByOuterIdx.set(i, twin);
      }
    }
    outerFaces.push([face[0], face[1], face[2]]);
  }
  if (outerFaces.length === 0) return [];

  const groups: number[][] = outerFaces.map((_, idx) => [idx]);
  const sharesEdge = (gA: readonly number[], gB: readonly number[]): boolean => {
    const revEdges = new Set<string>();
    for (const fi of gA) {
      const [a, b, c] = outerFaces[fi]!;
      revEdges.add(`${b},${a}`);
      revEdges.add(`${c},${b}`);
      revEdges.add(`${a},${c}`);
    }
    for (const fi of gB) {
      const [a, b, c] = outerFaces[fi]!;
      if (revEdges.has(`${a},${b}`) || revEdges.has(`${b},${c}`) || revEdges.has(`${c},${a}`)) return true;
    }
    return false;
  };

  let merged = true;
  while (merged && groups.length > 1) {
    merged = false;
    for (let i = 0; i < groups.length && !merged; i++) {
      for (let j = i + 1; j < groups.length; j++) {
        if (!sharesEdge(groups[i]!, groups[j]!)) continue;
        const candidate = [...groups[i]!, ...groups[j]!];
        if (isConvexPrismPatch(outerFaces, candidate, solid.positions, innerByOuterIdx)) {
          groups[i] = candidate;
          groups.splice(j, 1);
          merged = true;
          break;
        }
      }
    }
  }

  return groups.map((faceIds, cellIdx) => {
    const ids = new Set<number>();
    for (const fi of faceIds) {
      for (const vi of outerFaces[fi]!) ids.add(vi);
    }
    const vertices = new Float32Array(ids.size * 6);
    let index = 0;
    for (const i of ids) {
      const twin = innerByOuterIdx.get(i)!;
      for (const point of [solid.positions[i]!, twin]) {
        for (let axis = 0; axis < 3; axis++) vertices[index++] = point[axis]! - pivot[axis]!;
      }
    }
    const name = groups.length === 1 ? baseName : `${baseName}_${cellIdx}`;
    return { name, vertices };
  });
}

/**
 * Split the outer skin into convex cells, keeping each sampled vertex with its inner twin.
 * When `group` is omitted, adjacent extruded face prisms are merged greedily into maximal convex cells
 * so concave cutouts and L-notches stay open without manual face tagging.
 */
export function panelCells(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds: readonly number[];
  },
  pivot: readonly number[],
  group?: (face: Triple[]) => string,
  baseName = 'Panel_Hull',
): { name: string; vertices: Float32Array<ArrayBuffer> }[] {
  if (!group) {
    return partitionConvexPanelCells(solid, pivot, baseName);
  }
  const inner = new Map<number, Triple>();
  solid.sourceIds.forEach((id, i) => {
    if (id < 0) inner.set(-1 - id, solid.positions[i]!);
  });
  const cells = new Map<string, Set<number>>();
  for (const face of solid.triangles) {
    if (face.some((i) => solid.sourceIds[i]! < 0)) continue;
    const name = group(face.map((i) => solid.positions[i]!));
    const cell = cells.get(name) ?? new Set<number>();
    cells.set(name, cell);
    for (const i of face) cell.add(i);
  }
  return Array.from(cells, ([name, ids]) => {
    const vertices = new Float32Array(ids.size * 6);
    let index = 0;
    for (const i of ids) {
      const twin = inner.get(solid.sourceIds[i]!);
      if (!twin) throw new RangeError('Panel vertex has no inner offset');
      for (const point of [solid.positions[i]!, twin])
        for (let axis = 0; axis < 3; axis++) vertices[index++] = point[axis]! - pivot[axis]!;
    }
    return { name, vertices };
  });
}

/**
 * Package a `panelSolid` into a pivot-local `{ geometry, colliders, volume, centerOfMass, mass }` payload
 * preserving `sourceIds` on `geometry.userData.sourceIds` and omitting `normal` per glTF 2.0 §3.7.2.1.
 */
export function panelPayload(
  solid: {
    id?: string;
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds: readonly number[];
  },
  options: {
    pivot?: readonly [number, number, number];
    densityKgM3: number;
    group?: (face: Triple[]) => string;
    colliderMaterial?: Pick<KhrColliderSpec, 'friction' | 'staticFriction' | 'dynamicFriction' | 'restitution'>;
  },
) {
  if (!Number.isFinite(options.densityKgM3) || options.densityKgM3 <= 0) {
    throw new RangeError('Expected positive finite densityKgM3');
  }
  const pivot: [number, number, number] = options.pivot
    ? [options.pivot[0], options.pivot[1], options.pivot[2]]
    : [0, 0, 0];
  const defaultName = solid.id ? `${solid.id}_Hull` : 'Panel_Hull';

  const positions = new Float32Array(solid.positions.length * 3);
  for (let i = 0; i < solid.positions.length; i++) {
    const p = solid.positions[i]!;
    positions[i * 3] = p[0] - pivot[0];
    positions[i * 3 + 1] = p[1] - pivot[1];
    positions[i * 3 + 2] = p[2] - pivot[2];
  }
  const indices = new Uint32Array(solid.triangles.length * 3);
  for (let i = 0; i < solid.triangles.length; i++) {
    const [ia, ib, ic] = solid.triangles[i]!;
    indices[i * 3] = ia;
    indices[i * 3 + 1] = ib;
    indices[i * 3 + 2] = ic;
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setIndex(new BufferAttribute(indices, 1));
  geometry.userData.sourceIds = [...solid.sourceIds];
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  let vol6 = 0;
  let cx24 = 0,
    cy24 = 0,
    cz24 = 0;
  for (let i = 0; i < solid.triangles.length; i++) {
    const [ia, ib, ic] = solid.triangles[i]!;
    const ax = positions[ia * 3]!,
      ay = positions[ia * 3 + 1]!,
      az = positions[ia * 3 + 2]!;
    const bx = positions[ib * 3]!,
      by = positions[ib * 3 + 1]!,
      bz = positions[ib * 3 + 2]!;
    const cx = positions[ic * 3]!,
      cy = positions[ic * 3 + 1]!,
      cz = positions[ic * 3 + 2]!;
    const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    vol6 += det;
    cx24 += det * (ax + bx + cx);
    cy24 += det * (ay + by + cy);
    cz24 += det * (az + bz + cz);
  }
  const volume = Math.abs(vol6) / 6;
  const centerOfMass: [number, number, number] =
    Math.abs(vol6) > 1e-18 ? [cx24 / (4 * vol6), cy24 / (4 * vol6), cz24 / (4 * vol6)] : [0, 0, 0];
  const mass = volume * options.densityKgM3;
  const colliders: KhrColliderSpec[] = panelCells(solid, pivot, options.group, defaultName).map(
    ({ name, vertices }) => ({
      shape: { type: 'convexHull', vertices, meshNodeName: name },
      localPosition: [0, 0, 0],
      localQuaternion: [0, 0, 0, 1],
      density: options.densityKgM3,
      ...options.colliderMaterial,
    }),
  );
  return { geometry, colliders, volume, centerOfMass, mass };
}

import type { KhrColliderSpec } from '@khr3/core';
import { BufferAttribute, BufferGeometry } from 'three';

/** Round scalar meters to 1e-3 m precision. */
function roundTo1e3M(value: number): number {
  if (!Number.isFinite(value)) return 0;
  const s = Math.round(value * 1000) / 1000;
  return Object.is(s, -0) ? 0 : s;
}

type Triple = [number, number, number];
export interface ControlSurface<Tag extends string> {
  positions: readonly Triple[];
  offsets: readonly Triple[];
  triangles: readonly Triple[];
  faceTags: readonly Tag[];
}

/**
 * Compute angle-weighted inward unit-thickness miter offsets on an indexed triangle surface so a
 * constant `thicknessM` extrusion produces uniform perpendicular wall thickness across creases
 * (`offset = -normal / max(minCos, dot(avgNormal, faceNormal))`).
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
  const accum = Array.from({ length: nVerts }, (): [number, number, number] => [0, 0, 0]);
  const incidentNormals = Array.from({ length: nVerts }, (): [number, number, number][] => []);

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
    const fn: [number, number, number] = [cx / area2, cy / area2, cz / area2];

    const pts = [a, b, c] as const;
    const ids = [ia, ib, ic] as const;
    for (let k = 0; k < 3; k++) {
      const p0 = pts[k]!, p1 = pts[(k + 1) % 3]!, p2 = pts[(k + 2) % 3]!;
      const e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
      const e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
      const l1 = Math.hypot(e1x, e1y, e1z);
      const l2 = Math.hypot(e2x, e2y, e2z);
      const cosA = l1 > 1e-12 && l2 > 1e-12 ? Math.max(-1, Math.min(1, (e1x * e2x + e1y * e2y + e1z * e2z) / (l1 * l2))) : 1;
      const w = Math.max(1e-6, Math.acos(cosA));
      const acc = accum[ids[k]!]!;
      acc[0] += fn[0] * w;
      acc[1] += fn[1] * w;
      acc[2] += fn[2] * w;
      incidentNormals[ids[k]!]!.push(fn);
    }
  }

  return accum.map((acc, idx) => {
    const len = Math.hypot(acc[0], acc[1], acc[2]);
    if (!(len > 1e-12)) return [0, -1, 0];
    const nx = acc[0] / len, ny = acc[1] / len, nz = acc[2] / len;
    const faces = incidentNormals[idx]!;
    let dotSum = 0;
    for (const fn of faces) {
      dotSum += Math.max(minCos, nx * fn[0] + ny * fn[1] + nz * fn[2]);
    }
    const avgCos = faces.length > 0 ? Math.max(minCos, dotSum / faces.length) : 1;
    const scale = -1 / avgCos;
    return [nx * scale, ny * scale, nz * scale];
  });
}

/** Extrude a face partition using shared vertex offsets. Source i has inner twin -1-i. */
export function panelSolid<Tag extends string>(
  hull: ControlSurface<Tag>,
  id: Tag,
  thicknessM: number,
  quantize: (meters: number) => number = roundTo1e3M,
) {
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
      l = positions.push(hull.positions[g]!) - 1;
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
      l =
        positions.push([
          quantize(p[0] + o[0] * thicknessM),
          quantize(p[1] + o[1] * thicknessM),
          quantize(p[2] + o[2] * thicknessM),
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

/**
 * Split the outer skin into convex cells, keeping each sampled vertex with its inner twin.
 * The caller groups only faces that may share a convex envelope (never across a hole).
 */
export function panelCells(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds: readonly number[];
  },
  pivot: readonly number[],
  group: (face: Triple[]) => string,
): { name: string; vertices: Float32Array<ArrayBuffer> }[] {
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
 * Build an indexed `BufferGeometry` directly from `panelSolid`, preserving exact vertex positions
 * and `sourceIds` (exposed on `geometry.userData.sourceIds`). Optionally translates vertex coordinates
 * into a local body `pivot` frame `[px, py, pz]`.
 */
export function panelGeometry(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
    sourceIds?: readonly number[];
  },
  pivot: readonly [number, number, number] = [0, 0, 0],
): BufferGeometry {
  const positions = new Float32Array(solid.positions.length * 3);
  for (let i = 0; i < solid.positions.length; i++) {
    const p = solid.positions[i]!;
    positions[i * 3] = p[0] - pivot[0];
    positions[i * 3 + 1] = p[1] - pivot[1];
    positions[i * 3 + 2] = p[2] - pivot[2];
  }
  const indices = new Uint32Array(solid.triangles.length * 3);
  for (let i = 0; i < solid.triangles.length; i++) {
    const t = solid.triangles[i]!;
    indices[i * 3] = t[0];
    indices[i * 3 + 1] = t[1];
    indices[i * 3 + 2] = t[2];
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setIndex(new BufferAttribute(indices, 1));
  if (solid.sourceIds) {
    geometry.userData.sourceIds = [...solid.sourceIds];
  }
  geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

/** Exact closed-mesh signed volume (`m^3`), centroid (`m`), and mass (`kg`) of a `panelSolid` relative to `pivot`. */
export function panelVolume(
  solid: {
    positions: readonly Triple[];
    triangles: readonly Triple[];
  },
  densityKgM3 = 1,
  pivot: readonly [number, number, number] = [0, 0, 0],
): { volume: number; centerOfMass: [number, number, number]; mass: number } {
  if (!Number.isFinite(densityKgM3) || densityKgM3 <= 0) {
    throw new RangeError('Expected positive finite densityKgM3');
  }
  let vol6 = 0;
  let cx24 = 0;
  let cy24 = 0;
  let cz24 = 0;
  for (const [ia, ib, ic] of solid.triangles) {
    const a = solid.positions[ia]!, b = solid.positions[ib]!, c = solid.positions[ic]!;
    const ax = a[0] - pivot[0], ay = a[1] - pivot[1], az = a[2] - pivot[2];
    const bx = b[0] - pivot[0], by = b[1] - pivot[1], bz = b[2] - pivot[2];
    const cx = c[0] - pivot[0], cy = c[1] - pivot[1], cz = c[2] - pivot[2];
    const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    vol6 += det;
    cx24 += det * (ax + bx + cx);
    cy24 += det * (ay + by + cy);
    cz24 += det * (az + bz + cz);
  }
  const volume = Math.abs(vol6) / 6;
  const centerOfMass: [number, number, number] =
    Math.abs(vol6) > 1e-15 ? [cx24 / (4 * vol6), cy24 / (4 * vol6), cz24 / (4 * vol6)] : [0, 0, 0];
  return { volume, centerOfMass, mass: volume * densityKgM3 };
}

/**
 * Package a `panelSolid` directly into a `{ geometry, colliders, volume, centerOfMass, mass }` payload
 * in `pivot` local coordinates, ready for `asset.addBody(name, { position: pivot, solid: panelPayload(...) })`.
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
  const pivot: [number, number, number] = options.pivot ? [options.pivot[0], options.pivot[1], options.pivot[2]] : [0, 0, 0];
  const defaultName = solid.id ? `${solid.id}_Hull` : 'Panel_Hull';
  const group = options.group ?? (() => defaultName);
  const { volume, centerOfMass, mass } = panelVolume(solid, options.densityKgM3, pivot);
  const geometry = panelGeometry(solid, pivot);
  const colliders = panelColliders(solid, pivot, group, {
    density: options.densityKgM3,
    ...options.colliderMaterial,
  });
  return { geometry, colliders, volume, centerOfMass, mass };
}

/** Converts `panelCells` directly into `KhrColliderSpec[]` convex-hull colliders. */
export function panelColliders(
  solid: { positions: readonly Triple[]; triangles: readonly Triple[]; sourceIds: readonly number[] },
  pivot: readonly number[],
  group: (face: Triple[]) => string,
  options: Pick<KhrColliderSpec, 'density' | 'friction' | 'staticFriction' | 'dynamicFriction' | 'restitution'> = {},
): KhrColliderSpec[] {
  return panelCells(solid, pivot, group).map(({ name, vertices }) => ({
    shape: { type: 'convexHull', vertices, meshNodeName: name },
    localPosition: [0, 0, 0],
    localQuaternion: [0, 0, 0, 1],
    ...options,
  }));
}

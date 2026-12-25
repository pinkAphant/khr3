import { COS12, SIN12, toFloat } from '@khr3/c12';
import type { KhrColliderSpec, Vec3Tuple } from '@khr3/core';
import { BufferAttribute, BufferGeometry, ShapeUtils, Vector2 } from 'three';
import type { Vec2 } from './types.js';

/** A simple outline with disjoint interior cutouts, or a radial section. All dimensions in meters.
 * Segments count the occupied sweep (one turn for rings, half a turn for arches). */
export type SolidProfile =
  | {
      kind: 'annulus' | 'arch';
      diameterM: number;
      boreM: number;
      segments: number;
    }
  | {
      kind: 'polygon';
      outline: readonly Vec2[];
    }
  | {
      kind: 'perforated';
      outline: readonly Vec2[];
      holes: readonly (readonly Vec2[])[];
    }
  | {
      kind: 'door';
      widthM: number;
      heightM: number;
      openingWidthM: number;
      openingHeightM: number;
    };

export interface ProfileSolidSpec {
  profile: SolidProfile;
  depthM: number;
  densityKgM3: number;
  name: string;
}

interface Drawing {
  points: Vec2[];
  /** Counterclockwise convex faces. Each edge has one or two owners. */
  cells: number[][];
}

function positive(...values: number[]): void {
  if (!values.every((n) => Number.isFinite(n) && n > 0))
    throw new RangeError('Expected positive finite dimensions');
}

function radial({
  diameterM,
  boreM,
  segments,
  kind,
}: Extract<SolidProfile, { kind: 'annulus' | 'arch' }>): Drawing {
  const open = kind === 'arch';
  positive(diameterM);
  if (
    !Number.isInteger(segments) ||
    segments < 3 ||
    segments > 240 ||
    !(boreM >= 0 && boreM < diameterM) ||
    (open && !boreM) ||
    (boreM && boreM < 0.001)
  )
    throw new RangeError('Invalid sweep, bore or segment count');
  const count = open ? segments + 1 : segments;
  const steps = open ? segments * 2 : segments;
  const points: Vec2[] = [];
  const cells: number[][] = [];
  for (let i = 0; i < count; i++) {
    const yaw = (i * 12) / steps;
    const a = (2 * Math.PI * i) / steps;
    const x = Number.isInteger(yaw) ? toFloat(COS12[yaw]!) : Math.cos(a);
    const y = Number.isInteger(yaw) ? toFloat(SIN12[yaw]!) : Math.sin(a);
    points.push([(diameterM * x) / 2, (diameterM * y) / 2]);
    if (boreM) points.push([(boreM * x) / 2, (boreM * y) / 2]);
  }
  if (!boreM) points.push([0, 0]);
  for (let i = 0; i < segments; i++) {
    const j = (i + 1) % count;
    cells.push(boreM ? [2 * i, 2 * j, 2 * j + 1, 2 * i + 1] : [i, j, count]);
  }
  return { points, cells };
}

function draw(profile: SolidProfile): Drawing {
  if (profile.kind === 'door') {
    const { widthM, heightM, openingWidthM, openingHeightM } = profile;
    positive(widthM, heightM, openingWidthM, openingHeightM);
    if (openingWidthM >= widthM || openingHeightM >= heightM)
      throw new RangeError('Door opening outside frame');
    const w = widthM / 2,
      x = openingWidthM / 2,
      h = heightM / 2,
      y = openingHeightM - h;
    return {
      points: [
        [-w, -h],
        [-x, -h],
        [-x, y],
        [-w, h],
        [x, y],
        [w, h],
        [x, -h],
        [w, -h],
      ],
      cells: [
        [0, 1, 2, 3],
        [3, 2, 4, 5],
        [4, 6, 7, 5],
      ],
    };
  }
  if (profile.kind === 'polygon') {
    if (profile.outline.length < 3) throw new RangeError('Empty boundary');
    const vecs = profile.outline.map(([x, y]) => new Vector2(x, y));
    if (ShapeUtils.isClockWise(vecs)) vecs.reverse();
    const points: Vec2[] = vecs.map((v) => [v.x, v.y]);
    if (new Set(points.map((p) => p.join(','))).size !== points.length)
      throw new RangeError('Use distinct points and leave loops unclosed');
    const area2 = Math.abs(ShapeUtils.area(vecs));
    if (!(area2 > 0)) throw new RangeError('Degenerate polygon outline');
    let convex = true;
    for (let i = 0; i < points.length; i++) {
      const a = points[i]!;
      const b = points[(i + 1) % points.length]!;
      const c = points[(i + 2) % points.length]!;
      const cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
      if (cross < -1e-10) {
        convex = false;
        break;
      }
    }
    if (convex) {
      return { points, cells: [points.map((_, i) => i)] };
    }
    return draw({ kind: 'perforated', outline: points, holes: [] });
  }
  if (profile.kind !== 'perforated') return radial(profile);
  const loops = [profile.outline, ...profile.holes].map((loop, idx) => {
    if (loop.length < 3) throw new RangeError('Empty boundary');
    const vecs = loop.map(([x, y]) => new Vector2(x, y));
    // ShapeUtils.triangulateShape reverses CW contours and CCW holes in place; orient before
    // flattening so returned cell indices always match `points`.
    const isCW = ShapeUtils.isClockWise(vecs);
    return idx === 0 ? (isCW ? vecs.reverse() : vecs) : isCW ? vecs : vecs.reverse();
  });
  const points: Vec2[] = loops.flat().map((v) => [v.x, v.y]);
  if (new Set(points.map((p) => p.join(','))).size !== points.length)
    throw new RangeError('Use distinct points and leave loops unclosed');
  const cells: number[][] = ShapeUtils.triangulateShape(loops[0]!, loops.slice(1));
  const area = (loop: Vector2[]) => Math.abs(ShapeUtils.area(loop));
  const expected = area(loops[0]!) - loops.slice(1).reduce((sum, hole) => sum + area(hole), 0);
  const vertices = loops.flat();
  // Earcut can bridge aligned holes with a single long edge. Split it at
  // every intervening source ID so adjoining prisms have identical edges.
  if (cells.length < points.length + 2 * profile.holes.length - 2) {
    const maxSplits = points.length * 4;
    let splits = 0;
    for (let i = 0; i < cells.length && splits < maxSplits; i++) {
      const cell = cells[i]!;
      for (let j = 0; j < 3; j++) {
        const a = cell[j]!,
          b = cell[(j + 1) % 3]!,
          c = cell[(j + 2) % 3]!;
        const [x, y] = points[a]!,
          [u, v] = points[b]!;
        const dx = u - x,
          dy = v - y;
        const lenSq = dx * dx + dy * dy;
        if (!(lenSq > 0)) continue;
        const k = points.findIndex(([p, q], idx) => {
          if (idx === a || idx === b || idx === c) return false;
          const rx = p - x,
            ry = q - y;
          const proj = rx * dx + ry * dy;
          return (
            proj > lenSq * 1e-12 &&
            proj < lenSq * (1 - 1e-12) &&
            Math.abs(rx * dy - ry * dx) <= lenSq * 1e-11
          );
        });
        if (k < 0) continue;
        cells[i--] = [a, k, c];
        cells.push([k, b, c]);
        splits++;
        break;
      }
    }
  }
  const actual = cells.reduce((sum, ids) => sum + area(ids.map((i) => vertices[i]!)), 0);
  if (
    !(expected > 0) ||
    Math.abs(expected - actual) > expected * 1e-8 ||
    cells.length !== points.length + 2 * profile.holes.length - 2
  )
    throw new RangeError('Invalid outline or overlapping cutouts');
  return { points, cells };
}

/** Extrude once. Vertex 2i is the back and 2i+1 the front of drawing point i.
 * Only unpaired edges get walls. Collider points are copied from the final Float32 buffer. */
export function profileSolid({ profile, name, depthM, densityKgM3 }: ProfileSolidSpec): {
  geometry: BufferGeometry;
  cells: number[][];
  colliders: KhrColliderSpec[];
  volume: number;
  centerOfMass: Vec3Tuple;
  mass: number;
} {
  positive(depthM, densityKgM3);
  const { points, cells } = draw(profile);
  const horizontal = profile.kind === 'annulus';
  const positions = new Float32Array(points.length * 6);
  const half = depthM / 2;
  for (const [i, [u, v]] of points.entries()) {
    positions.set(horizontal ? [u, -half, -v, u, half, -v] : [u, v, -half, u, v, half], 6 * i);
  }
  if (!positions.every(Number.isFinite)) throw new RangeError('Nonfinite profile');
  const indices: number[] = [];
  const boundary = new Map<number, [number, number]>();
  let area2 = 0,
    momentX = 0,
    momentY = 0;
  for (const cell of cells) {
    for (let i = 0; i < cell.length; i++) {
      const a = cell[i]!,
        b = cell[(i + 1) % cell.length]!;
      if (!boundary.delete(b * points.length + a)) boundary.set(a * points.length + b, [a, b]);
      const [x, y] = points[a]!,
        [u, v] = points[b]!;
      const cross = x * v - y * u;
      area2 += cross;
      momentX += (x + u) * cross;
      momentY += (y + v) * cross;
    }
    for (let i = 2; i < cell.length; i++) {
      const a = 2 * cell[0]!,
        b = 2 * cell[i - 1]!,
        c = 2 * cell[i]!;
      indices.push(a, c, b, a + 1, b + 1, c + 1);
    }
  }
  positive(area2);
  for (const [u, v] of boundary.values()) {
    const a = 2 * u,
      b = 2 * v;
    indices.push(a, b, b + 1, a, b + 1, a + 1);
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  // Keeps indexed seam ownership intact; materials should use flatShading for crisp edges.
  geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  const collider = (shape: KhrColliderSpec['shape']): KhrColliderSpec => ({
    shape,
    localPosition: [0, 0, 0],
    localQuaternion: [0, 0, 0, 1],
    density: densityKgM3,
  });
  const cylinder = horizontal && profile.boreM === 0;
  const r = horizontal ? profile.diameterM / 2 : 0;
  const colliders: KhrColliderSpec[] = cylinder
    ? [collider({ type: 'cylinder', radiusBottom: r, radiusTop: r, height: depthM })]
    : cells.map((cell, i) => {
        const vertices = new Float32Array(6 * cell.length);
        cell.forEach((id, j) => vertices.set(positions.subarray(6 * id, 6 * id + 6), 6 * j));
        return collider({ type: 'convexHull', vertices, meshNodeName: name + '_Cell_' + i });
      });
  const centerOfMass: Vec3Tuple = horizontal
    ? [0, 0, 0]
    : [momentX / (3 * area2), momentY / (3 * area2), 0];
  const volume = (cylinder ? Math.PI * r * r : area2 / 2) * depthM;
  return { geometry, cells, colliders, volume, centerOfMass, mass: volume * densityKgM3 };
}

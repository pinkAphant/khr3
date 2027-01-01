import { BufferAttribute, BufferGeometry, type Material, Quaternion, ShapeUtils, Vector2, Vector3 } from "three";
import type { KhrCadColliderSpec, KhrCadColliderMaterial, KhrCadSolidPayload, Quat, Vec2, Vec3 } from "./types.js";

/** Cosines of the twelve 30-degree steps, exact at the quarter turns and halves. */
const R = Math.sqrt(3) / 2;
const COS12 = [1, R, 0.5, 0, -0.5, -R, -1, -R, -0.5, 0, 0.5, R];

export type SolidProfile =
  | { kind: "annulus"; diameterM: number; boreM: number; segments: number }
  | { kind: "arch"; diameterM: number; boreM: number; segments: number }
  | { kind: "door"; widthM: number; heightM: number; openingWidthM: number; openingHeightM: number }
  | { kind: "polygon"; outline: readonly Vec2[] }
  | { kind: "perforated"; outline: readonly Vec2[]; holes: readonly (readonly Vec2[])[] };

export interface ProfileSolidOptions {
  profile: SolidProfile;
  name: string;
  depthM: number;
  densityKgM3: number;
  at?: Vec3;
  quat?: Quat;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
}

function positive(...values: number[]): void {
  if (!values.every((n) => Number.isFinite(n) && n > 0)) {
    throw new RangeError("Expected positive finite dimensions");
  }
}

function assertDistinctPoints(points: readonly Vec2[]): void {
  for (let i = 0; i < points.length; i++) {
    const [ax, ay] = points[i]!;
    if (!Number.isFinite(ax) || !Number.isFinite(ay)) throw new RangeError("Nonfinite profile");
    for (let j = i + 1; j < points.length; j++) {
      const [bx, by] = points[j]!;
      if (Math.hypot(ax - bx, ay - by) <= 1e-9) {
        throw new RangeError("Duplicate or coincident profile vertices");
      }
    }
  }
}

function isConvexCell(points: readonly Vec2[], ids: readonly number[]): boolean {
  const n = ids.length;
  if (n < 3) return false;
  let sign = 0;
  for (let i = 0; i < n; i++) {
    const [ax, ay] = points[ids[i]!]!;
    const [bx, by] = points[ids[(i + 1) % n]!]!;
    const [cx, cy] = points[ids[(i + 2) % n]!]!;
    const cross = (bx - ax) * (cy - by) - (by - ay) * (cx - bx);
    const edgeScale = Math.hypot(bx - ax, by - ay) * Math.hypot(cx - bx, cy - by);
    if (Math.abs(cross) <= 1e-11 * Math.max(1e-12, edgeScale)) continue;
    const s = cross > 0 ? 1 : -1;
    if (sign !== 0 && s !== sign) return false;
    sign = s;
  }
  return sign > 0;
}

/** Hertel-Mehlhorn greedy diagonal removal merging adjacent triangles into minimal convex polygons. */
function mergeConvexCells(points: readonly Vec2[], triangles: number[][]): number[][] {
  const cells: Array<number[] | null> = triangles.map((t) => [...t]);
  // Map directed edge "u,v" -> cell index owning (u -> v)
  const edgeOwner = new Map<string, number>();
  const indexCell = (ci: number, poly: readonly number[]) => {
    for (let k = 0; k < poly.length; k++) {
      edgeOwner.set(`${poly[k]!},${poly[(k + 1) % poly.length]!}`, ci);
    }
  };
  const unindexCell = (ci: number, poly: readonly number[]) => {
    for (let k = 0; k < poly.length; k++) {
      const key = `${poly[k]!},${poly[(k + 1) % poly.length]!}`;
      if (edgeOwner.get(key) === ci) edgeOwner.delete(key);
    }
  };
  for (let i = 0; i < cells.length; i++) indexCell(i, cells[i]!);

  let merged = true;
  while (merged) {
    merged = false;
    outer: for (let i = 0; i < cells.length; i++) {
      const a = cells[i];
      if (!a) continue;
      for (let ei = 0; ei < a.length; ei++) {
        const u = a[ei]!,
          v = a[(ei + 1) % a.length]!;
        const j = edgeOwner.get(`${v},${u}`);
        if (j === undefined || j <= i) continue;
        const b = cells[j];
        if (!b) continue;
        let ej = -1;
        for (let k = 0; k < b.length; k++) {
          if (b[k] === v && b[(k + 1) % b.length] === u) {
            ej = k;
            break;
          }
        }
        if (ej < 0) continue;
        const candidate: number[] = [];
        for (let k = 0; k < a.length; k++) {
          candidate.push(a[(ei + 1 + k) % a.length]!);
        }
        for (let m = 2; m < b.length; m++) {
          candidate.push(b[(ej + m) % b.length]!);
        }
        if (isConvexCell(points, candidate)) {
          unindexCell(i, a);
          unindexCell(j, b);
          cells[i] = candidate;
          cells[j] = null;
          indexCell(i, candidate);
          merged = true;
          break outer;
        }
      }
    }
  }
  return cells.filter((c): c is number[] => c !== null);
}

function radial(profile: Extract<SolidProfile, { kind: "annulus" | "arch" }>): { points: Vec2[]; cells: number[][] } {
  const { diameterM, boreM, segments, kind } = profile;
  const open = kind === "arch";
  positive(diameterM);
  if (
    !Number.isInteger(segments) ||
    segments < 3 ||
    !(boreM >= 0 && boreM < diameterM) ||
    (open && !boreM)
  ) {
    throw new RangeError("Invalid sweep, bore or segment count");
  }
  const count = open ? segments + 1 : segments;
  const steps = open ? segments * 2 : segments;
  const points: Vec2[] = [];
  const cells: number[][] = [];
  for (let i = 0; i < count; i++) {
    const yaw = (i * 12) / steps;
    const a = (2 * Math.PI * i) / steps;
    const x = Number.isInteger(yaw) ? COS12[yaw % 12]! : Math.cos(a);
    const y = Number.isInteger(yaw) ? COS12[(yaw + 9) % 12]! : Math.sin(a);
    points.push([(diameterM * x) / 2, (diameterM * y) / 2]);
    if (boreM > 0) points.push([(boreM * x) / 2, (boreM * y) / 2]);
  }
  if (!boreM) points.push([0, 0]);
  for (let i = 0; i < segments; i++) {
    const j = (i + 1) % count;
    cells.push(boreM > 0 ? [2 * i, 2 * j, 2 * j + 1, 2 * i + 1] : [i, j, count]);
  }
  return { points, cells };
}

function asAxisAlignedRect(poly: readonly Vec2[]): { minX: number; maxX: number; minY: number; maxY: number } | null {
  if (poly.length !== 4) return null;
  let minX = Infinity,
    maxX = -Infinity,
    minY = Infinity,
    maxY = -Infinity;
  let area2 = 0;
  for (let i = 0; i < 4; i++) {
    const [x, y] = poly[i]!;
    const [u, v] = poly[(i + 1) % 4]!;
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
    area2 += x * v - y * u;
  }
  const w = maxX - minX;
  const h = maxY - minY;
  const rectArea = w * h;
  if (!(w > 1e-9 && h > 1e-9)) return null;
  if (Math.abs(Math.abs(area2) * 0.5 - rectArea) > 1e-6 * rectArea) return null;
  const tol = 1e-6 * Math.max(w, h);
  for (const [x, y] of poly) {
    const onX = Math.abs(x - minX) <= tol || Math.abs(x - maxX) <= tol;
    const onY = Math.abs(y - minY) <= tol || Math.abs(y - maxY) <= tol;
    if (!onX || !onY) return null;
  }
  return { minX, maxX, minY, maxY };
}

function draw(profile: SolidProfile): { points: Vec2[]; cells: number[][] } {
  if (profile.kind === "door") {
    const { widthM, heightM, openingWidthM, openingHeightM } = profile;
    positive(widthM, heightM, openingWidthM, openingHeightM);
    if (openingWidthM >= widthM - 1e-4 || openingHeightM >= heightM - 1e-4) {
      throw new RangeError("Door opening exceeds outer frame dimensions");
    }
    const w = widthM * 0.5;
    const h = heightM * 0.5;
    const x = openingWidthM * 0.5;
    const y = -h + openingHeightM;
    return {
      points: [
        [-w, -h], // 0
        [-x, -h], // 1
        [-x, y],  // 2
        [-x, h],  // 3
        [-w, h],  // 4
        [x, y],   // 5
        [x, h],   // 6
        [w, h],   // 7
        [x, -h],  // 8
        [w, -h],  // 9
      ],
      cells: [
        [0, 1, 2, 3, 4], // left jamb (exact rectangle)
        [2, 5, 6, 3],    // lintel (exact rectangle)
        [8, 9, 7, 6, 5], // right jamb (exact rectangle)
      ],
    };
  }
  if (profile.kind === "polygon") {
    if (profile.outline.length < 3) throw new RangeError("Empty boundary");
    const vecs = profile.outline.map(([x, y]) => new Vector2(x, y));
    if (ShapeUtils.isClockWise(vecs)) vecs.reverse();
    const points: Vec2[] = vecs.map((v) => [v.x, v.y]);
    assertDistinctPoints(points);
    const area2 = Math.abs(ShapeUtils.area(vecs));
    if (!(area2 > 0)) throw new RangeError("Degenerate polygon outline");
    const ids = points.map((_, i) => i);
    if (isConvexCell(points, ids)) {
      return { points, cells: [ids] };
    }
    return draw({ kind: "perforated", outline: points, holes: [] });
  }
  if (profile.kind !== "perforated") return radial(profile);

  if (profile.holes.length === 1) {
    const outer = asAxisAlignedRect(profile.outline);
    const hole = asAxisAlignedRect(profile.holes[0]!);
    if (
      outer &&
      hole &&
      outer.minX < hole.minX - 1e-9 &&
      hole.maxX < outer.maxX - 1e-9 &&
      outer.minY < hole.minY - 1e-9 &&
      hole.maxY < outer.maxY - 1e-9
    ) {
      // Exact 4-box orthogonal partition with shared vertices (zero T-junctions, 4 pure KHR implicit boxes)
      const points: Vec2[] = [
        [outer.minX, outer.minY], // 0
        [hole.minX, outer.minY], // 1
        [hole.maxX, outer.minY], // 2
        [outer.maxX, outer.minY], // 3
        [outer.maxX, outer.maxY], // 4
        [hole.maxX, outer.maxY], // 5
        [hole.minX, outer.maxY], // 6
        [outer.minX, outer.maxY], // 7
        [hole.minX, hole.minY], // 8
        [hole.maxX, hole.minY], // 9
        [hole.maxX, hole.maxY], // 10
        [hole.minX, hole.maxY], // 11
      ];
      return {
        points,
        cells: [
          [0, 1, 8, 11, 6, 7], // left bar
          [2, 3, 4, 5, 10, 9], // right bar
          [1, 2, 9, 8], // bottom bar
          [11, 10, 5, 6], // top bar
        ],
      };
    }
  }

  const loops = [profile.outline, ...profile.holes].map((loop, idx) => {
    if (loop.length < 3) throw new RangeError("Empty boundary");
    const vecs = loop.map(([x, y]) => new Vector2(x, y));
    const isCW = ShapeUtils.isClockWise(vecs);
    return idx === 0 ? (isCW ? vecs.reverse() : vecs) : isCW ? vecs : vecs.reverse();
  });
  const points: Vec2[] = loops.flat().map((v) => [v.x, v.y]);
  assertDistinctPoints(points);
  const cells = ShapeUtils.triangulateShape(loops[0]!, loops.slice(1));
  const area = (loop: Vector2[]) => Math.abs(ShapeUtils.area(loop));
  const expected = area(loops[0]!) - loops.slice(1).reduce((sum, hole) => sum + area(hole), 0);
  const vertices = loops.flat();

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
  ) {
    throw new RangeError("Invalid outline or overlapping cutouts");
  }
  return { points, cells: mergeConvexCells(points, cells) };
}

export interface ProfileSolidResult extends KhrCadSolidPayload {
  mass: number;
  colliders: KhrCadColliderSpec[];
  cells: number[][];
}

/**
 * Extrudes a 2D profile into a single shared-vertex 2-manifold `BufferGeometry` (omitting `NORMAL`
 * per glTF 2.0 §3.7.2.1) and minimal Hertel-Mehlhorn convex prism cell colliders (promoting solid
 * `boreM === 0` annuli directly to analytical `KHR_implicit_shapes` `cylinder`).
 */
export function profileSolid(options: ProfileSolidOptions): ProfileSolidResult {
  const { profile, name, depthM, densityKgM3 } = options;
  positive(depthM, densityKgM3);
  const { points, cells } = draw(profile);
  const horizontal = profile.kind === "annulus";
  const half = depthM * 0.5;
  const posOffset = new Vector3(...(options.at ?? [0, 0, 0]));
  const rot = options.quat ? new Quaternion(...options.quat).normalize() : new Quaternion(0, 0, 0, 1);

  const positions = new Float32Array(points.length * 6);
  const tmp = new Vector3();
  for (let i = 0; i < points.length; i++) {
    const [x, y] = points[i]!;
    // Back vertex 2i, front vertex 2i+1
    if (horizontal) {
      tmp.set(x, -half, -y).applyQuaternion(rot).add(posOffset);
      positions.set([tmp.x, tmp.y, tmp.z], 6 * i);
      tmp.set(x, +half, -y).applyQuaternion(rot).add(posOffset);
      positions.set([tmp.x, tmp.y, tmp.z], 6 * i + 3);
    } else {
      tmp.set(x, y, -half).applyQuaternion(rot).add(posOffset);
      positions.set([tmp.x, tmp.y, tmp.z], 6 * i);
      tmp.set(x, y, +half).applyQuaternion(rot).add(posOffset);
      positions.set([tmp.x, tmp.y, tmp.z], 6 * i + 3);
    }
  }

  const boundary = new Map<string, [number, number]>();
  const indices: number[] = [];
  let area2 = 0;
  let momentX = 0;
  let momentY = 0;

  for (const cell of cells) {
    for (let i = 0; i < cell.length; i++) {
      const a = cell[i]!,
        b = cell[(i + 1) % cell.length]!;
      const rev = `${b},${a}`;
      if (boundary.has(rev)) boundary.delete(rev);
      else boundary.set(`${a},${b}`, [a, b]);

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
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  const qTuple = rot.toArray() as unknown as Quat;
  const isSolidCylinder = horizontal && profile.boreM === 0 && (profile.segments ?? 12) >= 12;
  const r = horizontal ? profile.diameterM * 0.5 : 0;

  const tryRectBoxCollider = (cell: readonly number[]): KhrCadColliderSpec | null => {
    let minX = Infinity,
      maxX = -Infinity,
      minY = Infinity,
      maxY = -Infinity;
    let cellArea2 = 0;
    for (let i = 0; i < cell.length; i++) {
      const [x, y] = points[cell[i]!]!;
      const [u, v] = points[cell[(i + 1) % cell.length]!]!;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      cellArea2 += x * v - y * u;
    }
    const area = Math.abs(cellArea2) * 0.5;
    if (!(area > 1e-12)) return null;

    // 1. Axis-aligned rectangle (handles extra collinear vertices along edges)
    const aabbW = maxX - minX;
    const aabbH = maxY - minY;
    const aabbArea = aabbW * aabbH;
    const tol = 1e-6 * Math.max(aabbW, aabbH);
    if (aabbW > 1e-9 && aabbH > 1e-9 && Math.abs(area - aabbArea) <= 1e-6 * aabbArea) {
      let allOnBorder = true;
      for (const id of cell) {
        const [x, y] = points[id]!;
        const onX = Math.abs(x - minX) <= tol || Math.abs(x - maxX) <= tol;
        const onY = Math.abs(y - minY) <= tol || Math.abs(y - maxY) <= tol;
        if (!onX && !onY) {
          allOnBorder = false;
          break;
        }
      }
      if (allOnBorder) {
        const cx = (minX + maxX) * 0.5;
        const cy = (minY + maxY) * 0.5;
        const localCenter = horizontal ? new Vector3(cx, 0, -cy) : new Vector3(cx, cy, 0);
        localCenter.applyQuaternion(rot).add(posOffset);
        const size: Vec3 = horizontal ? [aabbW, depthM, aabbH] : [aabbW, aabbH, depthM];
        return {
          shape: { type: "box", size },
          localPosition: [localCenter.x, localCenter.y, localCenter.z],
          localQuaternion: qTuple,
          density: densityKgM3,
          ...options.colliderMaterial,
        };
      }
    }

    // 2. Arbitrary oriented 4-vertex rectangle
    if (cell.length === 4) {
      const p0 = points[cell[0]!]!;
      const p1 = points[cell[1]!]!;
      const p2 = points[cell[2]!]!;
      const p3 = points[cell[3]!]!;
      const e0x = p1[0] - p0[0],
        e0y = p1[1] - p0[1];
      const e1x = p2[0] - p1[0],
        e1y = p2[1] - p1[1];
      const e2x = p3[0] - p2[0],
        e2y = p3[1] - p2[1];
      const e3x = p0[0] - p3[0],
        e3y = p0[1] - p3[1];
      const l0 = Math.hypot(e0x, e0y);
      const l1 = Math.hypot(e1x, e1y);
      const l2 = Math.hypot(e2x, e2y);
      const l3 = Math.hypot(e3x, e3y);
      const orthoTol = 1e-5 * Math.max(l0, l1, l2, l3);
      if (
        l0 > 1e-9 &&
        l1 > 1e-9 &&
        Math.abs(l0 - l2) <= orthoTol &&
        Math.abs(l1 - l3) <= orthoTol &&
        Math.abs(e0x * e1x + e0y * e1y) <= orthoTol * Math.max(l0, l1) &&
        Math.abs(e1x * e2x + e1y * e2y) <= orthoTol * Math.max(l1, l2)
      ) {
        const cx = (p0[0] + p1[0] + p2[0] + p3[0]) * 0.25;
        const cy = (p0[1] + p1[1] + p2[1] + p3[1]) * 0.25;
        const theta = Math.atan2(e0y, e0x);
        const cellRot = new Quaternion().setFromAxisAngle(
          horizontal ? new Vector3(0, 1, 0) : new Vector3(0, 0, 1),
          theta,
        );
        const combinedRot = rot.clone().multiply(cellRot).normalize();
        const localCenter = horizontal ? new Vector3(cx, 0, -cy) : new Vector3(cx, cy, 0);
        localCenter.applyQuaternion(rot).add(posOffset);
        const size: Vec3 = horizontal ? [l0, depthM, l1] : [l0, l1, depthM];
        return {
          shape: { type: "box", size },
          localPosition: [localCenter.x, localCenter.y, localCenter.z],
          localQuaternion: [combinedRot.x, combinedRot.y, combinedRot.z, combinedRot.w],
          density: densityKgM3,
          ...options.colliderMaterial,
        };
      }
    }
    return null;
  };

  const colliders: KhrCadColliderSpec[] = isSolidCylinder
    ? [
        {
          shape: { type: "cylinder", radiusBottom: r, radiusTop: r, height: depthM },
          localPosition: [posOffset.x, posOffset.y, posOffset.z],
          localQuaternion: qTuple,
          density: densityKgM3,
          ...options.colliderMaterial,
        },
      ]
    : cells.map((cell, i) => {
        const boxCol = tryRectBoxCollider(cell);
        if (boxCol) return boxCol;
        const vertices = new Float32Array(6 * cell.length);
        cell.forEach((id, j) => vertices.set(positions.subarray(6 * id, 6 * id + 6), 6 * j));
        return {
          shape: { type: "convexHull", vertices, meshNodeName: `${name}_Cell_${i}` },
          localPosition: [0, 0, 0],
          localQuaternion: [0, 0, 0, 1],
          density: densityKgM3,
          ...options.colliderMaterial,
        };
      });

  const localComVec = horizontal
    ? new Vector3(0, 0, 0)
    : new Vector3(momentX / (3 * area2), momentY / (3 * area2), 0);
  localComVec.applyQuaternion(rot).add(posOffset);
  const centerOfMass: Vec3 = [localComVec.x, localComVec.y, localComVec.z];
  const volume = isSolidCylinder ? Math.PI * r * r * depthM : (area2 * 0.5) * depthM;

  return {
    name,
    geometry,
    ...(options.material ? { material: options.material } : {}),
    cells,
    colliders,
    volume,
    centerOfMass,
    mass: volume * densityKgM3,
  };
}

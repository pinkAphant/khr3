import { radiansPerDegree } from "./units.js";
import {
  BufferAttribute,
  BufferGeometry,
  type Material,
  Quaternion,
  ShapeUtils,
  Vector2,
  Vector3,
} from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import type { KhrCadColliderMaterial, KhrCadColliderSpec, KhrCadSolidPayload, Quat, Vec2, Vec3 } from "./types.js";

const POLE_EPS = 1e-9;

export type SolidMeshColliderMode = "convexHull" | "segments" | "trimesh";

export interface RevolveSolidOptions {
  name?: string;
  /** 2D `[radius, y]` profile points (`radius >= 0`). Close the loop (`first === last`) for hollow rings/tori. */
  profile: readonly Vec2[];
  /** Number of radial segments (`3..240`, default `24`). */
  segments?: number;
  /** Revolution sweep angle in degrees (`(0, 360]`, default `360`). */
  angleDeg?: number;
  angleRad?: number;
  at?: Vec3;
  quat?: Quat;
  densityKgM3?: number;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
  colliderMode?: SolidMeshColliderMode;
}

export function geometryVolumeAndCom(geometry: BufferGeometry): { volume: number; centerOfMass: Vec3 } {
  const pos = geometry.getAttribute("position") as BufferAttribute | undefined;
  const idx = geometry.index;
  const count = idx ? idx.count : (pos?.count ?? 0);
  if (!pos || count < 3) return { volume: 0, centerOfMass: [0, 0, 0] };

  let vol6 = 0;
  let cx24 = 0;
  let cy24 = 0;
  let cz24 = 0;
  for (let i = 0; i + 2 < count; i += 3) {
    const ia = idx ? idx.getX(i) : i;
    const ib = idx ? idx.getX(i + 1) : i + 1;
    const ic = idx ? idx.getX(i + 2) : i + 2;
    const ax = pos.getX(ia);
    const ay = pos.getY(ia);
    const az = pos.getZ(ia);
    const bx = pos.getX(ib);
    const by = pos.getY(ib);
    const bz = pos.getZ(ib);
    const cx = pos.getX(ic);
    const cy = pos.getY(ic);
    const cz = pos.getZ(ic);
    const det = ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    vol6 += det;
    cx24 += det * (ax + bx + cx);
    cy24 += det * (ay + by + cy);
    cz24 += det * (az + bz + cz);
  }
  const volume = Math.abs(vol6) / 6;
  const centerOfMass: Vec3 =
    Math.abs(vol6) > 1e-18 ? [cx24 / (4 * vol6), cy24 / (4 * vol6), cz24 / (4 * vol6)] : [0, 0, 0];
  return { volume, centerOfMass };
}

/**
 * Revolves a 2D `[r, y]` profile around `+Y` into a single shared-vertex watertight 2-manifold
 * `BufferGeometry` (omitting `NORMAL` per glTF 2.0 §3.7.2.1), with analytical volume/COM and
 * `convexHull`, wedge `segments`, or `trimesh` colliders.
 */
export function revolveSolid(options: RevolveSolidOptions): KhrCadSolidPayload {
  const segments = options.segments ?? 24;
  if (options.angleRad !== undefined && options.angleDeg !== undefined) throw new RangeError("Conflicting angle units");
  const angleRad = options.angleRad ?? (options.angleDeg ?? 360) * radiansPerDegree;
  if (!Number.isInteger(segments) || segments < 3 || segments > 240) {
    throw new RangeError(`revolveSolid segments must be an integer in [3, 240] (got ${segments})`);
  }
  if (!Number.isFinite(angleRad) || !(angleRad > 0 && angleRad <= 2 * Math.PI)) {
    throw new RangeError(`revolveSolid angle must lie in (0, 2π] (got ${angleRad})`);
  }
  if (options.densityKgM3 !== undefined && (!Number.isFinite(options.densityKgM3) || options.densityKgM3 <= 0)) {
    throw new RangeError("revolveSolid densityKgM3 must be positive and finite");
  }
  if (!Array.isArray(options.profile) || options.profile.length < 2) {
    throw new RangeError("revolveSolid requires at least 2 [radius, y] profile points");
  }

  const raw: Vec2[] = options.profile.map(([r, y]) => {
    if (!Number.isFinite(r) || !Number.isFinite(y) || r < -POLE_EPS) {
      throw new RangeError(`revolveSolid profile point [${r}, ${y}] must be finite with radius >= 0`);
    }
    return [r <= POLE_EPS ? 0 : r, y];
  });

  const closedLoop =
    raw.length >= 3 && Math.hypot(raw[0]![0] - raw[raw.length - 1]![0], raw[0]![1] - raw[raw.length - 1]![1]) <= POLE_EPS;
  const pts: Vec2[] = closedLoop ? raw.slice(0, -1) : [...raw];

  for (let i = 0; i < pts.length; i++) {
    const cur = pts[i]!;
    const next = pts[(i + 1) % pts.length]!;
    if (!closedLoop && i === pts.length - 1) break;
    if (Math.hypot(next[0] - cur[0], next[1] - cur[1]) <= POLE_EPS) {
      throw new RangeError("revolveSolid profile contains consecutive duplicate points");
    }
  }

  const full = Math.abs(angleRad - 2 * Math.PI) <= 1e-7;
  if (!closedLoop) {
    if (pts[0]![0] > POLE_EPS) pts.unshift([0, pts[0]![1]]);
    if (pts[pts.length - 1]![0] > POLE_EPS) pts.push([0, pts[pts.length - 1]![1]]);
  }
  if (pts.length < 3) {
    throw new RangeError("revolveSolid profile encloses zero area");
  }

  const posOffset = new Vector3(...(options.at ?? [0, 0, 0]));
  const rot = options.quat ? new Quaternion(...options.quat).normalize() : new Quaternion(0, 0, 0, 1);
  const tmp = new Vector3();

  const positionsArr: number[] = [];
  const pushVertex = (x: number, y: number, z: number): number => {
    tmp.set(x, y, z).applyQuaternion(rot).add(posOffset);
    const id = positionsArr.length / 3;
    positionsArr.push(tmp.x, tmp.y, tmp.z);
    return id;
  };

  const ringCount = full ? segments : segments + 1;

  const rows: (number | number[])[] = pts.map(([r, y]) => {
    if (r <= POLE_EPS) return pushVertex(0, y, 0);
    const ring: number[] = [];
    for (let j = 0; j < ringCount; j++) {
      const theta = full ? (2 * Math.PI * j) / segments : (angleRad * j) / segments;
      ring.push(pushVertex(r * Math.cos(theta), y, -r * Math.sin(theta)));
    }
    return ring;
  });

  const vertexAt = (k: number, j: number): number => {
    const row = rows[k]!;
    return typeof row === "number" ? row : row[j]!;
  };

  const indices: number[] = [];
  const edgePairs = closedLoop ? pts.length : pts.length - 1;
  for (let k = 0; k < edgePairs; k++) {
    const kNext = (k + 1) % pts.length;
    const isPoleA = typeof rows[k] === "number";
    const isPoleB = typeof rows[kNext] === "number";
    if (isPoleA && isPoleB) continue;

    for (let j = 0; j < segments; j++) {
      const jNext = full ? (j + 1) % segments : j + 1;
      const a0 = vertexAt(k, j);
      const a1 = vertexAt(k, jNext);
      const b0 = vertexAt(kNext, j);
      const b1 = vertexAt(kNext, jNext);
      if (isPoleA) {
        indices.push(a0, b1, b0);
      } else if (isPoleB) {
        indices.push(a0, a1, b0);
      } else {
        indices.push(a0, a1, b1, a0, b1, b0);
      }
    }
  }

  // Cap cut cross-section ends for partial revolves (< 360°) matching side-quad winding
  if (!full) {
    const poly2 = pts.map(([r, y]) => new Vector2(r, y));
    const isCw = ShapeUtils.isClockWise(poly2);
    const triPoly = isCw ? poly2.slice().reverse() : poly2;
    const mapIdx = (i: number) => (isCw ? pts.length - 1 - i : i);
    const capTris = ShapeUtils.triangulateShape(triPoly, []);
    for (const [ia, ib, ic] of capTris) {
      const a = mapIdx(ia);
      const b = mapIdx(ib);
      const c = mapIdx(ic);
      if (isCw) {
        // Side quads for CW profile traverse a0 -> b0 at start cap, so start cap opposes with (a, c, b)
        indices.push(vertexAt(a, 0), vertexAt(c, 0), vertexAt(b, 0));
        indices.push(vertexAt(a, segments), vertexAt(b, segments), vertexAt(c, segments));
      } else {
        // Side quads for CCW profile traverse b0 -> a0 at start cap, so start cap opposes with (a, b, c)
        indices.push(vertexAt(a, 0), vertexAt(b, 0), vertexAt(c, 0));
        indices.push(vertexAt(a, segments), vertexAt(c, segments), vertexAt(b, segments));
      }
    }
  }

  const positions = new Float32Array(positionsArr);
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  ensureOutwardWinding(geometry);
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  const { volume, centerOfMass } = geometryVolumeAndCom(geometry);
  if (!(volume > 1e-12)) {
    throw new RangeError("revolveSolid produced a degenerate zero-volume mesh");
  }

  const baseName = options.name ?? "Revolve";
  const colliderMode: SolidMeshColliderMode = options.colliderMode ?? (closedLoop ? "segments" : "convexHull");
  const densityField = options.densityKgM3 !== undefined ? { density: options.densityKgM3 } : {};

  // Promote exact full-revolution cylinders, cones, and frustums to analytical KHR_implicit_shapes cylinder
  const tryImplicitCylinder = (): KhrCadColliderSpec | null => {
    if (!full || closedLoop || colliderMode !== "convexHull" || segments < 12) return null;
    let yMin = Infinity,
      yMax = -Infinity,
      maxR = 0;
    for (const [r, y] of pts) {
      if (y < yMin) yMin = y;
      if (y > yMax) yMax = y;
      if (r > maxR) maxR = r;
    }
    const height = yMax - yMin;
    if (!(height > 1e-9) || !(maxR > 1e-9)) return null;
    const tol = 1e-5 * Math.max(height, maxR);
    let rBottom = 0;
    let rTop = 0;
    for (const [r, y] of pts) {
      if (Math.abs(y - yMin) <= tol && r > rBottom) rBottom = r;
      if (Math.abs(y - yMax) <= tol && r > rTop) rTop = r;
    }
    if (rBottom <= POLE_EPS && rTop <= POLE_EPS) return null;
    for (const [r, y] of pts) {
      if (Math.abs(y - yMin) <= tol) {
        if (r > rBottom + tol) return null;
        continue;
      }
      if (Math.abs(y - yMax) <= tol) {
        if (r > rTop + tol) return null;
        continue;
      }
      const t = (y - yMin) / height;
      const expectedR = rBottom + (rTop - rBottom) * t;
      if (Math.abs(r - expectedR) > tol) return null;
    }
    const center = new Vector3(0, (yMin + yMax) * 0.5, 0).applyQuaternion(rot).add(posOffset);
    return {
      shape: {
        type: "cylinder",
        height,
        radiusBottom: rBottom <= POLE_EPS ? 0 : rBottom,
        radiusTop: rTop <= POLE_EPS ? 0 : rTop,
      },
      localPosition: [center.x, center.y, center.z],
      localQuaternion: [rot.x, rot.y, rot.z, rot.w],
      ...densityField,
      ...options.colliderMaterial,
    };
  };

  let colliders: KhrCadColliderSpec[];
  const promotedCylinder = tryImplicitCylinder();

  if (promotedCylinder) {
    colliders = [promotedCylinder];
  } else if (colliderMode === "trimesh") {
    colliders = [
      {
        shape: {
          type: "trimesh",
          vertices: new Float32Array(positions),
          indices: new Uint32Array(geometry.index!.array),
          meshNodeName: `${baseName}_Trimesh`,
        },
        localPosition: [0, 0, 0],
        localQuaternion: [0, 0, 0, 1],
        ...densityField,
        ...options.colliderMaterial,
      },
    ];
  } else if (colliderMode === "segments") {
    const stride = Math.max(1, Math.ceil(segments / 32));
    colliders = [];
    let cellIdx = 0;
    for (let jStart = 0; jStart < segments; jStart += stride) {
      const jEnd = Math.min(segments, jStart + stride);
      const idSet = new Set<number>();
      for (let k = 0; k < pts.length; k++) {
        for (let j = jStart; j <= jEnd; j++) {
          const jj = full ? j % segments : j;
          idSet.add(vertexAt(k, jj));
        }
      }
      const verts = new Float32Array(idSet.size * 3);
      let off = 0;
      for (const id of idSet) {
        verts[off++] = positions[id * 3]!;
        verts[off++] = positions[id * 3 + 1]!;
        verts[off++] = positions[id * 3 + 2]!;
      }
      colliders.push({
        shape: { type: "convexHull", vertices: verts, meshNodeName: `${baseName}_Cell_${cellIdx++}` },
        localPosition: [0, 0, 0],
        localQuaternion: [0, 0, 0, 1],
        ...densityField,
        ...options.colliderMaterial,
      });
    }
  } else {
    colliders = [
      {
        shape: {
          type: "convexHull",
          vertices: new Float32Array(positions),
          meshNodeName: `${baseName}_Hull`,
        },
        localPosition: [0, 0, 0],
        localQuaternion: [0, 0, 0, 1],
        ...densityField,
        ...options.colliderMaterial,
      },
    ];
  }

  return {
    ...(options.name ? { name: options.name } : {}),
    geometry,
    ...(options.material ? { material: options.material } : {}),
    colliders,
    volume,
    centerOfMass,
    ...(options.densityKgM3 !== undefined ? { mass: volume * options.densityKgM3 } : {}),
  };
}

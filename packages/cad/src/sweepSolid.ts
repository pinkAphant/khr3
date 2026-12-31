import { radiansPerDegree } from "./units.js";
import {
  BufferAttribute,
  BufferGeometry,
  CatmullRomCurve3,
  type Material,
  Quaternion,
  ShapeUtils,
  Vector2,
  Vector3,
} from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import { geometryVolumeAndCom, type SolidMeshColliderMode } from "./revolveSolid.js";
import type { KhrCadColliderMaterial, KhrCadColliderSpec, KhrCadSolidPayload, Quat, Vec2, Vec3 } from "./types.js";

const EPS = 1e-9;

export type SweepFrameMode = "rmf" | "frenet";

export interface SweepSolidOptions {
  name?: string;
  /** 2D cross-section polygon (`>= 3` distinct points in local `(u, v)` frame). */
  section: readonly Vec2[];
  /** 3D spine path points (`>= 2` open, `>= 3` closed). */
  path: readonly Vec3[];
  /** Connect end ring back to start ring (`false` default). */
  closed?: boolean;
  /** Frame transport along path: `"rmf"` (parallel transport, default) or `"frenet"` (Frenet-Serret `(T, N, B)`). */
  frame?: SweepFrameMode;
  /** Total twist in degrees applied linearly along the path (`0` default; e.g. `180` Möbius, `360` trefoil). */
  twistDeg?: number;
  twistRad?: number;
  at?: Vec3;
  quat?: Quat;
  densityKgM3?: number;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
  colliderMode?: SolidMeshColliderMode;
}

export function sectionCircle(radius: number, segments = 16): Vec2[] {
  if (!Number.isFinite(radius) || radius <= 0) throw new RangeError("sectionCircle requires positive radius");
  if (!Number.isInteger(segments) || segments < 3 || segments > 128) {
    throw new RangeError("sectionCircle segments must be an integer in [3, 128]");
  }
  const out: Vec2[] = [];
  for (let i = 0; i < segments; i++) {
    const a = (2 * Math.PI * i) / segments;
    out.push([radius * Math.cos(a), radius * Math.sin(a)]);
  }
  return out;
}

export function sectionRect(width: number, height: number, cornerRadius = 0, cornerSegments = 3): Vec2[] {
  if (!Number.isFinite(width) || width <= 0 || !Number.isFinite(height) || height <= 0) {
    throw new RangeError("sectionRect requires positive width and height");
  }
  const hw = width * 0.5;
  const hh = height * 0.5;
  const r = Math.min(cornerRadius, hw - 1e-5, hh - 1e-5);
  if (!(r > 1e-6)) {
    return [
      [-hw, -hh],
      [hw, -hh],
      [hw, hh],
      [-hw, hh],
    ];
  }
  const cs = Math.max(1, Math.round(cornerSegments));
  const corners: Array<[number, number, number]> = [
    [hw - r, -hh + r, -Math.PI * 0.5],
    [hw - r, hh - r, 0],
    [-hw + r, hh - r, Math.PI * 0.5],
    [-hw + r, -hh + r, Math.PI],
  ];
  const out: Vec2[] = [];
  for (const [cx, cy, start] of corners) {
    for (let i = 0; i <= cs; i++) {
      const a = start + (Math.PI * 0.5 * i) / cs;
      out.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]);
    }
  }
  return out;
}

export function sectionSuperellipse(width: number, height: number, exponent = 2.4, segments = 24): Vec2[] {
  if (!Number.isFinite(width) || width <= 0 || !Number.isFinite(height) || height <= 0) {
    throw new RangeError("sectionSuperellipse requires positive width and height");
  }
  if (!Number.isFinite(exponent) || exponent <= 0) {
    throw new RangeError("sectionSuperellipse exponent must be positive");
  }
  if (!Number.isInteger(segments) || segments < 4 || segments > 128) {
    throw new RangeError("sectionSuperellipse segments must be an integer in [4, 128]");
  }
  const hw = width * 0.5;
  const hh = height * 0.5;
  const pow = 2 / exponent;
  const out: Vec2[] = [];
  for (let i = 0; i < segments; i++) {
    const a = (2 * Math.PI * i) / segments;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    out.push([Math.sign(ca) * hw * Math.pow(Math.abs(ca), pow), Math.sign(sa) * hh * Math.pow(Math.abs(sa), pow)]);
  }
  return out;
}

export function sampleSplinePath(controlPoints: readonly Vec3[], segments = 48, closed = false): Vec3[] {
  if (controlPoints.length < (closed ? 3 : 2)) {
    throw new RangeError(`sampleSplinePath requires at least ${closed ? 3 : 2} control points`);
  }
  if (!Number.isInteger(segments) || segments < 2 || segments > 512) {
    throw new RangeError("sampleSplinePath segments must be an integer in [2, 512]");
  }
  const curve = new CatmullRomCurve3(
    controlPoints.map(([x, y, z]) => new Vector3(x, y, z)),
    closed,
    "centripetal",
  );
  const count = closed ? segments : segments + 1;
  const out: Vec3[] = [];
  for (let i = 0; i < count; i++) {
    const pt = curve.getPoint(i / segments);
    out.push([pt.x, pt.y, pt.z]);
  }
  return out;
}

export function sampleTorusKnotPath(options: {
  p?: number;
  q?: number;
  majorRadius: number;
  minorRadius: number;
  segments?: number;
}): Vec3[] {
  const p = options.p ?? 2;
  const q = options.q ?? 3;
  const R = options.majorRadius;
  const r = options.minorRadius;
  const segments = options.segments ?? 96;
  if (!Number.isInteger(p) || !Number.isInteger(q) || p === 0 || q === 0) {
    throw new RangeError("sampleTorusKnotPath requires non-zero integer p and q");
  }
  if (!Number.isFinite(R) || R <= 0 || !Number.isFinite(r) || r <= 0 || r >= R) {
    throw new RangeError("sampleTorusKnotPath requires 0 < minorRadius < majorRadius");
  }
  if (!Number.isInteger(segments) || segments < 12 || segments > 512) {
    throw new RangeError("sampleTorusKnotPath segments must be an integer in [12, 512]");
  }
  const out: Vec3[] = [];
  for (let i = 0; i < segments; i++) {
    const t = (2 * Math.PI * i) / segments;
    const radial = R + r * Math.cos(q * t);
    out.push([radial * Math.cos(p * t), radial * Math.sin(p * t), r * Math.sin(q * t)]);
  }
  return out;
}

function initialNormal(t: Vector3): Vector3 {
  const ref = Math.abs(t.y) < 0.9 ? new Vector3(0, 1, 0) : new Vector3(1, 0, 0);
  return ref.clone().addScaledVector(t, -ref.dot(t)).normalize();
}

function doubleReflectTransport(p0: Vector3, t0: Vector3, n0: Vector3, p1: Vector3, t1: Vector3): Vector3 {
  // Wang et al. (2008) reflection method for rotation-minimizing frames (RMF)
  const v1 = new Vector3().subVectors(p1, p0);
  const c1 = v1.lengthSq();
  if (!(c1 > EPS * EPS)) return n0.clone();
  const nL = n0.clone().addScaledVector(v1, (-2 / c1) * v1.dot(n0));
  const tL = t0.clone().addScaledVector(v1, (-2 / c1) * v1.dot(t0));
  const v2 = new Vector3().subVectors(t1, tL);
  const c2 = v2.lengthSq();
  const n1 = c2 > EPS * EPS ? nL.addScaledVector(v2, (-2 / c2) * v2.dot(nL)) : nL;
  n1.addScaledVector(t1, -n1.dot(t1));
  return n1.lengthSq() > EPS * EPS ? n1.normalize() : initialNormal(t1);
}

function computeFrames(pts: readonly Vector3[], closed: boolean, mode: SweepFrameMode): {
  tangents: Vector3[];
  normals: Vector3[];
  binormals: Vector3[];
} {
  const n = pts.length;
  const tangents: Vector3[] = [];
  for (let i = 0; i < n; i++) {
    const prev = closed ? pts[(i - 1 + n) % n]! : pts[Math.max(0, i - 1)]!;
    const next = closed ? pts[(i + 1) % n]! : pts[Math.min(n - 1, i + 1)]!;
    const d = new Vector3().subVectors(next, prev);
    if (!(d.lengthSq() > EPS * EPS)) {
      throw new RangeError(`sweepSolid path has duplicate or zero-length span at index ${i}`);
    }
    tangents.push(d.normalize());
  }

  const normals: Vector3[] = new Array(n);
  if (mode === "frenet") {
    let lastValid = initialNormal(tangents[0]!);
    for (let i = 0; i < n; i++) {
      const tPrev = closed ? tangents[(i - 1 + n) % n]! : tangents[Math.max(0, i - 1)]!;
      const tNext = closed ? tangents[(i + 1) % n]! : tangents[Math.min(n - 1, i + 1)]!;
      const dt = new Vector3().subVectors(tNext, tPrev);
      dt.addScaledVector(tangents[i]!, -dt.dot(tangents[i]!));
      if (dt.lengthSq() > 1e-10) {
        const cand = dt.normalize();
        if (i > 0 && cand.dot(lastValid) < 0) cand.negate();
        lastValid = cand;
      } else if (i > 0) {
        lastValid = doubleReflectTransport(pts[i - 1]!, tangents[i - 1]!, lastValid, pts[i]!, tangents[i]!);
      }
      normals[i] = lastValid.clone();
    }
  } else {
    normals[0] = initialNormal(tangents[0]!);
    for (let i = 1; i < n; i++) {
      normals[i] = doubleReflectTransport(pts[i - 1]!, tangents[i - 1]!, normals[i - 1]!, pts[i]!, tangents[i]!);
    }
  }

  const binormals = tangents.map((t, i) => new Vector3().crossVectors(t, normals[i]!).normalize());
  return { tangents, normals, binormals };
}

function sectionMatchesRotation(pts: readonly Vec2[], shift: number): boolean {
  const m = pts.length;
  const angle = (2 * Math.PI * shift) / m;
  // Exact 180-deg check for rectangular / symmetric ribbons (Mobius closure)
  if (m % 2 === 0 && shift === m / 2) {
    let maxErr = 0;
    for (let j = 0; j < m; j++) {
      const [u0, v0] = pts[j]!;
      const [u1, v1] = pts[(j + shift) % m]!;
      maxErr = Math.max(maxErr, Math.hypot(u0 + u1, v0 + v1));
    }
    if (maxErr <= 1e-5) return true;
  }
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  let maxErr = 0;
  for (let j = 0; j < m; j++) {
    const [u0, v0] = pts[j]!;
    const [u1, v1] = pts[(j + shift) % m]!;
    const ru = u0 * c - v0 * s;
    const rv = u0 * s + v0 * c;
    maxErr = Math.max(maxErr, Math.hypot(ru - u1, rv - v1));
  }
  return maxErr <= 1e-5;
}

/**
 * Sweeps a 2D cross-section along an open or closed 3D spine using either a Rotation-Minimizing
 * Frame (`"rmf"`) or Frenet-Serret frame (`"frenet"`) with optional linear twist (including
 * watertight 180° Möbius ribbons and 360° trefoil knots), producing a single shared-vertex
 * 2-manifold `BufferGeometry` (omitting `NORMAL` per glTF 2.0 §3.7.2.1).
 */
export function sweepSolid(options: SweepSolidOptions): KhrCadSolidPayload {
  const closed = options.closed ?? false;
  const frameMode: SweepFrameMode = options.frame ?? "rmf";
  if (options.twistRad !== undefined && options.twistDeg !== undefined) throw new RangeError("Conflicting twist units");
  let twistRad = options.twistRad ?? (options.twistDeg ?? 0) * radiansPerDegree;

  if (!Number.isFinite(twistRad)) throw new RangeError("sweepSolid twistDeg must be finite");
  if (options.densityKgM3 !== undefined && (!Number.isFinite(options.densityKgM3) || options.densityKgM3 <= 0)) {
    throw new RangeError("sweepSolid densityKgM3 must be positive and finite");
  }
  if (!Array.isArray(options.section) || options.section.length < 3) {
    throw new RangeError("sweepSolid requires a 2D section with at least 3 vertices");
  }
  if (!Array.isArray(options.path) || options.path.length < (closed ? 3 : 2)) {
    throw new RangeError(`sweepSolid requires a path with at least ${closed ? 3 : 2} points`);
  }

  const secVecs = options.section.map(([u, v]) => {
    if (!Number.isFinite(u) || !Number.isFinite(v)) throw new RangeError("sweepSolid section contains non-finite value");
    return new Vector2(u, v);
  });
  if (ShapeUtils.isClockWise(secVecs)) secVecs.reverse();
  const section: Vec2[] = secVecs.map((p) => [p.x, p.y]);
  const m = section.length;

  const pathPts = options.path.map(([x, y, z]) => {
    if (![x, y, z].every(Number.isFinite)) throw new RangeError("sweepSolid path contains non-finite value");
    return new Vector3(x, y, z);
  });
  const n = pathPts.length;
  const { tangents, normals, binormals } = computeFrames(pathPts, closed, frameMode);

  // Compute twist closure alignment for closed loops (including exact 180° Mobius seam shifts)

  let seamShift = 0;
  if (closed) {
    const endNormalTransported = doubleReflectTransport(
      pathPts[n - 1]!,
      tangents[n - 1]!,
      normals[n - 1]!,
      pathPts[0]!,
      tangents[0]!,
    );
    const frameGap = Math.atan2(
      new Vector3().crossVectors(endNormalTransported, normals[0]!).dot(tangents[0]!),
      endNormalTransported.dot(normals[0]!),
    );
    // Desired total rotation from ring 0 frame back to ring 0 frame
    const rawTotal = twistRad - frameGap;
    const TWO_PI = Math.PI * 2;
    const wrapped = ((rawTotal % TWO_PI) + TWO_PI) % TWO_PI; // [0, 2pi)
    const halfSym = m % 2 === 0 && sectionMatchesRotation(section, m / 2);

    if (halfSym && Math.abs(wrapped - Math.PI) < 0.25) {
      // Exact 180° Mobius closure: match ring N-1 vertex j -> ring 0 vertex (j + m/2) % m
      seamShift = m / 2;
      twistRad += Math.PI - wrapped;
    } else {
      // Snap to nearest rotational symmetry shift if the section allows it, else full 2π multiple
      let bestShift = 0;
      let bestErr = wrapped <= Math.PI ? -wrapped : TWO_PI - wrapped;
      for (let shift = 1; shift < m; shift++) {
        if (!sectionMatchesRotation(section, shift)) continue;
        const symAngle = (TWO_PI * shift) / m;
        let diff = symAngle - wrapped;
        if (diff > Math.PI) diff -= TWO_PI;
        if (diff < -Math.PI) diff += TWO_PI;
        if (Math.abs(diff) < Math.abs(bestErr)) {
          bestErr = diff;
          bestShift = shift;
        }
      }
      seamShift = bestShift;
      twistRad += bestErr;
    }
  }

  const posOffset = new Vector3(...(options.at ?? [0, 0, 0]));
  const rot = options.quat ? new Quaternion(...options.quat).normalize() : new Quaternion(0, 0, 0, 1);

  const positions = new Float32Array(n * m * 3);
  const tmp = new Vector3();
  for (let i = 0; i < n; i++) {
    const tFrac = closed ? i / n : i / (n - 1);
    const phi = twistRad * tFrac;
    const cp = Math.cos(phi);
    const sp = Math.sin(phi);
    const p = pathPts[i]!;
    const N = normals[i]!;
    const B = binormals[i]!;
    for (let j = 0; j < m; j++) {
      const [u0, v0] = section[j]!;
      const u = u0 * cp - v0 * sp;
      const v = u0 * sp + v0 * cp;
      tmp
        .copy(p)
        .addScaledVector(N, u)
        .addScaledVector(B, v)
        .applyQuaternion(rot)
        .add(posOffset);
      const off = (i * m + j) * 3;
      positions[off] = tmp.x;
      positions[off + 1] = tmp.y;
      positions[off + 2] = tmp.z;
    }
  }

  const indices: number[] = [];
  const segCount = closed ? n : n - 1;
  for (let i = 0; i < segCount; i++) {
    const isClosure = closed && i === n - 1;
    const nextRing = isClosure ? 0 : i + 1;
    for (let j = 0; j < m; j++) {
      const jNext = (j + 1) % m;
      const a0 = i * m + j;
      const a1 = i * m + jNext;
      const b0 = nextRing * m + (isClosure ? (j + seamShift) % m : j);
      const b1 = nextRing * m + (isClosure ? (jNext + seamShift) % m : jNext);
      indices.push(a0, a1, b1, a0, b1, b0);
    }
  }

  if (!closed) {
    const capTris = ShapeUtils.triangulateShape(secVecs, []);
    const lastBase = (n - 1) * m;
    for (const [a, b, c] of capTris) {
      // Start cap (normal -T0)
      indices.push(a, c, b);
      // End cap (normal +T_{n-1})
      indices.push(lastBase + a, lastBase + b, lastBase + c);
    }
  }

  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  ensureOutwardWinding(geometry);
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  const { volume, centerOfMass } = geometryVolumeAndCom(geometry);
  if (!(volume > 1e-12)) {
    throw new RangeError("sweepSolid produced a degenerate zero-volume mesh");
  }

  const baseName = options.name ?? "Sweep";
  const colliderMode: SolidMeshColliderMode = options.colliderMode ?? (closed ? "segments" : "convexHull");
  const densityField = options.densityKgM3 !== undefined ? { density: options.densityKgM3 } : {};
  let colliders: KhrCadColliderSpec[];

  if (colliderMode === "trimesh") {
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
    const stride = Math.max(1, Math.ceil(segCount / 32));
    colliders = [];
    let cellIdx = 0;
    for (let iStart = 0; iStart < segCount; iStart += stride) {
      const iEnd = Math.min(segCount, iStart + stride);
      const idSet = new Set<number>();
      for (let i = iStart; i <= iEnd; i++) {
        const isClosure = closed && i === n;
        const ring = isClosure ? 0 : i % n;
        for (let j = 0; j < m; j++) {
          idSet.add(ring * m + (isClosure ? (j + seamShift) % m : j));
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

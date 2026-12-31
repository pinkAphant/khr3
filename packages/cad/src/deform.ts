import { radiansPerDegree } from "./units.js";
import { type BufferAttribute, type BufferGeometry, Vector3 } from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import type { Vec2 } from "./types.js";

export interface GearProfileOptions {
  teeth: number;
  moduleM: number;
  boreM?: number;
  pressureAngleDeg?: number;
  pressureAngleRad?: number;
  flankSamples?: number;
}

/** Builds a 2D true-involute spur gear outline (optionally paired with a circular center bore). */
export function gearProfile(options: GearProfileOptions): { outline: Vec2[]; holes: Vec2[][] } {
  const { teeth, moduleM } = options;
  const boreM = options.boreM ?? 0;
  if (options.pressureAngleRad !== undefined && options.pressureAngleDeg !== undefined) throw new RangeError("Conflicting pressureAngle units");
  const alpha = options.pressureAngleRad ?? (options.pressureAngleDeg ?? 20) * radiansPerDegree;
  const flankSamples = options.flankSamples ?? 5;
  if (!Number.isInteger(teeth) || teeth < 3) {
    throw new RangeError(`gearProfile teeth must be an integer >= 3 (got ${teeth})`);
  }
  if (!Number.isFinite(moduleM) || moduleM <= 0) {
    throw new RangeError("gearProfile moduleM must be positive and finite");
  }
  if (!Number.isFinite(alpha) || alpha <= 0 || alpha >= Math.PI / 4) {
    throw new RangeError(`gearProfile pressure angle must be in (0, π/4) (got ${alpha})`);
  }
  if (!Number.isInteger(flankSamples) || flankSamples < 2) {
    throw new RangeError(`gearProfile flankSamples must be an integer >= 2 (got ${flankSamples})`);
  }


  const pitchR = 0.5 * teeth * moduleM;
  const baseR = pitchR * Math.cos(alpha);
  const addendum = moduleM;
  const dedendum = 1.25 * moduleM;
  const outerR = pitchR + addendum;
  const rootR = Math.max(moduleM * 0.5, pitchR - dedendum);
  if (!(boreM >= 0 && boreM < rootR * 1.98)) {
    throw new RangeError(`gearProfile boreM (${boreM}) exceeds root diameter (${(rootR * 2).toFixed(4)})`);
  }

  // Involute function inv(phi) = tan(phi) - phi; half tooth angular thickness at base circle
  const invAlpha = Math.tan(alpha) - alpha;
  const halfPitchAngle = Math.PI / (2 * teeth);
  const halfBaseAngle = halfPitchAngle + invAlpha;
  const startR = Math.max(rootR, baseR);
  const tStart = startR > baseR ? Math.sqrt((startR / baseR) ** 2 - 1) : 0;
  const invAt = (t: number) => t - Math.atan(t);
  const rAt = (t: number) => baseR * Math.sqrt(1 + t * t);
  let tEnd = Math.sqrt(Math.max(0, (outerR / baseR) ** 2 - 1));
  // Clamp tip before leading and trailing involutes cross (prevents self-intersecting bowtie teeth)
  if (invAt(tEnd) >= halfBaseAngle - 1e-3) {
    let lo = tStart;
    let hi = tEnd;
    for (let k = 0; k < 32; k++) {
      const mid = 0.5 * (lo + hi);
      if (invAt(mid) < halfBaseAngle - 1e-3) lo = mid;
      else hi = mid;
    }
    tEnd = lo;
  }

  const outline: Vec2[] = [];
  const step = (2 * Math.PI) / teeth;
  const rootHalfAngle = Math.min(step * 0.42, halfBaseAngle + (rootR < baseR ? 0.04 * step : 0));

  for (let i = 0; i < teeth; i++) {
    const center = i * step;
    const pts: Array<[number, number]> = [];
    // Leading root fillet point
    pts.push([center - rootHalfAngle, rootR]);
    // Leading involute flank (root/base -> outer tip)
    for (let s = 0; s < flankSamples; s++) {
      const u = s / (flankSamples - 1);
      const t = tStart + (tEnd - tStart) * u;
      const r = rAt(t);
      const a = center - (halfBaseAngle - invAt(t));
      if (s === 0 && Math.abs(r - rootR) <= 1e-9 && Math.abs(a - (center - rootHalfAngle)) <= 1e-9) continue;
      pts.push([a, r]);
    }
    // Trailing involute flank (outer tip -> root/base)
    for (let s = flankSamples - 1; s >= 0; s--) {
      const u = s / (flankSamples - 1);
      const t = tStart + (tEnd - tStart) * u;
      const r = rAt(t);
      const a = center + (halfBaseAngle - invAt(t));
      // Avoid duplicate point at sharp pointed tip
      const prev = pts[pts.length - 1];
      if (prev && Math.abs(prev[0] - a) <= 1e-9 && Math.abs(prev[1] - r) <= 1e-9) continue;
      pts.push([a, r]);
    }
    // Trailing root fillet point
    const last = pts[pts.length - 1];
    if (!last || Math.abs(last[0] - (center + rootHalfAngle)) > 1e-9 || Math.abs(last[1] - rootR) > 1e-9) {
      pts.push([center + rootHalfAngle, rootR]);
    }
    for (const [a, r] of pts) {
      outline.push([r * Math.cos(a), r * Math.sin(a)]);
    }
  }

  const holes: Vec2[][] = [];
  if (boreM > 0) {
    const segs = Math.max(12, Math.min(96, teeth * 2));
    const hole: Vec2[] = [];
    const r = boreM * 0.5;
    for (let i = 0; i < segs; i++) {
      const a = (2 * Math.PI * i) / segs;
      hole.push([r * Math.cos(a), r * Math.sin(a)]);
    }
    holes.push(hole);
  }
  return { outline, holes };
}

/** Smoothly twists a shared-vertex `BufferGeometry` along `"x"`, `"y"`, or `"z"` without tearing manifold topology. */
export function twistGeometry<T extends BufferGeometry>(
  geometry: T,
  totalAngleDeg: number,
  axis: "x" | "y" | "z" = "y",
): T {
  return twistGeometryRad(geometry, totalAngleDeg * radiansPerDegree, axis);
}

export function twistGeometryRad<T extends BufferGeometry>(
  geometry: T, angle: number, axis: "x" | "y" | "z",
): T {
  if (!Number.isFinite(angle) || Math.abs(angle) <= 1e-11) return geometry;
  const pos = geometry.getAttribute("position") as BufferAttribute | undefined;
  if (!pos || pos.count === 0) return geometry;

  geometry.computeBoundingBox();
  const bb = geometry.boundingBox!;
  const lo = axis === "x" ? bb.min.x : axis === "z" ? bb.min.z : bb.min.y;
  const hi = axis === "x" ? bb.max.x : axis === "z" ? bb.max.z : bb.max.y;
  const span = hi - lo;
  if (!(span > 1e-9)) return geometry;
  const mid = 0.5 * (lo + hi);
  const radPerUnit = angle / span;

  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    const z = pos.getZ(i);
    const along = axis === "x" ? x : axis === "z" ? z : y;
    const angle = (along - mid) * radPerUnit;
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    if (axis === "x") {
      pos.setXYZ(i, x, y * c - z * s, y * s + z * c);
    } else if (axis === "z") {
      pos.setXYZ(i, x * c - y * s, x * s + y * c, z);
    } else {
      pos.setXYZ(i, x * c + z * s, y, -x * s + z * c);
    }
  }
  pos.needsUpdate = true;
  ensureOutwardWinding(geometry);
  if (geometry.getAttribute("normal")) geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

function hash3(ix: number, iy: number, iz: number, seed: number): number {
  let h = (Math.imul(ix, 374761393) + Math.imul(iy, 668265263) + Math.imul(iz, 2147483647) + Math.imul(seed, 1274126177)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967295;
}

function smoothstep(t: number): number {
  return t * t * (3 - 2 * t);
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function valueNoise3(x: number, y: number, z: number, seed: number): number {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const iz = Math.floor(z);
  const fx = smoothstep(x - ix);
  const fy = smoothstep(y - iy);
  const fz = smoothstep(z - iz);
  const c000 = hash3(ix, iy, iz, seed);
  const c100 = hash3(ix + 1, iy, iz, seed);
  const c010 = hash3(ix, iy + 1, iz, seed);
  const c110 = hash3(ix + 1, iy + 1, iz, seed);
  const c001 = hash3(ix, iy, iz + 1, seed);
  const c101 = hash3(ix + 1, iy, iz + 1, seed);
  const c011 = hash3(ix, iy + 1, iz + 1, seed);
  const c111 = hash3(ix + 1, iy + 1, iz + 1, seed);
  return lerp(
    lerp(lerp(c000, c100, fx), lerp(c010, c110, fx), fy),
    lerp(lerp(c001, c101, fx), lerp(c011, c111, fx), fy),
    fz,
  );
}

function fbm3(x: number, y: number, z: number, octaves: number, seed: number): number {
  let sum = 0;
  let amp = 0.5;
  let freq = 1;
  let norm = 0;
  for (let o = 0; o < octaves; o++) {
    sum += amp * (valueNoise3(x * freq, y * freq, z * freq, seed + o * 1013) * 2 - 1);
    norm += amp;
    amp *= 0.5;
    freq *= 2;
  }
  return norm > 0 ? sum / norm : 0;
}

export interface DisplaceOptions {
  amount: number;
  frequency?: number;
  octaves?: number;
  seed?: number;
}

/**
 * Deterministic seeded 3D fBm displacement along averaged manifold vertex normals.
 * Preserves watertight shared-vertex topology with zero cracks or seams.
 */
export function displaceGeometry<T extends BufferGeometry>(geometry: T, options: DisplaceOptions): T {
  const { amount } = options;
  const frequency = options.frequency ?? 3;
  const octaves = Math.max(1, Math.min(8, Math.round(options.octaves ?? 3)));
  const seed = Math.round(options.seed ?? 1);
  if (!Number.isFinite(amount) || Math.abs(amount) <= 1e-12) return geometry;
  if (!Number.isFinite(frequency) || frequency <= 0) {
    throw new RangeError("displaceGeometry frequency must be positive and finite");
  }
  const pos = geometry.getAttribute("position") as BufferAttribute | undefined;
  const idx = geometry.index;
  const triCount = idx ? idx.count : (pos?.count ?? 0);
  if (!pos || triCount < 3) return geometry;

  // Accumulate area-weighted face normals by spatial position so split-UV/normal seams stay crack-free
  const posKey = (x: number, y: number, z: number) =>
    `${Math.round(x * 1e6)},${Math.round(y * 1e6)},${Math.round(z * 1e6)}`;
  const normalSums = new Map<string, [number, number, number]>();
  const keys = new Array<string>(pos.count);
  for (let i = 0; i < pos.count; i++) {
    keys[i] = posKey(pos.getX(i), pos.getY(i), pos.getZ(i));
  }
  const a = new Vector3();
  const b = new Vector3();
  const c = new Vector3();
  const ab = new Vector3();
  const ac = new Vector3();
  const fn = new Vector3();
  for (let i = 0; i + 2 < triCount; i += 3) {
    const i0 = idx ? idx.getX(i) : i;
    const i1 = idx ? idx.getX(i + 1) : i + 1;
    const i2 = idx ? idx.getX(i + 2) : i + 2;
    a.fromBufferAttribute(pos, i0);
    b.fromBufferAttribute(pos, i1);
    c.fromBufferAttribute(pos, i2);
    ab.subVectors(b, a);
    ac.subVectors(c, a);
    fn.crossVectors(ab, ac);
    for (const vi of [i0, i1, i2]) {
      const k = keys[vi]!;
      let acc = normalSums.get(k);
      if (!acc) {
        acc = [0, 0, 0];
        normalSums.set(k, acc);
      }
      acc[0] += fn.x;
      acc[1] += fn.y;
      acc[2] += fn.z;
    }
  }

  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    const z = pos.getZ(i);
    const acc = normalSums.get(keys[i]!);
    if (!acc) continue;
    const len = Math.hypot(acc[0], acc[1], acc[2]);
    if (!(len > 1e-12)) continue;
    const d = amount * fbm3(x * frequency, y * frequency, z * frequency, octaves, seed);
    pos.setXYZ(i, x + (acc[0] / len) * d, y + (acc[1] / len) * d, z + (acc[2] / len) * d);
  }
  pos.needsUpdate = true;
  ensureOutwardWinding(geometry);
  if (geometry.getAttribute("normal")) geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

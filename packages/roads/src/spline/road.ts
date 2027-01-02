import { catmullRom } from "@khr3/spline";
import { clamp, lerp3 } from "../math.js";
/**
 * Spline-first roads.
 * Frame: SI meters, +Y up, +Z forward. Heading 0 faces +Z; positive heading turns +Z toward +X.
 */
import { childSeed, fbm2, mulberry32 } from "./random.js";

export type V3 = [number, number, number];

export interface RoadSample {
  /** Horizontal arc length from the start (meters). */
  s: number;
  pos: V3;
  /** Unit horizontal tangent [x, 0, z]. */
  tangent: V3;
  /** Unit horizontal vector pointing to the road's left. */
  left: V3;
}

export interface Road {
  readonly halfWidth: number;
  readonly length: number;
  /** True when the first and last control points coincide. */
  readonly closed: boolean;
  /** Dense samples every `step` meters plus an exact terminal sample. */
  readonly samples: readonly RoadSample[];
  readonly step: number;
  /** Interpolated frame at arc length `s` (clamped when open, periodic when closed). */
  at(s: number): RoadSample;
}

/** Build a road through control points. */
export function roadFromPoints(points: readonly V3[], halfWidth: number, step = 1): Road {
  if (!(halfWidth > 0) || !(step > 0) || !Number.isFinite(halfWidth) || !Number.isFinite(step)) {
    throw new RangeError("road: halfWidth and step must be finite and > 0");
  }
  const { closed, spans } = catmullRom(points);
  const dense: V3[] = [];
  for (let i = 0; i < spans.length; i++) {
    const segLen = Math.hypot(points[i + 1][0] - points[i][0], points[i + 1][2] - points[i][2]);
    if (segLen === 0) throw new RangeError(`road: control points ${i} and ${i + 1} coincide in XZ`);
    const k = Math.max(2, Math.ceil(segLen / (step * 0.25)));
    if (dense.length + k > 8_000_000) throw new RangeError("road: too many spline samples");
    for (let j = 0; j < k; j++) dense.push(spans[i].point(j / k));
  }
  dense.push(points.at(-1)!);

  const cum = [0];
  for (let i = 1; i < dense.length; i++) {
    cum.push(cum[i - 1] + Math.hypot(dense[i][0] - dense[i - 1][0], dense[i][2] - dense[i - 1][2]));
  }
  const length = cum[cum.length - 1];
  if (!(length > 0) || !Number.isFinite(length) || length / step > 2_000_000)
    throw new RangeError("road: invalid length or too many samples");
  const sampleDense = (s: number): RoadSample => {
    let lo = 0;
    let hi = cum.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (cum[mid] <= s) lo = mid;
      else hi = mid;
    }
    const w = (s - cum[lo]) / Math.max(1e-9, cum[hi] - cum[lo]);
    const a = dense[lo], b = dense[hi];
    const pos = lerp3(a, b, w);
    const tx = b[0] - a[0], tz = b[2] - a[2], tl = Math.hypot(tx, tz);
    if (!tl) throw new RangeError("road: undefined tangent at a cusp");
    return { s, pos, tangent: [tx / tl, 0, tz / tl], left: [tz / tl, 0, -tx / tl] };
  };

  const samples: RoadSample[] = [];
  for (let s = 0; s < length; s += step) samples.push(sampleDense(s));
  samples.push(sampleDense(length));
  if (closed) {
    const first = samples[0];
    const last = samples[samples.length - 1];
    const prev = dense[dense.length - 2];
    const next = dense[1];
    const tx = next[0] - prev[0], tz = next[2] - prev[2], tl = Math.hypot(tx, tz);
    if (tl > 0) {
      first.tangent = [tx / tl, 0, tz / tl];
      first.left = [tz / tl, 0, -tx / tl];
    }
    last.tangent = [...first.tangent];
    last.left = [...first.left];
  }

  const at = (s: number): RoadSample => {
    if (!Number.isFinite(s)) throw new RangeError("road: s must be finite");
    const c = closed ? ((s % length) + length) % length : clamp(s, 0, length);
    if (c === 0) return samples[0];
    if (c === samples[samples.length - 1].s) return samples[samples.length - 1];
    let lo = 0;
    let hi = samples.length - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >> 1;
      if (samples[mid].s <= c) lo = mid;
      else hi = mid;
    }
    const a = samples[lo], b = samples[hi];
    const w = (c - a.s) / Math.max(1e-9, b.s - a.s);
    const tx = a.tangent[0] + (b.tangent[0] - a.tangent[0]) * w;
    const tz = a.tangent[2] + (b.tangent[2] - a.tangent[2]) * w;
    const tl = Math.hypot(tx, tz);
    if (!tl) throw new RangeError("road: undefined tangent at a cusp");
    const pos = lerp3(a.pos, b.pos, w);
    return { s: c, pos, tangent: [tx / tl, 0, tz / tl], left: [tz / tl, 0, -tx / tl] };
  };
  return { halfWidth, length, closed, samples, step, at };
}

export interface GrowRoadOptions {
  length: number;
  halfWidth: number;
  /** Distance between control points (meters). */
  controlSpacing: number;
  /** Maximum heading change between control points (radians). */
  maxTurn: number;
  /** Maximum road grade (rise / run), e.g. 0.08 = 8 %. */
  maxGrade: number;
  /** Height scale of the land the road climbs over (meters). */
  hilliness: number;
  start?: V3;
  heading?: number;
}

/** Grow a road from a seed: a curvature-bounded random walk whose height follows the land, grade-clamped. */
export function growRoad(seed: number, o: GrowRoadOptions): Road {
  if (![seed, o.length, o.controlSpacing, o.halfWidth, o.maxTurn, o.maxGrade, o.hilliness, o.heading ?? 0].every(Number.isFinite)
      || o.controlSpacing <= 0 || o.length <= 0 || o.halfWidth <= 0 || o.maxGrade < 0 || o.maxTurn < 0
      || o.length / o.controlSpacing > 1_000_000 || o.length > 2_000_000)
    throw new RangeError("growRoad: invalid dimensions or constraints");
  const rng = mulberry32(childSeed(seed, "road"));
  const landSeed = childSeed(seed, "road-land");
  const pts: V3[] = [o.start ?? [0, 0, 0]];
  let heading = o.heading ?? 0;
  let turnRate = 0;
  const count = Math.ceil(o.length / o.controlSpacing);
  const spacing = o.length / count;
  for (let i = 1; i <= count; i++) {
    turnRate = 0.6 * turnRate + 0.4 * (rng() * 2 - 1) * o.maxTurn; // smooth, sweeping bends
    heading += clamp(turnRate, -o.maxTurn, o.maxTurn);
    const [px, py, pz] = pts[i - 1];
    const x = px + Math.sin(heading) * spacing;
    const z = pz + Math.cos(heading) * spacing;
    const want = o.hilliness * fbm2(landSeed, x, z, { wavelength: 400, octaves: 3, gain: 0.5, lacunarity: 2 });
    const maxDy = o.maxGrade * spacing;
    pts.push([x, py + clamp(want - py, -maxDy, maxDy), z]);
  }
  const road = roadFromPoints(pts, o.halfWidth);
  // Catmull-Rom can overshoot between grade-limited control points.
  for (let i = 1; i < road.samples.length; i++) {
    const a = road.samples[i - 1], b = road.samples[i];
    const rise = (b.s - a.s) * o.maxGrade;
    b.pos[1] = clamp(b.pos[1], a.pos[1] - rise, a.pos[1] + rise);
  }
  return road;
}

/** Maximum grade between consecutive samples. */
export function maxGrade(road: Road): number {
  let g = 0;
  for (let i = 1; i < road.samples.length; i++) {
    const a = road.samples[i - 1], b = road.samples[i];
    g = Math.max(g, Math.abs(b.pos[1] - a.pos[1]) / Math.max(1e-9, b.s - a.s));
  }
  return g;
}

/** Vertical offset of the visible and collided carriageway above its graded roadbed. */
export const ROAD_CARRIAGEWAY_Y_OFFSET = 0;

/** Number of ribbon intervals, including a wrap interval for non-duplicated closed samples. */
export function roadRibbonSegmentCount(
  sampleCount: number,
  closed: boolean,
  hasDuplicateEndpoint: boolean,
): number {
  if (sampleCount < 2) return 0;
  return closed && !hasDuplicateEndpoint ? sampleCount : sampleCount - 1;
}

import { add, catmullRom, integrateSpeed, mul, norm, sub, type CubicSpan, type Point, type Vec3 } from "./curve.js";
export { catmullRom, integrateSpeed, type CubicSpan, type Point, type Vec3 } from "./curve.js";

export interface Frame {
  /** 3D arc length in meters. Local axes are +X left, +Y up, +Z tangent. */
  readonly s: number;
  readonly pos: Point;
  readonly tangent: Point;
  readonly left: Point;
  readonly up: Point;
  /** Magnitude of dT/ds, in inverse meters. */
  readonly curvature: number;
}

export interface Spline {
  readonly length: number;
  readonly closed: boolean;
  /** Includes both endpoints and each control point. */
  readonly samples: readonly Frame[];
  /** Clamps open paths and wraps closed ones. */
  at(s: number): Frame;
}

export interface SplineOptions {
  /** Maximum sample spacing in meters. Does not change the curve. */
  step?: number;
  /** Initial up direction, projected normal to the first tangent. */
  up?: Point;
}

/** Cross-section coordinates in meters, positive to the left and up. */
export function offset(frame: Frame, x: number, y = 0): Vec3 {
  return add(add(frame.pos, frame.left, x), frame.up, y);
}

const dot = (a: Point, b: Point) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a: Point, b: Point): Vec3 =>
  [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
function unit(v: Point) {
  const n = norm(v);
  if (!(n > 0 && Number.isFinite(n))) throw new RangeError("Undefined spline frame");
  return mul(v, 1 / n);
}

/** Roll a frame about its forward axis. Positive radians lift the left side. */
export function rollFrame(frame: Frame, radians: number): Frame {
  if (!Number.isFinite(radians)) throw new RangeError("Roll must be finite");
  const c = Math.cos(radians), s = Math.sin(radians);
  return { ...frame, left: add(mul(frame.left, c), frame.up, s), up: add(mul(frame.up, c), frame.left, -s) };
}

// Minimal rotation taking a to b, applied to a perpendicular vector.
// Subdivision keeps adjacent tangents well away from antiparallel.
function transport(left: Point, a: Point, b: Point) {
  return unit(add(left, add(a, b), -dot(left, b) / (1 + dot(a, b))));
}

interface Arc {
  curve: CubicSpan;
  lo: number;
  hi: number;
  start: number;
  end: number;
  tangent: Point;
  left: Point;
}

/** Distance-parametrized centripetal Catmull–Rom with a parallel-transport frame. */
export function splineFromPoints(points: readonly Point[], { step = 1, up }: SplineOptions = {}): Spline {
  if (!(step > 0 && Number.isFinite(step))) throw new RangeError("Step must be finite and positive");
  const { closed, spans } = catmullRom(points);
  const first = unit(spans[0].velocity(0));
  const vertical = Math.abs(first[1]) > 1 - 1e-12;
  const side = cross(up ? unit(up) : vertical ? [0, 0, -1] : [0, 1, 0], first);
  if (norm(side) <= 1e-12) throw new RangeError("Up is parallel to the initial tangent");
  const initial = unit(side);
  const arcs: Arc[] = [];
  let length = 0, left = initial;

  function split(curve: CubicSpan, lo: number, hi: number, depth: number) {
    const mid = (lo + hi) / 2;
    const a = curve.velocity(lo), m = curve.velocity(mid), b = curve.velocity(hi);
    // For a quadratic velocity the middle Bernstein coefficient differs from
    // m by m - (a+b)/2. Thus this bound covers the entire interval.
    const spread = Math.max(norm(sub(a, m)), norm(sub(b, m)));
    if (spread > 0.08 * norm(m)) {
      if (depth === 24) throw new RangeError("Spline has a cusp or unresolved tangent");
      split(curve, lo, mid, depth + 1);
      split(curve, mid, hi, depth + 1);
      return;
    }
    const tangent = unit(a);
    const end = length + (spread === 0 ? (hi - lo) * norm(m) : integrateSpeed(t => norm(curve.velocity(t)), lo, hi));
    if (!(end > length && Number.isFinite(end)) || end / step > 2_000_000 || arcs.length >= 2_000_000)
      throw new RangeError("Invalid spline length or too many samples");
    arcs.push({ curve, lo, hi, start: length, end, tangent, left });
    left = transport(left, tangent, unit(b));
    length = end;
  }
  for (const curve of spans) split(curve, 0, 1, 0);

  // A circuit can return with residual roll. Distribute its inverse by distance.
  const twist = closed ? Math.atan2(dot(cross(left, initial), first), dot(left, initial)) : 0;

  function at(station: number): Frame {
    if (!Number.isFinite(station)) throw new RangeError("Station must be finite");
    let s = closed ? station % length : Math.max(0, Math.min(length, station));
    if (s < 0) s += length;
    if (s === 0 || (closed && s === length)) s = 0;
    let l = 0, r = arcs.length - 1;
    while (l < r) {
      const mid = (l + r) >> 1;
      if (arcs[mid].end < s) l = mid + 1;
      else r = mid;
    }
    const arc = arcs[l], { curve, lo, hi, start, end } = arc;
    const speed = (t: number) => norm(curve.velocity(t));
    let t = lo + (hi - lo) * ((s - start) / (end - start));
    for (let i = 0; i < 5 && t > lo && t < hi; i++) {
      const error = integrateSpeed(speed, lo, t) - (s - start);
      if (Math.abs(error) < 1e-12) break;
      t = Math.max(lo, Math.min(hi, t - error / speed(t)));
    }
    const v = curve.velocity(t), tangent = unit(v);
    const x = transport(arc.left, arc.tangent, tangent);
    const curvature = norm(cross(tangent, curve.acceleration(t))) / dot(v, v);
    const frame = { s, pos: curve.point(t), tangent, left: x, up: cross(tangent, x), curvature };
    return twist ? rollFrame(frame, twist * s / length) : frame;
  }

  const samples: Frame[] = [at(0)];
  for (const { start, end } of arcs) {
    const n = Math.ceil((end - start) / step);
    if (samples.length + n > 2_000_001) throw new RangeError("Too many spline samples");
    for (let i = 1; i < n; i++) samples.push(at(start + (end - start) * (i / n)));
    samples.push(end === length && closed ? { ...samples[0], s: length } : at(end));
  }
  return { length, closed, samples, at };
}

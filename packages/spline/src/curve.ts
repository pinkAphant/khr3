export type Point = readonly [x: number, y: number, z: number];
export type Vec3 = [number, number, number];

export const add = (a: Point, b: Point, k = 1): Vec3 =>
  [a[0] + k * b[0], a[1] + k * b[1], a[2] + k * b[2]];
export const sub = (a: Point, b: Point) => add(a, b, -1);
export const norm = (a: Point) => Math.hypot(...a);
export const mul = (a: Point, k: number): Vec3 => [a[0] * k, a[1] * k, a[2] * k];

export interface CubicSpan {
  /** Span-local parameter in [0, 1]. */
  point(t: number): Vec3;
  velocity(t: number): Vec3;
  acceleration(t: number): Vec3;
}

// Keep the knot interpolation order used by @khr3/roads so seeded geometry stays reproducible.
function span(p0: Point, p1: Point, p2: Point, p3: Point): CubicSpan {
  const gap = (a: Point, b: Point) => Math.max(1e-6, Math.sqrt(norm(sub(a, b))));
  const t1 = gap(p0, p1), t2 = t1 + gap(p1, p2), t3 = t2 + gap(p2, p3);
  const h = t2 - t1, k = t3 - t2;
  // Endpoint derivatives with respect to local t, then the quadratic and cubic coefficients.
  const d = sub(p2, p1);
  const v = add(mul(d, t1 / t2), sub(p1, p0), h * h / (t1 * t2));
  const w = add(mul(d, k / (h + k)), sub(p3, p2), h * h / (k * (h + k)));
  const b = sub(add(mul(d, 3), v, -2), w), a = add(add(v, w), d, -2);
  return {
    point(t) {
      if (t === 0) return [...p1];
      if (t === 1) return [...p2];
      const u = t1 + h * t;
      const mix = (x: Point, y: Point, lo: number, hi: number) => add(x, sub(y, x), (u - lo) / (hi - lo));
      const l = mix(p0, p1, 0, t1), m = mix(p1, p2, t1, t2), r = mix(p2, p3, t2, t3);
      return mix(mix(l, m, 0, t2), mix(m, r, t1, t3), t1, t2);
    },
    velocity: t => add(v, add(mul(b, 2), a, 3 * t), t),
    acceleration: t => add(mul(b, 2), a, 6 * t),
  };
}

/** Centripetal Catmull–Rom. Repeat the first point to request a periodic seam. */
export function catmullRom(points: readonly Point[]) {
  if (points.length < 2 || points.some(p => p.length !== 3 || !p.every(Number.isFinite)))
    throw new RangeError("Expected at least two finite XYZ control points");
  points = points.map(p => [p[0], p[1], p[2]]);
  const n = points.length - 1;
  const closed = n > 1 && norm(sub(points[0], points[n])) < 1e-9;
  const p = (i: number) => {
    if (closed) return points[(i + n) % n];
    if (i < 0) return sub(mul(points[0], 2), points[1]);
    if (i > n) return sub(mul(points[n], 2), points[n - 1]);
    return points[i];
  };
  const spans = Array.from({ length: n }, (_, i) => {
    const length = norm(sub(p(i + 1), p(i)));
    if (!(length > 0 && Number.isFinite(length))) throw new RangeError("Invalid control point spacing");
    return span(p(i - 1), p(i), p(i + 1), p(i + 2));
  });
  return { closed, spans };
}

/** Five-point Gauss–Legendre quadrature for a smooth interval of a curve's speed. */
export function integrateSpeed(speed: (t: number) => number, lo: number, hi: number) {
  const h = (hi - lo) / 2, m = lo + h;
  const pair = (x: number) => speed(m - h * x) + speed(m + h * x);
  return h * (0.5688888888888889 * speed(m) + 0.4786286704993665 * pair(0.5384693101056831)
    + 0.2369268850561891 * pair(0.906179845938664));
}

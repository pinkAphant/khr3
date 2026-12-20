import * as THREE from 'three';
import { finalizeCadGeometry } from './finalize.js';
import type { SharedCadOptions } from './options.js';
import { filletPolygon2D } from './shape.js';
import { geometryFromTriangles, type Vec2, type Vec3 } from './types.js';

export type ProfilePlane = 'XY' | 'XZ' | 'YZ';

function signedArea(points: readonly Vec2[]): number {
  return (
    points.reduce((area, point, index) => {
      const next = points[(index + 1) % points.length]!;
      return area + point[0] * next[1] - next[0] * point[1];
    }, 0) / 2
  );
}

function orient(points: readonly Vec2[], counterClockwise: boolean): Vec2[] {
  return signedArea(points) > 0 === counterClockwise ? [...points] : [...points].reverse();
}

function cleanLoop2D(pts: readonly Vec2[], eps = 1e-6): Vec2[] {
  const out: Vec2[] = [];
  const eps2 = eps * eps;
  for (const [x, y] of pts) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
    const prev = out[out.length - 1];
    if (!prev || (x - prev[0]) ** 2 + (y - prev[1]) ** 2 > eps2) {
      out.push([x, y]);
    }
  }
  while (out.length > 2) {
    const last = out[out.length - 1]!;
    const first = out[0]!;
    if ((last[0] - first[0]) ** 2 + (last[1] - first[1]) ** 2 <= eps2) out.pop();
    else break;
  }
  return out;
}

export function roundedRectProfile(
  width: number,
  height: number,
  radius = Math.min(width, height) * 0.14,
  center: Vec2 = [0, 0],
  arcSegs = 3,
): Vec2[] {
  const hw = width * 0.5;
  const hh = height * 0.5;
  const rect: Vec2[] = [
    [center[0] - hw, center[1] - hh],
    [center[0] + hw, center[1] - hh],
    [center[0] + hw, center[1] + hh],
    [center[0] - hw, center[1] + hh],
  ];
  return radius > 1e-4 ? filletPolygon2D(rect, radius, arcSegs) : rect;
}

export function ellipseProfile(
  radiusX: number,
  radiusY: number,
  center: Vec2 = [0, 0],
  segments = 24,
): Vec2[] {
  const count = Math.max(6, Math.round(segments));
  return Array.from({ length: count }, (_, i) => {
    const a = (i / count) * Math.PI * 2;
    return [center[0] + Math.cos(a) * radiusX, center[1] + Math.sin(a) * radiusY] as Vec2;
  });
}

/**
 * Evaluates a NACA 4-digit cambered airfoil at normalized chord station `uRaw in [0, 1]`.
 * Returns mean camber line `yc`, camber slope `dyc`, and half-thickness `yt`.
 */
export function evaluateNaca4(
  m: number,
  p: number,
  t: number,
  uRaw: number,
): { yc: number; dyc: number; yt: number } {
  const u = THREE.MathUtils.clamp(uRaw, 0, 1);
  const yt =
    5 *
    t *
    (0.2969 * Math.sqrt(u) - 0.126 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1015 * u * u * u * u);

  if (m <= 1e-6 || p <= 1e-4 || p >= 0.9999) {
    return { yc: 0, dyc: 0, yt };
  }
  if (u < p) {
    const yc = (m / (p * p)) * (2 * p * u - u * u);
    const dyc = ((2 * m) / (p * p)) * (p - u);
    return { yc, dyc, yt };
  }
  const denom = (1 - p) * (1 - p);
  const yc = (m / denom) * (1 - 2 * p + 2 * p * u - u * u);
  const dyc = ((2 * m) / denom) * (p - u);
  return { yc, dyc, yt };
}

/**
 * Generates a closed NACA-00xx symmetric hydrofoil 2D cross-section along X (`[0..chord]` shifted by `leadX`).
 * Leading edge is at `leadX + chord` (+Z forward when rotated) or `leadX` depending on orientation.
 */
export function naca00Profile(
  chord: number,
  thicknessRatio = 0.12,
  samplesPerSide = 10,
  leadX = -chord * 0.5,
): Vec2[] {
  const n = Math.max(4, Math.round(samplesPerSide));
  const upper: Vec2[] = [];
  const lower: Vec2[] = [];
  for (let i = 0; i <= n; i += 1) {
    // Cosine spacing clusters vertices around the high-curvature leading edge
    const beta = (i / n) * Math.PI;
    const u = 0.5 * (1 - Math.cos(beta));
    const rawYt =
      5 *
      thicknessRatio *
      chord *
      (0.2969 * Math.sqrt(u) - 0.126 * u - 0.3516 * u * u + 0.2843 * u * u * u - 0.1036 * u * u * u * u);
    const yt = i > 0 && i < n ? Math.max(rawYt, 0.0015) : rawYt;
    const x = leadX + (1 - u) * chord;
    upper.push([x, yt]);
    if (i > 0 && i < n) lower.unshift([x, -yt]);
  }
  return [...upper, ...lower];
}

function pointOnPlane(point: Vec2, depth: number, plane: ProfilePlane): Vec3 {
  if (plane === 'XZ') return [point[0], depth, -point[1]];
  if (plane === 'YZ') return [depth, point[0], point[1]];
  return [point[0], point[1], depth];
}

function insetConvexOrGentleLoop(ccwLoop: readonly Vec2[], insetM: number): Vec2[] | null {
  const n = ccwLoop.length;
  if (n < 3 || !(insetM > 1e-5)) return null;
  let minEdge = Infinity;
  for (let i = 0; i < n; i += 1) {
    const a = ccwLoop[i]!;
    const b = ccwLoop[(i + 1) % n]!;
    minEdge = Math.min(minEdge, Math.hypot(b[0] - a[0], b[1] - a[1]));
  }
  if (insetM > minEdge * 0.36) return null;

  const result: Vec2[] = [];
  for (let i = 0; i < n; i += 1) {
    const prev = ccwLoop[(i - 1 + n) % n]!;
    const curr = ccwLoop[i]!;
    const next = ccwLoop[(i + 1) % n]!;
    const e0x = curr[0] - prev[0];
    const e0y = curr[1] - prev[1];
    const e1x = next[0] - curr[0];
    const e1y = next[1] - curr[1];
    const l0 = Math.hypot(e0x, e0y);
    const l1 = Math.hypot(e1x, e1y);
    if (l0 < 1e-6 || l1 < 1e-6) return null;
    // Inward unit normals for CCW polygon: (-dy, dx)
    const n0x = -e0y / l0;
    const n0y = e0x / l0;
    const n1x = -e1y / l1;
    const n1y = e1x / l1;
    let bx = n0x + n1x;
    let by = n0y + n1y;
    const bLen = Math.hypot(bx, by);
    if (bLen < 1e-4) {
      bx = n0x;
      by = n0y;
    } else {
      bx /= bLen;
      by /= bLen;
    }
    const denom = Math.max(0.45, bx * n0x + by * n0y);
    const scale = Math.min(insetM * 1.8, insetM / denom);
    result.push([curr[0] + bx * scale, curr[1] + by * scale]);
  }
  if (signedArea(result) <= 1e-7) return null;
  return result;
}

/**
 * Extrudes a 2D outer contour + optional hole loops on a coordinate plane (`"XY" | "XZ" | "YZ"`)
 * into a lattice-snapped, outward-oriented `THREE.BufferGeometry` with optional corner fillets and 45-deg bevels.
 */
export function extrudeProfileGeometry(
  contour: readonly Vec2[],
  holes: readonly (readonly Vec2[])[] = [],
  depthM = 0.05,
  plane: ProfilePlane = 'XY',
  offsetM = 0,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  if (contour.length < 3 || !Number.isFinite(depthM) || !(depthM > 0) || !Number.isFinite(offsetM)) {
    throw new Error('Profile needs three points and finite positive depth');
  }
  const filleted =
    options?.cornerRadiusM && options.cornerRadiusM > 1e-4
      ? filletPolygon2D(contour, options.cornerRadiusM, options.cornerSegs ?? 3)
      : cleanLoop2D(contour);
  const outer = orient(filleted.length >= 3 ? filleted : contour, true);
  const inner = holes.map((hole) => orient(cleanLoop2D(hole), false));

  const requestedBevel = options?.bevelM ?? 0;
  const bevel = inner.length === 0 && requestedBevel > 1e-4 ? Math.min(requestedBevel, depthM * 0.34) : 0;
  const insetOuter = bevel > 0 ? insetConvexOrGentleLoop(outer, bevel) : null;

  const triangles: [Vec3, Vec3, Vec3][] = [];

  if (insetOuter && insetOuter.length === outer.length) {
    const cap = THREE.ShapeUtils.triangulateShape(
      insetOuter.map((p) => new THREE.Vector2(p[0], p[1])),
      [],
    );
    const zMin = offsetM - depthM * 0.5;
    const zMinIn = zMin + bevel;
    const zMaxIn = offsetM + depthM * 0.5 - bevel;
    const zMax = offsetM + depthM * 0.5;

    const ringLowCap = insetOuter.map((p) => pointOnPlane(p, zMin, plane));
    const ringLowBody = outer.map((p) => pointOnPlane(p, zMinIn, plane));
    const ringHighBody = outer.map((p) => pointOnPlane(p, zMaxIn, plane));
    const ringHighCap = insetOuter.map((p) => pointOnPlane(p, zMax, plane));

    for (const [a, b, c] of cap) {
      triangles.push([ringLowCap[a!]!, ringLowCap[c!]!, ringLowCap[b!]!]);
      triangles.push([ringHighCap[a!]!, ringHighCap[b!]!, ringHighCap[c!]!]);
    }
    const n = outer.length;
    for (let i = 0; i < n; i += 1) {
      const j = (i + 1) % n;
      triangles.push(
        [ringLowCap[i]!, ringLowCap[j]!, ringLowBody[j]!],
        [ringLowCap[i]!, ringLowBody[j]!, ringLowBody[i]!],
      );
      if (zMaxIn - zMinIn > 1e-6) {
        triangles.push(
          [ringLowBody[i]!, ringLowBody[j]!, ringHighBody[j]!],
          [ringLowBody[i]!, ringHighBody[j]!, ringHighBody[i]!],
        );
      }
      triangles.push(
        [ringHighBody[i]!, ringHighBody[j]!, ringHighCap[j]!],
        [ringHighBody[i]!, ringHighCap[j]!, ringHighCap[i]!],
      );
    }
  } else {
    const cap = THREE.ShapeUtils.triangulateShape(
      outer.map((point) => new THREE.Vector2(...point)),
      inner.map((hole) => hole.map((point) => new THREE.Vector2(...point))),
    );
    const rings = [outer, ...inner];
    const flat = rings.flat();
    const low = flat.map((point) => pointOnPlane(point, offsetM - depthM / 2, plane));
    const high = flat.map((point) => pointOnPlane(point, offsetM + depthM / 2, plane));
    for (const [a, b, c] of cap) {
      triangles.push([low[a!]!, low[c!]!, low[b!]!]);
      triangles.push([high[a!]!, high[b!]!, high[c!]!]);
    }
    let base = 0;
    for (const ring of rings) {
      for (let index = 0; index < ring.length; index += 1) {
        const a = base + index;
        const b = base + ((index + 1) % ring.length);
        triangles.push([low[a]!, low[b]!, high[b]!], [low[a]!, high[b]!, high[a]!]);
      }
      base += ring.length;
    }
  }

  return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

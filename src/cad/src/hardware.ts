import * as THREE from 'three';
import { mergeOwnedGeometries } from "./finalize.js";
import { finalizeCadGeometry } from './finalize.js';
import type { SharedCadOptions } from './options.js';
import { extrudeProfileGeometry, naca00Profile } from './profiles.js';
import { buildLoftedSolid } from './shells.js';
import { geometryFromTriangles, type Vec2, type Vec3 } from './types.js';

/** A dipped vehicle beam. The child target keeps the glTF light's local -Z axis on the road. */
export function makeHeadlight(name: string): THREE.SpotLight {
  const light = new THREE.SpotLight(0xfff6e5, 2400, 75, 0.255, 0.68, 2);
  light.name = name;
  light.userData.kolmoHeadlight = true;
  light.userData.kolmoBeamCandela = light.intensity;
  light.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, -0.035, 1).normalize());
  light.target.name = name + '_Target';
  light.target.position.set(0, 0, -1);
  light.add(light.target);
  return light;
}

/**
 * Builds a watertight 26-face / 60-triangle chamfered CAD rectangular block
 * so consoles, lockers, hatches, batteries, engine blocks, and cushions catch crisp bevel highlights.
 */
export function makeChamferBox(
  size: Vec3,
  bevelM?: number,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  const [w, h, d] = size;
  if (!(w > 0 && h > 0 && d > 0)) throw new Error('ChamferBox dimensions must be positive');
  const minDim = Math.min(w, h, d);
  const minB = Math.min(0.0015, minDim * 0.12);
  const b = THREE.MathUtils.clamp(bevelM ?? options?.bevelM ?? minDim * 0.11, minB, minDim * 0.34);
  const hw = w * 0.5;
  const hh = h * 0.5;
  const hd = d * 0.5;

  const octRing = (rx: number, ry: number, c: number, z: number): Vec3[] => {
    const xIn = Math.max(1e-4, rx - c);
    const yIn = Math.max(1e-4, ry - c);
    return [
      [-xIn, -ry, z],
      [xIn, -ry, z],
      [rx, -yIn, z],
      [rx, yIn, z],
      [xIn, ry, z],
      [-xIn, ry, z],
      [-rx, yIn, z],
      [-rx, -yIn, z],
    ];
  };

  const endRx = Math.max(2e-4, hw - b);
  const endRy = Math.max(2e-4, hh - b);
  const endC = Math.min(b * 0.5, Math.min(endRx, endRy) * 0.45);
  const zIn = Math.max(0, hd - b);

  const rings: Vec3[][] =
    zIn > 1e-5
      ? [
          octRing(endRx, endRy, endC, -hd),
          octRing(hw, hh, b, -zIn),
          octRing(hw, hh, b, zIn),
          octRing(endRx, endRy, endC, hd),
        ]
      : [octRing(endRx, endRy, endC, -hd), octRing(hw, hh, b, 0), octRing(endRx, endRy, endC, hd)];

  return buildLoftedSolid(rings, options);
}

export function makeTaperedStrut(
  start: Vec3,
  end: Vec3,
  startRadius: number,
  endRadius = startRadius,
  sides = 10,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  if (
    !Number.isInteger(sides) ||
    sides < 3 ||
    !Number.isFinite(startRadius) ||
    !(startRadius > 0) ||
    !Number.isFinite(endRadius) ||
    !(endRadius > 0)
  ) {
    throw new Error('Strut requires finite positive radii and at least three integer sides');
  }
  const origin = new THREE.Vector3(...start);
  const axis = new THREE.Vector3(...end).sub(origin);
  if (axis.lengthSq() < 1e-12) throw new Error('Strut endpoints must be distinct');
  axis.normalize();
  const reference = Math.abs(axis.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
  const u = new THREE.Vector3().crossVectors(reference, axis).normalize();
  const v = new THREE.Vector3().crossVectors(axis, u).normalize();
  const ring = (center: THREE.Vector3, radius: number): Vec3[] =>
    Array.from({ length: sides }, (_, index) => {
      const angle = (index / sides) * Math.PI * 2;
      const point = center
        .clone()
        .addScaledVector(u, Math.cos(angle) * radius)
        .addScaledVector(v, Math.sin(angle) * radius);
      return [point.x, point.y, point.z];
    });
  const lower = ring(origin, startRadius);
  const upper = ring(new THREE.Vector3(...end), endRadius);
  const triangles: [Vec3, Vec3, Vec3][] = [];
  for (let index = 0; index < sides; index += 1) {
    const next = (index + 1) % sides;
    triangles.push([lower[index]!, lower[next]!, upper[next]!], [lower[index]!, upper[next]!, upper[index]!]);
    triangles.push([start, lower[next]!, lower[index]!]);
    triangles.push([end, upper[index]!, upper[next]!]);
  }
  return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

function signedVolume6(triangles: readonly [Vec3, Vec3, Vec3][]): number {
  let vol = 0;
  for (let i = 0; i < triangles.length; i += 1) {
    const [a, b, c] = triangles[i]!;
    vol +=
      a[0] * (b[1] * c[2] - b[2] * c[1]) +
      a[1] * (b[2] * c[0] - b[0] * c[2]) +
      a[2] * (b[0] * c[1] - b[1] * c[0]);
  }
  return vol;
}

export function makeLathe(
  profile: readonly Vec2[],
  sides = 16,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  if (profile.length < 2 || !Number.isInteger(sides) || sides < 3) throw new Error('Lathe profile and sides are too small');
  const rings = profile.map(([radius, height]) => {
    if (!Number.isFinite(radius) || !(radius >= 0) || !Number.isFinite(height)) {
      throw new Error('Lathe radii must be finite and nonnegative');
    }
    if (radius < 1e-9) return [[0, height, 0] as Vec3];
    return Array.from({ length: sides }, (_, index) => {
      const angle = (index / sides) * Math.PI * 2;
      return [Math.cos(angle) * radius, height, Math.sin(angle) * radius] as Vec3;
    });
  });
  const triangles: [Vec3, Vec3, Vec3][] = [];
  for (let row = 0; row + 1 < rings.length; row += 1) {
    const lower = rings[row]!;
    const upper = rings[row + 1]!;
    if (lower.length === 1 && upper.length === 1) continue;
    for (let index = 0; index < sides; index += 1) {
      const next = (index + 1) % sides;
      if (lower.length === 1) triangles.push([lower[0]!, upper[index]!, upper[next]!]);
      else if (upper.length === 1) triangles.push([lower[index]!, upper[0]!, lower[next]!]);
      else triangles.push([lower[index]!, upper[index]!, upper[next]!], [lower[index]!, upper[next]!, lower[next]!]);
    }
  }
  if (signedVolume6(triangles) < 0) {
    for (let i = 0; i < triangles.length; i += 1) {
      const [a, b, c] = triangles[i]!;
      triangles[i] = [a, c, b];
    }
  }
  return finalizeCadGeometry(geometryFromTriangles(triangles, options?.snapToLattice !== false), options);
}

export function makeRing(
  outerRadius: number,
  innerRadius: number,
  depth: number,
  sides = 18,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  if (
    !Number.isFinite(outerRadius) ||
    !Number.isFinite(innerRadius) ||
    !Number.isFinite(depth) ||
    !(outerRadius > innerRadius && innerRadius > 0 && depth > 0) ||
    !Number.isInteger(sides) ||
    sides < 3
  ) {
    throw new Error('Ring radii, depth, or sides are invalid');
  }
  const points = Array.from({ length: sides }, (_, index) => {
    const angle = (index / sides) * Math.PI * 2;
    return [Math.cos(angle), Math.sin(angle)] as Vec2;
  });
  const outer = points.map(([x, y]) => [x * outerRadius, y * outerRadius] as Vec2);
  const inner = points.map(([x, y]) => [x * innerRadius, y * innerRadius] as Vec2);
  return extrudeProfileGeometry(outer, [inner], depth, 'XY', 0, options);
}

/**
 * Sweeps a circular cross-section along a 3D Catmull-Rom spline using rotation-minimizing
 * parallel-transport (Bishop) frames so planar/arched tubes never pinch or twist, with exact
 * outward-facing manifold winding for both open (capped) and closed (seamless toroidal) loops.
 */
export function makeSweptTube(
  points: readonly Vec3[],
  radius: number,
  opts?: { tubularSegments?: number; radialSegments?: number; closed?: boolean; cad?: SharedCadOptions },
): THREE.BufferGeometry {
  if (points.length < 2 || !(radius > 0)) throw new Error('Swept tube requires >= 2 points and positive radius');
  const radial = Math.max(5, Math.round(opts?.radialSegments ?? 8));
  const tubular = Math.max(points.length * 3, Math.round(opts?.tubularSegments ?? Math.max(12, points.length * 5)));
  const closed = opts?.closed ?? false;
  const curve = new THREE.CatmullRomCurve3(
    points.map((p) => new THREE.Vector3(p[0], p[1], p[2])),
    closed,
    'centripetal',
  );

  const centers: THREE.Vector3[] = [];
  const tangents: THREE.Vector3[] = [];
  for (let i = 0; i <= tubular; i += 1) {
    const t = i / tubular;
    centers.push(curve.getPointAt(t));
    tangents.push(curve.getTangentAt(t).normalize());
  }

  const normals: THREE.Vector3[] = [];
  const binormals: THREE.Vector3[] = [];
  const t0 = tangents[0]!;
  const refAxis = Math.abs(t0.y) < 0.9 ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(1, 0, 0);
  const n0 = new THREE.Vector3().crossVectors(refAxis, t0).normalize();
  normals.push(n0);
  binormals.push(new THREE.Vector3().crossVectors(t0, n0).normalize());

  const rotQ = new THREE.Quaternion();
  for (let i = 1; i <= tubular; i += 1) {
    const prevT = tangents[i - 1]!;
    const currT = tangents[i]!;
    const prevN = normals[i - 1]!;
    rotQ.setFromUnitVectors(prevT, currT);
    const currN = prevN.clone().applyQuaternion(rotQ);
    currN.addScaledVector(currT, -currN.dot(currT)).normalize();
    normals.push(currN);
    binormals.push(new THREE.Vector3().crossVectors(currT, currN).normalize());
  }

  if (closed) {
    const nEnd = normals[tubular]!;
    const b0 = binormals[0]!;
    const twistAngle = Math.atan2(nEnd.dot(b0), nEnd.dot(n0));
    if (Math.abs(twistAngle) > 1e-6) {
      const twistQ = new THREE.Quaternion();
      for (let i = 1; i <= tubular; i += 1) {
        twistQ.setFromAxisAngle(tangents[i]!, -twistAngle * (i / tubular));
        normals[i]!.applyQuaternion(twistQ).normalize();
        binormals[i]!.crossVectors(tangents[i]!, normals[i]!).normalize();
      }
    }
  }

  const ringCount = closed ? tubular : tubular + 1;
  const rings: Vec3[][] = [];
  for (let i = 0; i < ringCount; i += 1) {
    const center = centers[i]!;
    const n = normals[i]!;
    const b = binormals[i]!;
    const ring: Vec3[] = [];
    for (let j = 0; j < radial; j += 1) {
      const a = (j / radial) * Math.PI * 2;
      const ca = Math.cos(a) * radius;
      const sa = Math.sin(a) * radius;
      ring.push([
        center.x + n.x * ca + b.x * sa,
        center.y + n.y * ca + b.y * sa,
        center.z + n.z * ca + b.z * sa,
      ]);
    }
    rings.push(ring);
  }

  const triangles: [Vec3, Vec3, Vec3][] = [];
  const spanCount = tubular;
  for (let s = 0; s < spanCount; s += 1) {
    const r0 = rings[s]!;
    const r1 = rings[(s + 1) % ringCount]!;
    for (let j = 0; j < radial; j += 1) {
      const k = (j + 1) % radial;
      triangles.push([r0[j]!, r0[k]!, r1[k]!], [r0[j]!, r1[k]!, r1[j]!]);
    }
  }

  if (!closed) {
    const cStart = centers[0]!;
    const startPt: Vec3 = [cStart.x, cStart.y, cStart.z];
    const rStart = rings[0]!;
    const cEnd = centers[tubular]!;
    const endPt: Vec3 = [cEnd.x, cEnd.y, cEnd.z];
    const rEnd = rings[ringCount - 1]!;
    for (let j = 0; j < radial; j += 1) {
      const k = (j + 1) % radial;
      triangles.push([startPt, rStart[k]!, rStart[j]!]);
      triangles.push([endPt, rEnd[j]!, rEnd[k]!]);
    }
  }

  if (signedVolume6(triangles) < 0) {
    for (let i = 0; i < triangles.length; i += 1) {
      const [a, b, c] = triangles[i]!;
      triangles[i] = [a, c, b];
    }
  }

  return finalizeCadGeometry(geometryFromTriangles(triangles, opts?.cad?.snapToLattice !== false), opts?.cad);
}

export interface NacaFoilOptions {
  rootChord: number;
  tipChord: number;
  /** Span distance along -Y (downward fin/keel/rudder by default, or +Y if `upward: true`) */
  span: number;
  thicknessRatio?: number;
  /** Aft rake offset of tip relative to root along -Z (meters) */
  sweepM?: number;
  /** Lateral cant offset of tip along X (meters, for twin side bite fins) */
  cantM?: number;
  spanSteps?: number;
  chordSamples?: number;
  upward?: boolean;
  cad?: SharedCadOptions;
}

/**
 * Builds a tapered, swept 3D NACA-00xx symmetric hydrofoil blade oriented along +Z forward / -Y span.
 */
export function makeNacaFoil(opts: NacaFoilOptions): THREE.BufferGeometry {
  const steps = Math.max(2, Math.round(opts.spanSteps ?? 5));
  const samples = Math.max(6, Math.round(opts.chordSamples ?? 9));
  const tRatio = opts.thicknessRatio ?? 0.12;
  const sweep = opts.sweepM ?? 0;
  const cant = opts.cantM ?? 0;
  const dirY = opts.upward ? 1 : -1;

  const rings: Vec3[][] = [];
  for (let s = 0; s <= steps; s += 1) {
    const v = s / steps;
    const tipEase = v > 0.85 ? 1 - 0.32 * ((v - 0.85) / 0.15) ** 2 : 1;
    const chord = THREE.MathUtils.lerp(opts.rootChord, opts.tipChord, v) * tipEase;
    const thick = tRatio * (1 - 0.2 * v);
    const y = dirY * opts.span * v;
    const zShift = -sweep * (v * (0.65 + 0.35 * v));
    const xShift = cant * v;
    const section = naca00Profile(chord, thick, samples, -chord * 0.5);
    rings.push(section.map(([zLocal, xHalf]) => [xShift + xHalf, y, zShift + zLocal] as Vec3));
  }
  return buildLoftedSolid(rings, opts.cad);
}

/** Builds a detailed multi-part merged marine horn cleat geometry centered on `Y = 0` mounting deck plane. */
export function makeCleatGeometry(lengthM = 0.18, options?: SharedCadOptions): THREE.BufferGeometry {
  const s = lengthM / 0.18;
  const subOpts: SharedCadOptions = { skipFinalize: true, snapToLattice: options?.snapToLattice };
  const base = makeChamferBox([0.042 * s, 0.012 * s, 0.078 * s], 0.003 * s, { ...subOpts, translate: [0, 0.006 * s, 0] });
  const legF = makeTaperedStrut([0, 0.011 * s, 0.023 * s], [0, 0.034 * s, 0.027 * s], 0.0095 * s, 0.0085 * s, 8, subOpts);
  const legR = makeTaperedStrut([0, 0.011 * s, -0.023 * s], [0, 0.034 * s, -0.027 * s], 0.0095 * s, 0.0085 * s, 8, subOpts);
  const hornAft = makeTaperedStrut([0, 0.036 * s, -0.09 * s], [0, 0.036 * s, -0.001 * s], 0.006 * s, 0.0125 * s, 8, subOpts);
  const hornFwd = makeTaperedStrut([0, 0.036 * s, 0.001 * s], [0, 0.036 * s, 0.09 * s], 0.0125 * s, 0.006 * s, 8, subOpts);
  const parts = [base, legF, legR, hornAft, hornFwd];
  const merged = mergeOwnedGeometries(parts);
  return finalizeCadGeometry(merged, options);
}

/** Builds a spoked marine helm wheel in the XY plane (axis along Z, ready for live steering rotation around local Z). */
export function makeHelmWheelGeometry(
  radiusM = 0.22,
  spokes = 5,
  woodenHandles = false,
  options?: SharedCadOptions,
): THREE.BufferGeometry {
  const rawRim = new THREE.TorusGeometry(radiusM, Math.max(0.011, radiusM * 0.075), 8, 22);
  const rim = rawRim.toNonIndexed();
  rawRim.dispose();
  const rawHub = new THREE.CylinderGeometry(radiusM * 0.17, radiusM * 0.2, radiusM * 0.22, 12);
  rawHub.rotateX(Math.PI / 2);
  const hub = rawHub.toNonIndexed();
  rawHub.dispose();
  const subOpts: SharedCadOptions = { skipFinalize: true, snapToLattice: options?.snapToLattice };
  const pieces: THREE.BufferGeometry[] = [rim, hub];
  for (let i = 0; i < spokes; i += 1) {
    const a = (i / spokes) * Math.PI * 2;
    const outerR = woodenHandles ? radiusM * 1.24 : radiusM * 0.96;
    const spoke = makeTaperedStrut(
      [Math.cos(a) * radiusM * 0.14, Math.sin(a) * radiusM * 0.14, 0],
      [Math.cos(a) * outerR, Math.sin(a) * outerR, 0],
      radiusM * 0.045,
      woodenHandles ? radiusM * 0.055 : radiusM * 0.034,
      8,
      subOpts,
    );
    pieces.push(spoke);
  }
  const merged = mergeOwnedGeometries(pieces, { prepare(g) {
    const ni = g.index ? g.toNonIndexed() : g;
    ni.computeVertexNormals();
    ni.deleteAttribute('uv');
    ni.deleteAttribute('_cadBary');
    ni.deleteAttribute('_cadEdge');
    return ni;
  } });
  return finalizeCadGeometry(merged, options);
}

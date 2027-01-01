import * as THREE from 'three';
import { toCreasedNormals } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { triangleCorners, SIDE_METERS } from '@khr3/c12';
import {
    applyBoxUVs,
    applyCadCreaseAttributes,
    makeChamferBox,
    makeLathe,
    makeRing,
    makeTaperedStrut,
    type Vec2,
    type Vec3,
} from './mesh.js';
import { ensureOutwardWinding } from './diagnostics.js';

export { applyBoxUVs, applyCadCreaseAttributes };

/**
 * Exact 0.2 mm integer vertex snap scale (5000 units per meter).
 * Use for independent details. Rotated C12 socket coordinates need full precision.
 */
const VERTEX_SNAP_PER_METER = 5000;
const CREASE_ANGLE_RAD = (28 * Math.PI) / 180;

const _tmpColor = new THREE.Color();
const _tmpRgb = { r: 0, g: 0, b: 0 };
const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _rotMat = new THREE.Matrix4();
const _euler = new THREE.Euler();

/** Convert exact integer millimeters to SI meters. */
export function mm(millimeters: number): number {
  return Math.round(millimeters) * 0.001;
}

/** Quantize a coordinate to the 0.2 mm shared C12 CAD vertex lattice. */
export function snapCoord(meters: number): number {
  const q = Math.round(meters * VERTEX_SNAP_PER_METER) / VERTEX_SNAP_PER_METER;
  return Object.is(q, -0) ? 0 : q;
}

/** Quantize an sRGB hex color to 15-bit RGB555 (5 bits per channel, 0..31) in linear space. */
export function rgb555Linear(hex: string | number, brightness = 1.0): [number, number, number] {
  _tmpColor.set(hex);
  _tmpColor.getRGB(_tmpRgb, THREE.SRGBColorSpace);
  const sr = Math.min(1, Math.max(0, _tmpRgb.r * brightness));
  const sg = Math.min(1, Math.max(0, _tmpRgb.g * brightness));
  const sb = Math.min(1, Math.max(0, _tmpRgb.b * brightness));
  const q5 = (c: number) => Math.round(c * 31) / 31;
  _tmpColor.setRGB(q5(sr), q5(sg), q5(sb), THREE.SRGBColorSpace);
  return [_tmpColor.r, _tmpColor.g, _tmpColor.b];
}

export function snapGeometryPositions(geometry: THREE.BufferGeometry): void {
  const pos = geometry.getAttribute('position') as THREE.BufferAttribute | undefined;
  if (!pos) return;
  for (let i = 0; i < pos.count; i++) {
    pos.setXYZ(
      i,
      snapCoord(pos.getX(i)),
      snapCoord(pos.getY(i)),
      snapCoord(pos.getZ(i)),
    );
  }
  pos.needsUpdate = true;
}

export interface CadPartOptions {
  /** False for pieces whose sockets live on the exact metric C12 lattice. */
  readonly snapToGrid?: boolean;
  readonly uvTileM?: number;
  readonly creaseAngleRad?: number;
  /** Subtle vertical AO gradient [bottomFactor, topFactor] baked into RGB555 vertex colors. */
  readonly aoVertical?: readonly [number, number];
}

function bakeRgb555VertexColors(
  geo: THREE.BufferGeometry,
  colorHex: string | number,
  options?: CadPartOptions,
): void {
  const pos = geo.getAttribute('position') as THREE.BufferAttribute;
  const norm = geo.getAttribute('normal') as THREE.BufferAttribute | undefined;
  geo.computeBoundingBox();
  const bb = geo.boundingBox;
  const minY = bb ? bb.min.y : 0;
  const spanY = bb ? Math.max(0.02, bb.max.y - bb.min.y) : 1;
  const [aoBot, aoTop] = options?.aoVertical ?? [0.91, 1.04];

  const colors = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    const tY = Math.min(1, Math.max(0, (pos.getY(i) - minY) / spanY));
    const ny = norm ? norm.getY(i) : 0;
    const shade = (aoBot + (aoTop - aoBot) * tY) * (ny < -0.6 ? 0.88 : ny > 0.6 ? 1.03 : 0.98);
    const [r, g, b] = rgb555Linear(colorHex, shade);
    colors[i * 3] = r;
    colors[i * 3 + 1] = g;
    colors[i * 3 + 2] = b;
  }
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
}

/**
 * Converts a solid primitive into a non-indexed, outward-wound, 0.2 mm vertex-snapped,
 * creased-normal, RGB555 vertex-colored CAD part ready for `mergeCadParts`, using the
 * shared `src/cad/` UV, winding, and crease-ink attribute pipeline.
 */
export function finalizeCadPart(
  raw: THREE.BufferGeometry,
  colorHex: string | number,
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const creaseRad = options?.creaseAngleRad ?? CREASE_ANGLE_RAD;
  const creased = toCreasedNormals(raw, creaseRad);
  if (creased !== raw) raw.dispose();

  let geo = creased.index ? creased.toNonIndexed() : creased;
  if (geo !== creased) creased.dispose();

  if (options?.snapToGrid !== false) snapGeometryPositions(geo);
  ensureOutwardWinding(geo);
  applyBoxUVs(geo, options?.uvTileM ?? 1.0);
  bakeRgb555VertexColors(geo, colorHex, options);
  geo = applyCadCreaseAttributes(geo, THREE.MathUtils.radToDeg(creaseRad));
  return geo;
}

/**
 * Finishes a geometry already finalized by `src/cad/` (`makeChamferBox`, `makeLathe`, `makeRing`,
 * `makeTaperedStrut`, `makeHelmWheelGeometry`) without running a second crease/winding pass.
 */
export function colorizePreFinalizedCadPart(
  geo: THREE.BufferGeometry,
  colorHex: string | number,
  options?: CadPartOptions,
): THREE.BufferGeometry {
  let out = geo.index ? geo.toNonIndexed() : geo;
  if (out !== geo) geo.dispose();
  if (options?.snapToGrid !== false) snapGeometryPositions(out);
  out.computeVertexNormals();
  applyBoxUVs(out, options?.uvTileM ?? 1.0);
  bakeRgb555VertexColors(out, colorHex, options);
  if (
    !out.getAttribute('_cadBary') ||
    !out.getAttribute('_cadEdge') ||
    options?.creaseAngleRad !== undefined
  ) {
    const creaseRad = options?.creaseAngleRad ?? CREASE_ANGLE_RAD;
    out = applyCadCreaseAttributes(out, THREE.MathUtils.radToDeg(creaseRad));
  }
  return out;
}

/** Merge multiple finalized CAD parts into a single multi-colored BufferGeometry and dispose inputs. */
export function mergeCadParts(parts: readonly THREE.BufferGeometry[]): THREE.BufferGeometry {
  let totalVerts = 0;
  for (const p of parts) {
    const pos = p.getAttribute('position');
    if (pos) totalVerts += pos.count;
  }

  const outPos = new Float32Array(totalVerts * 3);
  const outNorm = new Float32Array(totalVerts * 3);
  const outUv = new Float32Array(totalVerts * 2);
  const outCol = new Float32Array(totalVerts * 3);
  const outBary = new Float32Array(totalVerts * 3);
  const outEdge = new Float32Array(totalVerts * 3);

  let offset = 0;
  for (const p of parts) {
    const pos = p.getAttribute('position') as THREE.BufferAttribute | undefined;
    if (!pos || pos.count === 0) {
      p.dispose();
      continue;
    }
    const norm = p.getAttribute('normal') as THREE.BufferAttribute | undefined;
    const uv = p.getAttribute('uv') as THREE.BufferAttribute | undefined;
    const col = p.getAttribute('color') as THREE.BufferAttribute | undefined;
    const bary = p.getAttribute('_cadBary') as THREE.BufferAttribute | undefined;
    const edge = p.getAttribute('_cadEdge') as THREE.BufferAttribute | undefined;

    outPos.set(pos.array as Float32Array, offset * 3);
    if (norm) outNorm.set(norm.array as Float32Array, offset * 3);
    if (uv) outUv.set(uv.array as Float32Array, offset * 2);
    if (col) outCol.set(col.array as Float32Array, offset * 3);
    else outCol.fill(1, offset * 3, (offset + pos.count) * 3);
    if (bary) outBary.set(bary.array as Float32Array, offset * 3);
    else outBary.fill(1, offset * 3, (offset + pos.count) * 3);
    if (edge) outEdge.set(edge.array as Float32Array, offset * 3);
    else outEdge.fill(1, offset * 3, (offset + pos.count) * 3);

    offset += pos.count;
    p.dispose();
  }

  const merged = new THREE.BufferGeometry();
  merged.setAttribute('position', new THREE.BufferAttribute(outPos, 3));
  merged.setAttribute('normal', new THREE.BufferAttribute(outNorm, 3));
  merged.setAttribute('uv', new THREE.BufferAttribute(outUv, 2));
  merged.setAttribute('color', new THREE.BufferAttribute(outCol, 3));
  merged.setAttribute('_cadBary', new THREE.BufferAttribute(outBary, 3));
  merged.setAttribute('_cadEdge', new THREE.BufferAttribute(outEdge, 3));
  merged.computeBoundingBox();
  merged.computeBoundingSphere();
  return merged;
}

/**
 * Returns a clean glTF 2.0 export clone with standard attributes (`POSITION`, `NORMAL`, `TEXCOORD_0`, `COLOR_0`),
 * stripping internal shader-only `_cadBary` and `_cadEdge` attributes before binary `.glb` packing.
 */
export function cloneForCleanGltfExport(source: THREE.BufferGeometry): THREE.BufferGeometry {
  const clone = source.clone();
  clone.deleteAttribute('_cadBary');
  clone.deleteAttribute('_cadEdge');
  return clone;
}

function applyOptionalRotationAndTranslation(
  geometry: THREE.BufferGeometry,
  cx: number,
  cy: number,
  cz: number,
  rot?: { rx?: number; ry?: number; rz?: number },
): void {
  if (rot && (rot.rx || rot.ry || rot.rz)) {
    _euler.set(rot.rx ?? 0, rot.ry ?? 0, rot.rz ?? 0, 'YXZ');
    _rotMat.makeRotationFromEuler(_euler);
    geometry.applyMatrix4(_rotMat);
  }
  if (cx !== 0 || cy !== 0 || cz !== 0) {
    geometry.translate(cx, cy, cz);
  }
}

export function cadBox(
  w: number,
  h: number,
  d: number,
  cx: number,
  cy: number,
  cz: number,
  colorHex: string | number,
  rot?: { rx?: number; ry?: number; rz?: number },
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const g = new THREE.BoxGeometry(w, h, d);
  applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
  return finalizeCadPart(g, colorHex, options);
}

/** Vertex-colored beveled CAD block built directly on `makeChamferBox`. */
export function cadChamferBox(
  w: number,
  h: number,
  d: number,
  cx: number,
  cy: number,
  cz: number,
  colorHex: string | number,
  bevelM?: number,
  rot?: { rx?: number; ry?: number; rz?: number },
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const minDim = Math.min(w, h, d);
  if (minDim < 0.004) {
    const g = new THREE.BoxGeometry(w, h, d);
    applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
    return finalizeCadPart(g, colorHex, options);
  }
  const g = makeChamferBox([w, h, d], bevelM, { flatShading: true, snapToLattice: false, edgeInkDeg: 28 });
  applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
  return colorizePreFinalizedCadPart(g, colorHex, options);
}

/** Vertex-colored revolved CAD solid built directly on `makeLathe`. */
export function cadLathe(
  profile: readonly Vec2[],
  sides: number,
  cx: number,
  cy: number,
  cz: number,
  colorHex: string | number,
  rot?: { rx?: number; ry?: number; rz?: number },
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const g = makeLathe(profile, sides, { flatShading: true, snapToLattice: false, edgeInkDeg: 28 });
  applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
  return colorizePreFinalizedCadPart(g, colorHex, options);
}

/** Vertex-colored tapered structural strut built directly on `makeTaperedStrut`. */
export function cadStrut(
  start: Vec3,
  end: Vec3,
  startRadius: number,
  endRadius: number,
  sides: number,
  colorHex: string | number,
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const g = makeTaperedStrut(start, end, startRadius, endRadius, sides, {
    flatShading: true,
    snapToLattice: false,
    edgeInkDeg: 28,
  });
  return colorizePreFinalizedCadPart(g, colorHex, options);
}

/** Vertex-colored ring built directly on `makeRing`. */
export function cadRing(
  outerRadius: number,
  innerRadius: number,
  depth: number,
  sides: number,
  cx: number,
  cy: number,
  cz: number,
  colorHex: string | number,
  rot?: { rx?: number; ry?: number; rz?: number },
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const g = makeRing(outerRadius, innerRadius, depth, sides, {
    flatShading: true,
    snapToLattice: false,
    edgeInkDeg: 28,
  });
  applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
  return colorizePreFinalizedCadPart(g, colorHex, options);
}

export function cadCylinder(
  rTop: number,
  rBottom: number,
  height: number,
  radialSegments: number,
  cx: number,
  cy: number,
  cz: number,
  colorHex: string | number,
  rot?: { rx?: number; ry?: number; rz?: number },
  options?: CadPartOptions,
): THREE.BufferGeometry {
  const g = new THREE.CylinderGeometry(rTop, rBottom, height, radialSegments);
  applyOptionalRotationAndTranslation(g, cx, cy, cz, rot);
  return finalizeCadPart(g, colorHex, options);
}

/** Extrudes a 2D polygon `[u, v][]` along +Z `[0..depth]` then transforms into target CAD coordinates. */
export function cadExtrudePolygon(
  points2D: ReadonlyArray<readonly [number, number]>,
  depth: number,
  colorHex: string | number,
  transform?: (geo: THREE.BufferGeometry) => void,
  options?: CadPartOptions & { bevel?: number },
): THREE.BufferGeometry {
  const shape = new THREE.Shape();
  points2D.forEach(([u, v], idx) => {
    if (idx === 0) shape.moveTo(u, v);
    else shape.lineTo(u, v);
  });
  shape.closePath();

  const bevel = options?.bevel ?? 0;
  const g = new THREE.ExtrudeGeometry(shape, {
    steps: 1,
    depth,
    bevelEnabled: bevel > 0,
    bevelThickness: bevel,
    bevelSize: bevel,
    bevelSegments: 1,
  });
  if (transform) transform(g);
  return finalizeCadPart(g, colorHex, options);
}

/** Ordered +Y-up equilateral C12 3.0m triangle corners in Three.js XZ plane. */
export function orderedC12TriangleXZ(insetM = 0, bayWidthM: number = SIDE_METERS): [[number, number], [number, number], [number, number]] {
  const c = triangleCorners();
  const ax = c[1][0] - c[0][0];
  const az = c[1][2] - c[0][2];
  const bx = c[2][0] - c[0][0];
  const bz = c[2][2] - c[0][2];
  const ccw = az * bx - ax * bz >= 0 ? [c[0], c[1], c[2]] : [c[0], c[2], c[1]];
  const inradius = bayWidthM / Math.sqrt(12);
  const scale = (bayWidthM / SIDE_METERS) * Math.max(0.05, 1 - insetM / inradius);
  return [
    [ccw[0]![0] * scale, ccw[0]![2] * scale],
    [ccw[1]![0] * scale, ccw[1]![2] * scale],
    [ccw[2]![0] * scale, ccw[2]![2] * scale],
  ];
}

/**
 * Exact C12 equilateral triangular prism between `yBottom` and `yTop`, optionally tapered
 * (`bottomInsetM` flares or rakes the underside like a chined watercraft prow).
 */
export function cadTriFrustum(
  yBottom: number,
  yTop: number,
  topInsetM: number,
  bottomInsetM: number,
  colorHex: string | number,
  options?: CadPartOptions,
  bayWidthM: number = SIDE_METERS,
): THREE.BufferGeometry {
  const top = orderedC12TriangleXZ(topInsetM, bayWidthM);
  const bot = orderedC12TriangleXZ(bottomInsetM, bayWidthM);

  const verts: number[] = [];
  const pushTri = (
    a: [number, number, number],
    b: [number, number, number],
    c: [number, number, number],
  ) => {
    verts.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
  };

  const t0: [number, number, number] = [top[0][0], yTop, top[0][1]];
  const t1: [number, number, number] = [top[1][0], yTop, top[1][1]];
  const t2: [number, number, number] = [top[2][0], yTop, top[2][1]];

  const b0: [number, number, number] = [bot[0][0], yBottom, bot[0][1]];
  const b1: [number, number, number] = [bot[1][0], yBottom, bot[1][1]];
  const b2: [number, number, number] = [bot[2][0], yBottom, bot[2][1]];

  _vA.set(t1[0] - t0[0], 0, t1[2] - t0[2]);
  _vB.set(t2[0] - t0[0], 0, t2[2] - t0[2]);
  const topUp = _vA.clone().cross(_vB).y >= 0;

  if (topUp) {
    pushTri(t0, t1, t2);
    pushTri(b0, b2, b1);
    const pairs: Array<[[number, number, number], [number, number, number], [number, number, number], [number, number, number]]> = [
      [b0, b1, t1, t0],
      [b1, b2, t2, t1],
      [b2, b0, t0, t2],
    ];
    for (const [p0, p1, p2, p3] of pairs) {
      pushTri(p0, p1, p2);
      pushTri(p0, p2, p3);
    }
  } else {
    pushTri(t0, t2, t1);
    pushTri(b0, b1, b2);
    const pairs: Array<[[number, number, number], [number, number, number], [number, number, number], [number, number, number]]> = [
      [b1, b0, t0, t1],
      [b2, b1, t1, t2],
      [b0, b2, t2, t0],
    ];
    for (const [p0, p1, p2, p3] of pairs) {
      pushTri(p0, p1, p2);
      pushTri(p0, p2, p3);
    }
  }

  const g = new THREE.BufferGeometry();
  g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(verts), 3));
  g.computeVertexNormals();
  return finalizeCadPart(g, colorHex, options);
}

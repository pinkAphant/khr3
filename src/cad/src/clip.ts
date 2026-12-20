import * as THREE from 'three';
import type { Vec3 } from './types.js';

export interface SceneClipTransform {
  offset: Vec3;
  rotationDeg: Vec3;
  scale: number;
}

export interface ScenePlaneClipReport {
  before: number;
  after: number;
  clippedMeshes: number;
  yRange: [number, number];
}

export function countBufferGeometryTriangles(geometry: THREE.BufferGeometry): number {
  return Math.floor((geometry.index?.count ?? geometry.getAttribute('position')?.count ?? 0) / 3);
}

export function buildClipTransformMatrix(transform: SceneClipTransform): THREE.Matrix4 {
  const euler = new THREE.Euler(
    THREE.MathUtils.degToRad(transform.rotationDeg[0]),
    THREE.MathUtils.degToRad(transform.rotationDeg[1]),
    THREE.MathUtils.degToRad(transform.rotationDeg[2]),
    'XYZ',
  );
  const quat = new THREE.Quaternion().setFromEuler(euler);
  return new THREE.Matrix4().compose(
    new THREE.Vector3(...transform.offset),
    quat,
    new THREE.Vector3(transform.scale, transform.scale, transform.scale),
  );
}

function getOrSaveOriginalGeometry(mesh: THREE.Mesh): THREE.BufferGeometry {
  const existing = mesh.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined;
  if (existing) return existing;
  mesh.userData.khrOriginalGeometry = mesh.geometry;
  return mesh.geometry;
}

/**
 * Computes the aligned `[minY, maxY]` span of `root` under `transform`
 * using each mesh's preserved original geometry so non-destructive cuts stay stable.
 */
export function computeAlignedSceneYRange(
  root: THREE.Object3D,
  transform: SceneClipTransform = { offset: [0, 0, 0], rotationDeg: [0, 0, 0], scale: 1 },
): [number, number] {
  root.updateMatrixWorld(true);
  const wrapper = buildClipTransformMatrix(transform);
  const mat = new THREE.Matrix4();
  const pt = new THREE.Vector3();
  let minY = Infinity;
  let maxY = -Infinity;

  root.traverse((object) => {
    if (!(object instanceof THREE.Mesh)) return;
    const geom = (object.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined) ?? object.geometry;
    const pos = geom.getAttribute('position');
    if (!pos || pos.count === 0) return;
    mat.multiplyMatrices(wrapper, object.matrixWorld);
    for (let i = 0; i < pos.count; i++) {
      pt.fromBufferAttribute(pos, i).applyMatrix4(mat);
      if (pt.y < minY) minY = pt.y;
      if (pt.y > maxY) maxY = pt.y;
    }
  });

  if (!Number.isFinite(minY) || !Number.isFinite(maxY)) return [-0.5, 0.5];
  return [Number(minY.toFixed(4)), Number(maxY.toFixed(4))];
}

function readAttrComponents(
  attr: THREE.BufferAttribute | THREE.InterleavedBufferAttribute,
  vertexIndex: number,
): number[] {
  const out: number[] = [];
  for (let c = 0; c < attr.itemSize; c++) {
    if (c === 0) out.push(attr.getX(vertexIndex));
    else if (c === 1) out.push(attr.getY(vertexIndex));
    else if (c === 2) out.push(attr.getZ(vertexIndex));
    else out.push(attr.getW(vertexIndex));
  }
  return out;
}

/**
 * Exact Sutherland–Hodgman triangle clipping against `plane`:
 * keeps the half-space `plane.distanceToPoint(p) >= 0`, linearly interpolating
 * every vertex attribute (position, normal, uv, tangent, color) along cut edges.
 */
export function clipGeometryBelowPlane(
  geometry: THREE.BufferGeometry,
  plane: THREE.Plane,
): THREE.BufferGeometry {
  const posAttr = geometry.getAttribute('position');
  const output = new THREE.BufferGeometry();
  if (!posAttr || posAttr.count === 0) return output;

  const attrEntries = Object.entries(geometry.attributes).map(([name, attr]) => ({
    name,
    attr,
    itemSize: attr.itemSize,
    values: [] as number[],
  }));
  const index = geometry.index;
  const triCount = countBufferGeometryTriangles(geometry);
  const eps = 1e-6;

  interface ClipVertex {
    pos: THREE.Vector3;
    dist: number;
    attrs: number[][];
  }

  const makeVertex = (vIdx: number): ClipVertex => {
    const pos = new THREE.Vector3().fromBufferAttribute(posAttr, vIdx);
    return {
      pos,
      dist: plane.distanceToPoint(pos),
      attrs: attrEntries.map((entry) => readAttrComponents(entry.attr, vIdx)),
    };
  };

  const lerpVertex = (a: ClipVertex, b: ClipVertex): ClipVertex => {
    const denom = a.dist - b.dist;
    const t = Math.abs(denom) > 1e-12 ? THREE.MathUtils.clamp(a.dist / denom, 0, 1) : 0.5;
    const pos = new THREE.Vector3().lerpVectors(a.pos, b.pos, t);
    const attrs = attrEntries.map((entry, idx) => {
      const av = a.attrs[idx]!;
      const bv = b.attrs[idx]!;
      const res = new Array<number>(entry.itemSize);
      for (let c = 0; c < entry.itemSize; c++) {
        res[c] = av[c]! + (bv[c]! - av[c]!) * t;
      }
      if (entry.name === 'normal' && entry.itemSize === 3) {
        const len = Math.hypot(res[0]!, res[1]!, res[2]!);
        if (len > 1e-8) {
          res[0]! /= len;
          res[1]! /= len;
          res[2]! /= len;
        }
      }
      return res;
    });
    return { pos, dist: 0, attrs };
  };

  const emitTri = (v0: ClipVertex, v1: ClipVertex, v2: ClipVertex) => {
    const ab = new THREE.Vector3().subVectors(v1.pos, v0.pos);
    const ac = new THREE.Vector3().subVectors(v2.pos, v0.pos);
    if (ab.cross(ac).lengthSq() <= 1e-16) return;
    for (const v of [v0, v1, v2]) {
      for (let i = 0; i < attrEntries.length; i++) {
        const vals = v.attrs[i]!;
        for (let c = 0; c < vals.length; c++) {
          attrEntries[i]!.values.push(vals[c]!);
        }
      }
    }
  };

  for (let t = 0; t < triCount; t++) {
    const i0 = index ? index.getX(t * 3) : t * 3;
    const i1 = index ? index.getX(t * 3 + 1) : t * 3 + 1;
    const i2 = index ? index.getX(t * 3 + 2) : t * 3 + 2;
    const poly = [makeVertex(i0), makeVertex(i1), makeVertex(i2)];

    if (poly[0]!.dist < -eps && poly[1]!.dist < -eps && poly[2]!.dist < -eps) continue;
    if (poly[0]!.dist >= -eps && poly[1]!.dist >= -eps && poly[2]!.dist >= -eps) {
      emitTri(poly[0]!, poly[1]!, poly[2]!);
      continue;
    }

    const clipped: ClipVertex[] = [];
    for (let i = 0; i < 3; i++) {
      const curr = poly[i]!;
      const next = poly[(i + 1) % 3]!;
      const currIn = curr.dist >= -eps;
      const nextIn = next.dist >= -eps;
      if (currIn) clipped.push(curr);
      if (currIn !== nextIn) clipped.push(lerpVertex(curr, next));
    }

    if (clipped.length === 3) {
      emitTri(clipped[0]!, clipped[1]!, clipped[2]!);
    } else if (clipped.length === 4) {
      emitTri(clipped[0]!, clipped[1]!, clipped[2]!);
      emitTri(clipped[0]!, clipped[2]!, clipped[3]!);
    }
  }

  for (const entry of attrEntries) {
    output.setAttribute(entry.name, new THREE.Float32BufferAttribute(entry.values, entry.itemSize));
  }
  if (!output.getAttribute('normal') && output.getAttribute('position')?.count) {
    output.computeVertexNormals();
  }
  output.computeBoundingBox();
  output.computeBoundingSphere();
  return output;
}

/**
 * Non-destructive Y-plane guillotine:
 * clips every non-skinned mesh in `root` from its preserved original geometry,
 * removing all geometry below `cutY` in aligned space while keeping UVs and materials intact.
 */
export function clipSceneBelowY(
  root: THREE.Object3D,
  cutY: number,
  transform: SceneClipTransform = { offset: [0, 0, 0], rotationDeg: [0, 0, 0], scale: 1 },
): ScenePlaneClipReport {
  root.updateMatrixWorld(true);
  const wrapper = buildClipTransformMatrix(transform);
  const worldPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), -cutY);
  const meshToAligned = new THREE.Matrix4();
  const alignedToMesh = new THREE.Matrix4();
  const localPlane = new THREE.Plane();

  let before = 0;
  let after = 0;
  let clippedMeshes = 0;

  root.traverse((object) => {
    if (!(object instanceof THREE.Mesh)) return;
    const orig = getOrSaveOriginalGeometry(object);
    const origTris = countBufferGeometryTriangles(orig);
    before += origTris;
    if (object instanceof THREE.SkinnedMesh) {
      after += countBufferGeometryTriangles(object.geometry);
      return;
    }

    meshToAligned.multiplyMatrices(wrapper, object.matrixWorld);
    alignedToMesh.copy(meshToAligned).invert();
    localPlane.copy(worldPlane).applyMatrix4(alignedToMesh);

    const clipped = clipGeometryBelowPlane(orig, localPlane);
    if (object.geometry !== orig) object.geometry.dispose();
    object.geometry = clipped;
    const nextTris = countBufferGeometryTriangles(clipped);
    after += nextTris;
    if (nextTris < origTris) clippedMeshes++;
  });

  const yRange = computeAlignedSceneYRange(root, transform);
  return { before, after, clippedMeshes, yRange };
}

/** Restores original geometries preserved before `clipSceneBelowY` or mesh simplification. */
export function restoreUnclippedScene(root: THREE.Object3D): void {
  root.traverse((object) => {
    if (!(object instanceof THREE.Mesh)) return;
    const original = object.userData.khrOriginalGeometry as THREE.BufferGeometry | undefined;
    if (!original || object.geometry === original) return;
    object.geometry.dispose();
    object.geometry = original;
  });
}

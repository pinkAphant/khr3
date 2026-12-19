import * as THREE from 'three';
import type { Vector2Tuple, Vector3Tuple } from 'three';
import { latticeVertexKey, snapVertexVec3 } from './lattice.js';

/** three's own tuple types, read-only: CAD points are values, never mutated in place. */
export type Vec2 = Readonly<Vector2Tuple>;
export type Vec3 = Readonly<Vector3Tuple>;
/** A planar tri or quad face of a shell. */
export type ShellFace = readonly [Vec3, Vec3, Vec3] | readonly [Vec3, Vec3, Vec3, Vec3];

export function vertexKey(point: Vec3): string {
  return latticeVertexKey(point);
}

export function faceNormal(face: readonly Vec3[]): Vec3 | null {
  let x = 0;
  let y = 0;
  let z = 0;
  for (let index = 0; index < face.length; index += 1) {
    const a = face[index]!;
    const b = face[(index + 1) % face.length]!;
    x += (a[1] - b[1]) * (a[2] + b[2]);
    y += (a[2] - b[2]) * (a[0] + b[0]);
    z += (a[0] - b[0]) * (a[1] + b[1]);
  }
  const length = Math.hypot(x, y, z);
  return length < 1e-10 ? null : [x / length, y / length, z / length];
}

export function geometryFromTriangles(
  triangles: readonly (readonly [Vec3, Vec3, Vec3])[],
  snapToLattice = true,
): THREE.BufferGeometry {
  const positions: number[] = [];
  const normals: number[] = [];
  const ab = new THREE.Vector3();
  const ac = new THREE.Vector3();
  for (const triangle of triangles) {
    const a = snapToLattice ? snapVertexVec3(triangle[0]) : triangle[0];
    const b = snapToLattice ? snapVertexVec3(triangle[1]) : triangle[1];
    const c = snapToLattice ? snapVertexVec3(triangle[2]) : triangle[2];
    ab.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    ac.set(c[0] - a[0], c[1] - a[1], c[2] - a[2]);
    const normal = ab.cross(ac);
    if (normal.lengthSq() < 1e-18) continue;
    normal.normalize();
    positions.push(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2]);
    for (let vertex = 0; vertex < 3; vertex += 1) normals.push(normal.x, normal.y, normal.z);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

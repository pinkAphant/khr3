import type { Vector2Tuple, Vector3Tuple } from 'three';

/** three's own tuple types, read-only: CAD points are values, never mutated in place. */
export type Vec2 = Readonly<Vector2Tuple>;
export type Vec3 = Readonly<Vector3Tuple>;
/** A planar tri or quad face of a shell. */
export type ShellFace = readonly [Vec3, Vec3, Vec3] | readonly [Vec3, Vec3, Vec3, Vec3];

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

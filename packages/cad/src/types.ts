import type { KhrCombineMode, KhrImplicitShape, QuatTuple, Vec3Tuple } from "@khr3/core";
import type { BufferGeometry, Material } from "three";

export type Vec2 = [number, number];
export type Vec3 = Vec3Tuple;
export type Quat = QuatTuple;
export type ShellFace = [number, number, number];

export type FaceDir = "+x" | "-x" | "+y" | "-y" | "+z" | "-z";

export interface KhrCadColliderMaterial {
  friction?: number;
  staticFriction?: number;
  dynamicFriction?: number;
  restitution?: number;
  frictionCombine?: KhrCombineMode;
  restitutionCombine?: KhrCombineMode;
  collisionSystems?: string[];
  collideWithSystems?: string[];
  notCollideWithSystems?: string[];
}

export type KhrCadColliderShape =
  | KhrImplicitShape
  | { type: "convexHull"; vertices: Float32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "trimesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "convexMesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "convexDecomposition"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string };

export interface KhrCadColliderSpec extends KhrCadColliderMaterial {
  shape: KhrCadColliderShape;
  localPosition?: Vec3;
  localQuaternion?: Quat;
  density?: number;
}

export interface KhrCadSolidPayload {
  name?: string;
  geometry: BufferGeometry;
  material?: Material;
  colliders: KhrCadColliderSpec[];
  volume: number;
  centerOfMass: Vec3;
  mass?: number;
}

export function faceNormal(a: Vec3, b: Vec3, c: Vec3): Vec3 {
  const ux = b[0] - a[0],
    uy = b[1] - a[1],
    uz = b[2] - a[2];
  const vx = c[0] - a[0],
    vy = c[1] - a[1],
    vz = c[2] - a[2];
  const nx = uy * vz - uz * vy;
  const ny = uz * vx - ux * vz;
  const nz = ux * vy - uy * vx;
  const len = Math.hypot(nx, ny, nz);
  return len > 1e-12 ? [nx / len, ny / len, nz / len] : [0, 1, 0];
}

export function faceDirVector(dir: FaceDir): Vec3 {
  switch (dir) {
    case "+x":
      return [1, 0, 0];
    case "-x":
      return [-1, 0, 0];
    case "+y":
      return [0, 1, 0];
    case "-y":
      return [0, -1, 0];
    case "+z":
      return [0, 0, 1];
    case "-z":
      return [0, 0, -1];
  }
}

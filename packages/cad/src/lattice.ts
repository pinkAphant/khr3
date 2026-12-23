import * as THREE from "three";
import type { Vec2, Vec3 } from "./types.js";

export const DYADIC_MESH_STEPS_PER_M = 128; // 2^7
export const DYADIC_MESH_QUANTUM_M = 1 / DYADIC_MESH_STEPS_PER_M; // 0.0078125 m

export function snapToDyadicMeshGrid(meters: number): number {
  if (!Number.isFinite(meters)) return 0;
  return Math.round(meters * DYADIC_MESH_STEPS_PER_M) * DYADIC_MESH_QUANTUM_M;
}

/**
 * Shared macro assembly snap grid from `@khr3/core`:
 * `128` steps/m (`1/128 m = 7.8125 mm`), exact IEEE-754 dyadic rational (`2^-7`).
 * Used for shared hull station coordinates, modular part pivots, sockets, rudders, thrusters, and anchors.
 */
export const SHARED_GRID_STEPS_PER_M = DYADIC_MESH_STEPS_PER_M;
export const SHARED_GRID_QUANTUM_M = DYADIC_MESH_QUANTUM_M;

/**
 * Shared micro vertex sub-lattice (`8x` refinement of `@khr3/core` dyadic grid):
 * `1024` steps/m (`1/1024 m = 0.9765625 mm`), exact IEEE-754 `Float32` dyadic rational (`2^-10`).
 * Every `1/128 m` macro coordinate is an exact integer multiple (`8 * k`) on this vertex lattice,
 * guaranteeing bit-identical shared seam vertices across mating CAD pieces while preserving fine hardware bevels.
 */
export const VERTEX_LATTICE_STEPS_PER_M = DYADIC_MESH_STEPS_PER_M * 8;
export const VERTEX_LATTICE_QUANTUM_M = 1 / VERTEX_LATTICE_STEPS_PER_M;

export function snapMacroScalar(value: number): number {
  if (!Number.isFinite(value)) return 0;
  const snapped = snapToDyadicMeshGrid(value);
  return Object.is(snapped, -0) ? 0 : snapped;
}

export function snapMacroVec2(point: Vec2): Vec2 {
  return [snapMacroScalar(point[0]), snapMacroScalar(point[1])];
}

export function snapMacroVec3(point: Vec3): Vec3 {
  return [snapMacroScalar(point[0]), snapMacroScalar(point[1]), snapMacroScalar(point[2])];
}

export function snapVertexScalar(value: number): number {
  if (!Number.isFinite(value)) return 0;
  const snapped = Math.round(value * VERTEX_LATTICE_STEPS_PER_M) / VERTEX_LATTICE_STEPS_PER_M;
  return Object.is(snapped, -0) ? 0 : snapped;
}

export function snapVertexVec3(point: Vec3): Vec3 {
  return [snapVertexScalar(point[0]), snapVertexScalar(point[1]), snapVertexScalar(point[2])];
}

export function toVertexLatticeInts(point: Vec3): readonly [number, number, number] {
  return [
    Math.round(point[0] * VERTEX_LATTICE_STEPS_PER_M),
    Math.round(point[1] * VERTEX_LATTICE_STEPS_PER_M),
    Math.round(point[2] * VERTEX_LATTICE_STEPS_PER_M),
  ];
}

export function latticeVertexKey(point: Vec3): string {
  const [ix, iy, iz] = toVertexLatticeInts(point);
  return `${ix},${iy},${iz}`;
}

export function qMm(value: number): number {
  if (!Number.isFinite(value)) return 0;
  const s = Math.round(value * 1000) / 1000;
  return Object.is(s, -0) ? 0 : s;
}

export function snapVec3(x: number, y: number, z: number): [number, number, number] {
  return [qMm(x), qMm(y), qMm(z)];
}

/**
 * Snaps every vertex position in a `BufferGeometry` onto the exact IEEE-754 dyadic integer sub-lattice (`2^-10 m`).
 */
export function snapGeometryToLattice(geometry: THREE.BufferGeometry): THREE.BufferGeometry {
  const pos = geometry.getAttribute("position") as THREE.BufferAttribute | undefined;
  if (!pos) return geometry;
  for (let i = 0; i < pos.count; i += 1) {
    pos.setXYZ(
      i,
      snapVertexScalar(pos.getX(i)),
      snapVertexScalar(pos.getY(i)),
      snapVertexScalar(pos.getZ(i)),
    );
  }
  pos.needsUpdate = true;
  return geometry;
}

export const DYADIC_ZONE_STEPS_PER_M = 32;
export const DYADIC_ZONE_QUANTUM_M = 1 / DYADIC_ZONE_STEPS_PER_M;

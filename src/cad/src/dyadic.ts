/** Exact IEEE-754 dyadic grid helpers shared by every CAD kernel consumer. */
export const DYADIC_MESH_STEPS_PER_M = 128; // 2^7
export const DYADIC_MESH_QUANTUM_M = 1 / DYADIC_MESH_STEPS_PER_M; // 0.0078125 m
export const DYADIC_ZONE_STEPS_PER_M = 32; // 2^5
export const DYADIC_ZONE_QUANTUM_M = 1 / DYADIC_ZONE_STEPS_PER_M; // 0.03125 m

export function snapToDyadicMeshGrid(meters: number): number {
    return Math.round(meters * DYADIC_MESH_STEPS_PER_M) * DYADIC_MESH_QUANTUM_M;
}

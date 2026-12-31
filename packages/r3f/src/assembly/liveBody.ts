/** `RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES` (144) — merges duplicate vertices and suppresses internal seam ghost normals. */
export const KHR_TRIMESH_FLAGS = 144;

export function isLiveRapierBody(
    world: { getRigidBody(handle: number): unknown },
    rb: { readonly handle: number } | null | undefined,
): boolean {
    if (!rb) return false;
    return world.getRigidBody(rb.handle) === rb;
}

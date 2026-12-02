/** dt integrated by one manual Rapier step. Zero means this frame does not step. */
export function resolvePhysicsStep(paused: boolean, delta: number, timeScale: number, maxDelta: number): number {
    if (paused)
        return 0;
    if (!Number.isFinite(delta) || delta <= 0)
        return 0;
    if (!Number.isFinite(timeScale) || timeScale <= 0)
        return 0;
    if (!Number.isFinite(maxDelta) || maxDelta <= 0)
        return 0;
    return Math.min(delta, maxDelta) * timeScale;
}

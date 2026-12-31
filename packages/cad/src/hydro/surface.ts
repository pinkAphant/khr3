/**
 * What a floating body sees of the water: a plane through the surface under it, and how fast the water moves there.
 *
 * A body is split into cells, and every cell asks the surface once per step. The answer is the tangent plane of the
 * water at that cell, so a curved or moving surface is followed cell by cell. Planar oceans, bounded lakes, rivers with
 * a current and water shells around a planet all fit behind the same one-method interface.
 */
import type { Vec3Like } from "./math.js";
import { WaveSample, type WaveField } from "./waves.js";

/** The water around a point. Reuse one instance to avoid allocation. */
export class WaterSurfaceSample {
    /** Unit normal of the local waterplane, pointing out of the water. */
    nx = 0;
    ny = 1;
    nz = 0;
    /** The waterplane is n·x = offset: points with n·x < offset are under water. */
    offset = 0;
    /** Velocity of the water at the sampled point (orbital motion at the surface plus any current). */
    vx = 0;
    vy = 0;
    vz = 0;
}

export interface WaterSurface {
    /**
     * Fills `out` with the water around the world point (x, y, z) at time `t`, and returns true. Returns false, leaving
     * `out` untouched, when there is no water there (outside a bounded lake). `y` lets a surface attenuate the water
     * velocity with depth; the plane itself does not depend on it.
     */
    sample(x: number, y: number, z: number, t: number, out: WaterSurfaceSample): boolean;
}

/** An axis-aligned footprint in world x and z. */
export interface WaterBounds {
    minX: number;
    maxX: number;
    minZ: number;
    maxZ: number;
}

/** A constant velocity, or a function that writes the current at a point and time into `out`. */
export type WaterCurrent = Vec3Like | ((x: number, y: number, z: number, t: number, out: Vec3Like) => void);

type CurrentFn = (x: number, y: number, z: number, t: number, out: Vec3Like) => void;

function checkBounds(bounds: WaterBounds | undefined): void {
    if (!bounds) return;
    for (const key of ["minX", "maxX", "minZ", "maxZ"] as const) {
        if (!Number.isFinite(bounds[key])) throw new RangeError(`bounds.${key} must be finite, got ${bounds[key]}`);
    }
    if (!(bounds.minX < bounds.maxX) || !(bounds.minZ < bounds.maxZ)) {
        throw new RangeError("bounds must have minX < maxX and minZ < maxZ");
    }
}

function inside(bounds: WaterBounds | undefined, x: number, z: number): boolean {
    return !bounds || (x >= bounds.minX && x <= bounds.maxX && z >= bounds.minZ && z <= bounds.maxZ);
}

function currentFn(current: WaterCurrent | undefined): CurrentFn | null {
    if (current === undefined) return null;
    if (typeof current === "function") return current;
    const { x, y, z } = current;
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
        throw new RangeError(`current must be finite, got (${x}, ${y}, ${z})`);
    }
    return (_x, _y, _z, _t, out) => {
        out.x = x;
        out.y = y;
        out.z = z;
    };
}

/** Writes the current (or rest) into out.v, adding `ax, ay, az` of orbital motion. */
function writeVelocity(
    current: CurrentFn | null,
    tmp: Vec3Like,
    x: number,
    y: number,
    z: number,
    t: number,
    ax: number,
    ay: number,
    az: number,
    out: WaterSurfaceSample,
): void {
    if (current) {
        tmp.x = 0;
        tmp.y = 0;
        tmp.z = 0;
        current(x, y, z, t, tmp);
        ax += tmp.x;
        ay += tmp.y;
        az += tmp.z;
        if (!Number.isFinite(ax) || !Number.isFinite(ay) || !Number.isFinite(az)) {
            throw new RangeError(`the water current returned a non-finite velocity at (${x}, ${y}, ${z}), t = ${t}`);
        }
    }
    out.vx = ax;
    out.vy = ay;
    out.vz = az;
}

export interface FlatSurfaceOptions {
    /** World height of the still water. Default 0. */
    level?: number;
    bounds?: WaterBounds;
    current?: WaterCurrent;
}

/** Still water: the plane y = level. */
export function createFlatSurface(options: FlatSurfaceOptions = {}): WaterSurface {
    const level = options.level ?? 0;
    if (!Number.isFinite(level)) throw new RangeError(`level must be finite, got ${level}`);
    checkBounds(options.bounds);
    const bounds = options.bounds;
    const current = currentFn(options.current);
    const tmp: Vec3Like = { x: 0, y: 0, z: 0 };
    return {
        sample(x, y, z, t, out) {
            if (!inside(bounds, x, z)) return false;
            out.nx = 0;
            out.ny = 1;
            out.nz = 0;
            out.offset = level;
            writeVelocity(current, tmp, x, y, z, t, 0, 0, 0, out);
            return true;
        },
    };
}

export interface WaveSurfaceOptions {
    bounds?: WaterBounds;
    /** A current carrying the whole wave field, added to the orbital velocity of the waves. */
    current?: WaterCurrent;
}

/** A Gerstner wave field: the plane through the surface point above (x, z), with the field's exact normal. */
export function createWaveSurface(field: WaveField, options: WaveSurfaceOptions = {}): WaterSurface {
    checkBounds(options.bounds);
    const bounds = options.bounds;
    const current = currentFn(options.current);
    const tmp: Vec3Like = { x: 0, y: 0, z: 0 };
    const ws = new WaveSample();
    return {
        sample(x, y, z, t, out) {
            if (!inside(bounds, x, z)) return false;
            field.sample(x, z, t, ws, y);
            out.nx = ws.nx;
            out.ny = ws.ny;
            out.nz = ws.nz;
            out.offset = ws.nx * x + ws.ny * ws.height + ws.nz * z;
            writeVelocity(current, tmp, x, y, z, t, ws.vx, ws.vy, ws.vz, out);
            return true;
        },
    };
}

export interface SphereSurfaceOptions {
    /** Center of the planet. */
    center: Vec3Like;
    /** Radius of the water surface; the water fills the ball of this radius around the center. */
    radius: number;
    current?: WaterCurrent;
}

/**
 * A spherical water shell, the equipotential of a point-mass gravity field: at a point P the plane is tangent to the
 * shell below P, with its normal along P - center. At the exact center the normal is +y.
 */
export function createSphereSurface(options: SphereSurfaceOptions): WaterSurface {
    const { center, radius } = options;
    if (!Number.isFinite(center.x) || !Number.isFinite(center.y) || !Number.isFinite(center.z)) {
        throw new RangeError(`center must be finite, got (${center.x}, ${center.y}, ${center.z})`);
    }
    if (!(radius > 0) || !Number.isFinite(radius)) throw new RangeError(`radius must be a positive finite number, got ${radius}`);
    const current = currentFn(options.current);
    const tmp: Vec3Like = { x: 0, y: 0, z: 0 };
    const cx = center.x;
    const cy = center.y;
    const cz = center.z;
    return {
        sample(x, y, z, t, out) {
            const dx = x - cx;
            const dy = y - cy;
            const dz = z - cz;
            const len = Math.hypot(dx, dy, dz);
            if (len > 1e-12 * radius) {
                out.nx = dx / len;
                out.ny = dy / len;
                out.nz = dz / len;
            } else {
                out.nx = 0;
                out.ny = 1;
                out.nz = 0;
            }
            out.offset = out.nx * cx + out.ny * cy + out.nz * cz + radius;
            writeVelocity(current, tmp, x, y, z, t, 0, 0, 0, out);
            return true;
        },
    };
}

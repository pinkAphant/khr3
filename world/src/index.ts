import { clamp, lerp } from "math";
import { fbm, perlin2d } from "math/noise";

export interface Grid {
    columns: number;
    rows: number;
    originX: number;
    originZ: number;
    spacing: number;
}

export interface Heightfield extends Grid {
    /** Mutable, row-major. Index = row * columns + column. */
    heights: Float32Array;
}

export function makeTerrain(seed: number, options: Grid & { amplitude?: number; wavelength?: number }): Heightfield {
    const { columns, rows, originX, originZ, spacing, amplitude = 10, wavelength = 64 } = options;
    if (![columns, rows].every(n => Number.isSafeInteger(n) && n >= 2)
        || ![seed, originX, originZ, spacing, amplitude, wavelength].every(Number.isFinite)
        || spacing <= 0 || wavelength <= 0) throw new RangeError("Invalid terrain parameters");
    const generator = perlin2d.create(seed);
    const heights = new Float32Array(columns * rows);
    for (let j = 0; j < rows; j++) {
        const z = (originZ + j * spacing) / wavelength;
        for (let i = 0; i < columns; i++) {
            const x = (originX + i * spacing) / wavelength;
            heights[j * columns + i] = amplitude * fbm(f => perlin2d.sample(generator, x * f, z * f), 4, 2, 0.5);
        }
    }
    return { columns, rows, originX, originZ, spacing, heights };
}

/** Bilinear sample of the current heights in world coordinates. */
export function height(map: Heightfield, x: number, z: number): number {
    const { columns, rows, heights, spacing, originX, originZ } = map;
    const maxX = originX + (columns - 1) * spacing, maxZ = originZ + (rows - 1) * spacing;
    if (!(x >= originX && z >= originZ && x <= maxX && z <= maxZ)) throw new RangeError("Outside heightfield");
    const u = x === maxX ? columns - 1 : (x - originX) / spacing;
    const v = z === maxZ ? rows - 1 : (z - originZ) / spacing;
    const col = clamp(Math.floor(u), 0, columns - 2), row = clamp(Math.floor(v), 0, rows - 2);
    const i = row * columns + col, t = u - col;
    return lerp(lerp(heights[i], heights[i + 1], t),
        lerp(heights[i + columns], heights[i + columns + 1], t), v - row);
}

export function sampleRapierHeightfield({ heights, columns, rows }: Heightfield): Float32Array {
    const result = new Float32Array(columns * rows);
    for (let j = 0; j < rows; j++)
        for (let i = 0; i < columns; i++) result[i * rows + j] = heights[j * columns + i];
    return result;
}

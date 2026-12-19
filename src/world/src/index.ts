import { terrainSurface, validDimensions } from "./surface.js";
import { createPerlin2d, fbm } from "./math.js";
export { terrainSurface, terrainNormal, terrainMesh, canPlaceOnTerrain, type TerrainConstraints } from "./surface.js";
export * from "./types.js";
export * from "./topologies/noise.js";
export * from "./topologies/island.js";
export * from "./topologies/highway.js";
export * from "./topologies/racetrack.js";
export * from "./topologies/c12.js";
export * from "./geologySplines.js";
export * from "./roadNetwork.js";
export * from "./spatialGrid.js";
export * from "./spatialIndex.js";
export * from "./c12Basis.js";
export * from "./terrainField.js";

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
    if (!validDimensions(columns, rows)
        || ![seed, originX, originZ, spacing, amplitude, wavelength].every(Number.isFinite)
        || spacing <= 0 || wavelength <= 0) throw new RangeError("Invalid terrain parameters");
    const sampleNoise = createPerlin2d(seed);
    const heights = new Float32Array(columns * rows);
    for (let j = 0; j < rows; j++) {
        const z = (originZ + j * spacing) / wavelength;
        for (let i = 0; i < columns; i++) {
            const x = (originX + i * spacing) / wavelength;
            heights[j * columns + i] = amplitude * fbm(f => sampleNoise(x * f, z * f), 4, 2, 0.5);
        }
    }
    if (!heights.every(Number.isFinite)) throw new RangeError("Terrain exceeds Float32 range");
    return { columns, rows, originX, originZ, spacing, heights };
}

/** Vertical intersection with the same triangle used by Rapier. */
export function height(map: Heightfield, x: number, z: number): number {
    return terrainSurface(map, x, z).height;
}

export function sampleRapierHeightfield({ heights, columns, rows }: Heightfield): Float32Array {
    if (!validDimensions(columns, rows) || heights.length !== columns * rows || !heights.every(Number.isFinite))
        throw new RangeError("Invalid terrain elevations");
    const result = new Float32Array(columns * rows);
    for (let j = 0; j < rows; j++)
        for (let i = 0; i < columns; i++) result[i * rows + j] = heights[j * columns + i];
    return result;
}

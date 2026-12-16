import { fade } from "math";
import { mulberry32 as generator } from "math/random";
/**
 * Deterministic randomness. Same seed, same world, on every machine (pure 32-bit integer math).
 */

export type Rng = () => number;

/** mulberry32: a fast 32-bit PRNG returning floats in [0, 1). */
export function mulberry32(seed: number): Rng {
  const state = generator.create(seed);
  return () => generator.sample(state);
}

/** Hash a string seed ("rust-island-7") into a 32-bit integer seed. */
export function seedFrom(text: string | number): number {
  if (typeof text === "number") return text >>> 0;
  let h = 2166136261;
  for (let i = 0; i < text.length; i++) h = Math.imul(h ^ text.charCodeAt(i), 16777619);
  return h >>> 0;
}

/** Derive an independent child seed so subsystems (roads, lots, towns) never share a stream. */
export function childSeed(seed: number, salt: string): number {
  return seedFrom(`${seed >>> 0}:${salt}`);
}

function hash2(seed: number, x: number, z: number): number {
  let h = Math.imul(x | 0, 374761393) ^ Math.imul(z | 0, 668265263) ^ Math.imul(seed | 0, 2147483647);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

/** Smooth value noise in [-1, 1], C2 continuous. */
export function valueNoise2(seed: number, x: number, z: number): number {
  const x0 = Math.floor(x), z0 = Math.floor(z);
  const fx = fade(x - x0), fz = fade(z - z0);
  const a = hash2(seed, x0, z0), b = hash2(seed, x0 + 1, z0);
  const c = hash2(seed, x0, z0 + 1), d = hash2(seed, x0 + 1, z0 + 1);
  const top = a + (b - a) * fx, bot = c + (d - c) * fx;
  return (top + (bot - top) * fz) * 2 - 1;
}

export interface FbmOptions {
  /** Feature size of the first octave in metres. */
  wavelength: number;
  octaves: number;
  /** Amplitude multiplier per octave. */
  gain: number;
  /** Frequency multiplier per octave. */
  lacunarity: number;
}

/** Fractal value noise, normalised to roughly [-1, 1]. */
export function fbm2(seed: number, x: number, z: number, o: FbmOptions): number {
  let amp = 1, freq = 1 / o.wavelength, sum = 0, norm = 0;
  for (let i = 0; i < o.octaves; i++) {
    sum += amp * valueNoise2(seed + i * 1013, x * freq, z * freq);
    norm += amp;
    amp *= o.gain;
    freq *= o.lacunarity;
  }
  return sum / norm;
}

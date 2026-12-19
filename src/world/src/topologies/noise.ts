import { childSeed } from "@khr3/roads";

export function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = (x - edge0) / (edge1 - edge0);
  const c = t < 0 ? 0 : t > 1 ? 1 : t;
  return c * c * (3 - 2 * c);
}

/** Fast C1 approximation to `x^1.35` on `x in [0, 1.5]` avoiding slow libm `Math.pow`. */
export function fastPow135(x: number): number {
  if (x <= 0) return 0;
  return x * Math.sqrt(Math.sqrt(x)) * (0.94 + 0.06 * x);
}

/* ── Fast C2 Quintic Gradient Noise + Analytical Derivatives ────────────── */
const GRAD_X = new Float64Array(32);
const GRAD_Z = new Float64Array(32);
for (let i = 0; i < 32; i++) {
  const a = (i / 32) * Math.PI * 2;
  GRAD_X[i] = Math.cos(a);
  GRAD_Z[i] = Math.sin(a);
}

function hashGrid(seed: number, ix: number, iz: number): number {
  let h = (seed ^ Math.imul(ix, 374761393) ^ Math.imul(iz, 668265263)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return (h ^ (h >>> 16)) & 31;
}

/** Fast value-only 2D Quintic C2 gradient noise (skips derivative math when unneeded). */
export function gradVal2D(seed: number, x: number, z: number): number {
  const ix = Math.floor(x) | 0;
  const iz = Math.floor(z) | 0;
  const fx = x - ix;
  const fz = z - iz;

  const ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10);
  const uz = fz * fz * fz * (fz * (fz * 6 - 15) + 10);

  const g00 = hashGrid(seed, ix, iz);
  const g10 = hashGrid(seed, ix + 1, iz);
  const g01 = hashGrid(seed, ix, iz + 1);
  const g11 = hashGrid(seed, ix + 1, iz + 1);

  const va = GRAD_X[g00]! * fx + GRAD_Z[g00]! * fz;
  const vb = GRAD_X[g10]! * (fx - 1) + GRAD_Z[g10]! * fz;
  const vc = GRAD_X[g01]! * fx + GRAD_Z[g01]! * (fz - 1);
  const vd = GRAD_X[g11]! * (fx - 1) + GRAD_Z[g11]! * (fz - 1);

  const k1 = vb - va;
  const k2 = vc - va;
  const k4 = va - vb - vc + vd;
  return (va + k1 * ux + k2 * uz + k4 * ux * uz) * 1.4142;
}

export interface GradSample {
  v: number;
  dx: number;
  dz: number;
}

const _gScratch: GradSample = { v: 0, dx: 0, dz: 0 };

/**
 * Evaluates 2D Quintic Hermite (C2 continuous) gradient noise in [-1, 1]
 * together with exact analytical partial derivatives (dv/dx, dv/dz).
 */
export function gradNoise2D(
  seed: number,
  x: number,
  z: number,
  out: GradSample = _gScratch,
): GradSample {
  const ix = Math.floor(x) | 0;
  const iz = Math.floor(z) | 0;
  const fx = x - ix;
  const fz = z - iz;

  const ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10);
  const uz = fz * fz * fz * (fz * (fz * 6 - 15) + 10);
  const dux = 30 * fx * fx * (fx * (fx - 2) + 1);
  const duz = 30 * fz * fz * (fz * (fz - 2) + 1);

  const g00 = hashGrid(seed, ix, iz);
  const g10 = hashGrid(seed, ix + 1, iz);
  const g01 = hashGrid(seed, ix, iz + 1);
  const g11 = hashGrid(seed, ix + 1, iz + 1);

  const gx00 = GRAD_X[g00]!, gz00 = GRAD_Z[g00]!;
  const gx10 = GRAD_X[g10]!, gz10 = GRAD_Z[g10]!;
  const gx01 = GRAD_X[g01]!, gz01 = GRAD_Z[g01]!;
  const gx11 = GRAD_X[g11]!, gz11 = GRAD_Z[g11]!;

  const va = gx00 * fx + gz00 * fz;
  const vb = gx10 * (fx - 1) + gz10 * fz;
  const vc = gx01 * fx + gz01 * (fz - 1);
  const vd = gx11 * (fx - 1) + gz11 * (fz - 1);

  const k1 = vb - va;
  const k2 = vc - va;
  const k4 = va - vb - vc + vd;

  const igx =
    gx00 + (gx10 - gx00) * ux + (gx01 - gx00) * uz + (gx00 - gx10 - gx01 + gx11) * ux * uz;
  const igz =
    gz00 + (gz10 - gz00) * ux + (gz01 - gz00) * uz + (gz00 - gz10 - gz01 + gz11) * ux * uz;

  out.v = (va + k1 * ux + k2 * uz + k4 * ux * uz) * 1.4142;
  out.dx = (igx + dux * (k1 + k4 * uz)) * 1.4142;
  out.dz = (igz + duz * (k2 + k4 * ux)) * 1.4142;
  return out;
}

/** Rotated-octave C2 fBM using fast value-only Quintic evaluator. */
export function fbmC2(seed: number, x: number, z: number, octaves = 4, gain = 0.5): number {
  let sum = 0;
  let norm = 0;
  let amp = 1;
  let px = x;
  let pz = z;
  for (let i = 0; i < octaves; i++) {
    sum += gradVal2D((seed + i * 1319) | 0, px, pz) * amp;
    norm += amp;
    amp *= gain;
    const rx = (0.8 * px - 0.6 * pz) * 2.02;
    const rz = (0.6 * px + 0.8 * pz) * 2.02;
    px = rx;
    pz = rz;
  }
  return sum / (norm || 1);
}

/**
 * Inigo Quilez Analytical-Derivative Pseudo-Erosion + Ridged Multifractal Mountain Evaluator.
 */
export function erodedAlpineMassif(
  seed: number,
  x: number,
  z: number,
  wavelength: number,
  octaves = 6,
): number {
  let sum = 0;
  let norm = 0;
  let amp = 1.0;
  let dxAcc = 0;
  let dzAcc = 0;
  const invWl = 1 / wavelength;
  let px = x * invWl;
  let pz = z * invWl;
  let m00 = 1, m01 = 0, m10 = 0, m11 = 1;

  for (let i = 0; i < octaves; i++) {
    const g = gradNoise2D((seed + i * 1997) | 0, px, pz, _gScratch);
    const wx = m00 * g.dx + m10 * g.dz;
    const wz = m01 * g.dx + m11 * g.dz;
    const wAmp = 0.45 + 0.55 * amp;
    dxAcc += wx * wAmp;
    dzAcc += wz * wAmp;

    const gradMag2 = dxAcc * dxAcc + dzAcc * dzAcc;
    const erosion = i === 0 ? 1.0 : 1.0 / (1.0 + 0.34 * gradMag2);

    const ridge = 1.0 - Math.sqrt(g.v * g.v + 0.01);
    const sculpted =
      (ridge * (0.62 + 0.38 * ridge) * 0.76 + (g.v * 0.5 + 0.5) * 0.24) * erosion;

    sum += sculpted * amp;
    norm += amp;
    amp *= 0.52;

    const rx = (0.8 * px - 0.6 * pz) * 2.04;
    const rz = (0.6 * px + 0.8 * pz) * 2.04;
    px = rx;
    pz = rz;

    const nm00 = 0.8 * m00 - 0.6 * m10;
    const nm01 = 0.8 * m01 - 0.6 * m11;
    const nm10 = 0.6 * m00 + 0.8 * m10;
    const nm11 = 0.6 * m01 + 0.8 * m11;
    m00 = nm00;
    m01 = nm01;
    m10 = nm10;
    m11 = nm11;
  }

  return sum / (norm || 1);
}

/** Rotated C2 Ridged Multifractal in [0, 1] (zero lattice creases). */
export function sharpRidged2(
  seed: number,
  x: number,
  z: number,
  wavelength: number,
  octaves = 4,
): number {
  let sum = 0;
  let norm = 0;
  let amp = 1;
  let weight = 1;
  let px = x / wavelength;
  let pz = z / wavelength;
  for (let i = 0; i < octaves; i++) {
    const v = gradVal2D((seed + i * 1013) | 0, px, pz);
    const n = 1 - Math.sqrt(v * v + 0.008);
    const crisp = n * n * weight;
    weight = crisp * 1.8;
    if (weight > 1) weight = 1;
    else if (weight < 0.18) weight = 0.18;
    sum += crisp * amp;
    norm += amp;
    amp *= 0.5;
    const rx = (0.8 * px - 0.6 * pz) * 2.05;
    const rz = (0.6 * px + 0.8 * pz) * 2.05;
    px = rx;
    pz = rz;
  }
  return sum / (norm || 1);
}

/** Precomputed child seeds per `seedInt` so inner vertex loops perform ZERO string hashing. */
export interface SeedBank {
  seedInt: number;
  sCont: number;
  sRidge: number;
  sDetail: number;
}

const _seedBankCache = new Map<number, SeedBank>();

export function getSeedBank(seedInt: number): SeedBank {
  let bank = _seedBankCache.get(seedInt);
  if (!bank) {
    if (_seedBankCache.size > 64) _seedBankCache.clear();
    bank = {
      seedInt,
      sCont: childSeed(seedInt, "continent"),
      sRidge: childSeed(seedInt, "ridge"),
      sDetail: childSeed(seedInt, "detail"),
    };
    _seedBankCache.set(seedInt, bank);
  }
  return bank;
}

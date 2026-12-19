import {
  evaluateTectonicMassifRelief,
  getIslandAlpineRiver,
  getIslandTectonicMassif,
} from "../geologySplines.js";
import { erodedAlpineMassif, fastPow135, fbmC2, smoothstep, type SeedBank } from "./noise.js";

export const ISLAND_DIAMETER = 4500;
export const ISLAND_CHUNK_SIZE = 1400;
export const ISLAND_CHUNK_SEGMENTS = 96;
export const LAKE_WATER_LEVEL = 76.0;
export const OASIS_WATER_LEVEL = 16.5;

export type IslandFocusId =
  | "overview"
  | "ring"
  | "mountain"
  | "snow"
  | "lake"
  | "desert"
  | "oasis";

export const ISLAND_CAMERA_PRESETS: Record<
  IslandFocusId,
  { label: string; pos: [number, number, number]; target: [number, number, number] }
> = {
  overview: {
    label: "Overview",
    pos: [2380, 1420, 2860],
    target: [-60, 125, -80],
  },
  ring: {
    label: "Ring Road",
    pos: [1655, 68, -485],
    target: [1565, 14, -235],
  },
  mountain: {
    label: "Mountain",
    pos: [640, 580, 480],
    target: [-340, 340, -690],
  },
  snow: {
    label: "Snow Peak",
    pos: [-1120, 740, -1480],
    target: [-320, 430, -690],
  },
  lake: {
    label: "Lake",
    pos: [-1560, 295, 980],
    target: [-860, 82, 330],
  },
  desert: {
    label: "Desert",
    pos: [1685, 178, 1195],
    target: [890, 25, 515],
  },
  oasis: {
    label: "Oasis",
    pos: [1220, 155, 860],
    target: [920, 17, 540],
  },
};

const COVE_DIR_X = Math.cos(1.42);
const COVE_DIR_Z = Math.sin(1.42);
const COS_05 = Math.cos(0.5);
const SIN_05 = Math.sin(0.5);
const COS_08 = Math.cos(0.8);
const SIN_08 = Math.sin(0.8);
const COS_07 = Math.cos(0.7);
const SIN_07 = Math.sin(0.7);
const COS_12 = Math.cos(1.2);
const SIN_12 = Math.sin(1.2);

export interface IslandEvalOut {
  h: number;
  desert: number;
  oasis: number;
  lake: number;
  snow: number;
}

/**
 * Trig-free, bank-cached geological evaluator for the 4,500m Island:
 * - Zero `childSeed` string hashing per vertex
 * - Zero `atan2` / `cos` / `sin` per vertex (uses unit-vector Chebyshev polynomials)
 * - Spatial early-outs on offshore ocean, foothills, mountain massif, desert erg, lake, and oasis.
 */
export function evaluateIslandGeologyFast(
  bank: SeedBank,
  x: number,
  z: number,
  out: IslandEvalOut,
): IslandEvalOut {
  const { sCont, sRidge, sDetail } = bank;

  const r2 = x * x + z * z;
  const r = Math.sqrt(r2);
  const invR = r > 1e-6 ? 1 / r : 0;
  const ux = r > 1e-6 ? x * invR : 1;
  const uz = r > 1e-6 ? z * invR : 0;

  if (r > 3350) {
    const seaBedRipples = fbmC2(sDetail, x * 0.004, z * 0.004, 2) * 1.4;
    out.h = -44.85 + seaBedRipples;
    out.desert = 0;
    out.oasis = 0;
    out.lake = 0;
    out.snow = 0;
    return out;
  }

  const coastMacro = fbmC2(sCont, x * 0.00062 + 2.4, z * 0.00062 - 1.9, 4, 0.52) * 255.0;
  const coastBays = fbmC2(sCont + 97, ux * 2.1, uz * 2.1, 3, 0.5) * 145.0;

  const coveCos = ux * COVE_DIR_X + uz * COVE_DIR_Z;
  let seCoveIndent = 0;
  if (coveCos > 0.82) {
    const angleDiff2 = 2.0 * (1.0 - coveCos);
    seCoveIndent = Math.exp(-angleDiff2 / 0.045) * 290.0;
  }

  const coastR = 2235.0 + coastMacro + coastBays - seCoveIndent;
  const distInland = coastR - r;

  if (distInland <= 0) {
    const offDist = -distInland;
    const lagoonShelf = smoothstep(0, 180, offDist) * 8.5;
    const abyssDrop = smoothstep(110, 680, offDist) * 36.0;
    const seaBedRipples = fbmC2(sDetail, x * 0.004, z * 0.004, 3) * 1.4;
    out.h = -0.35 - lagoonShelf - abyssDrop + seaBedRipples;
    out.desert = 0;
    out.oasis = 0;
    out.lake = 0;
    out.snow = 0;
    return out;
  }

  const beachEase = smoothstep(0, 145, distInland);
  const inlandEase = smoothstep(95, 720, distInland);
  const valleyCarve = fbmC2(sDetail + 59, x * 0.0016, z * 0.0016, 2, 0.48);

  let inlandRelief = 0;
  if (inlandEase > 0) {
    const rollingHills = fbmC2(sCont + 307, x * 0.0008, z * 0.0008, 3, 0.48) * 14.5;
    const foothillRidges = erodedAlpineMassif(sRidge + 503, x - 210, z + 140, 540, 3);
    inlandRelief = inlandEase * (18.5 + rollingHills + fastPow135(foothillRidges) * 56.0);
  }

  let h =
    0.4 +
    distInland * 0.014 * (1.0 - inlandEase * 0.55) +
    beachEase * 11.2 +
    inlandRelief +
    beachEase * valleyCarve * 4.2;

  if (distInland > 32) {
    const massif = getIslandTectonicMassif(bank.seedInt);
    if (x >= massif.minX && x <= massif.maxX && z >= massif.minZ && z <= massif.maxZ) {
      const mtnCoast = smoothstep(32, 340, distInland);
      const eroded = erodedAlpineMassif(sRidge, x + 420, z - 280, 520, 5);
      const strataDetail = fbmC2(sDetail + 313, x * 0.0055, z * 0.0055, 2);
      const areteRelief = evaluateTectonicMassifRelief(massif, x, z, eroded, strataDetail);
      if (areteRelief > 0) {
        h += areteRelief * mtnCoast;
      }
    }
  }

  let desertMask = 0;
  const dxDes0 = (x - 980.0) * (1 / 1480.0);
  const dzDes0 = (z - 640.0) * (1 / 1340.0);
  const rawDesertR2 = dxDes0 * dxDes0 + dzDes0 * dzDes0;
  if (rawDesertR2 < 2.45 && h < 285.0) {
    const desertWarp1 = fbmC2(sCont + 419, x * 0.00095, z * 0.00095, 3) * 0.30;
    const desertWarp2 = fbmC2(sDetail + 461, x * 0.0024, z * 0.0024, 2) * 0.10;
    const dDesert = Math.sqrt(rawDesertR2) + desertWarp1 + desertWarp2;
    const desertHeightBlend =
      (1.0 - smoothstep(0.56, 1.08, dDesert)) *
      smoothstep(0, 90, distInland) *
      (1.0 - smoothstep(145.0, 275.0, h));

    desertMask =
      (1.0 - smoothstep(0.76, 0.94, dDesert)) *
      smoothstep(8, 55, distInland) *
      (1.0 - smoothstep(155.0, 215.0, h));

    if (desertHeightBlend > 0.001) {
      const broadSwell = fbmC2(sCont + 787, x * 0.0015, z * 0.0015, 2, 0.45) * 1.55;
      const windSheet =
        fbmC2(
          sDetail + 811,
          (x * 0.82 + z * 0.57) * 0.0031,
          (-x * 0.57 + z * 0.82) * 0.0021,
          2,
          0.4,
        ) * 0.48;
      const coastPlainTaper = smoothstep(6, 155, distInland);
      const playaTarget = 3.0 + coastPlainTaper * (22.8 + broadSwell + windSheet);
      h = h + (playaTarget - h) * (desertHeightBlend * 0.95);
    }
  }

  let oasisMask = 0;
  const dxO = (x - 920.0) * (1 / 170.0);
  const dzO = (z - 540.0) * (1 / 150.0);
  const rawROasis2 = dxO * dxO + dzO * dzO;
  if (rawROasis2 < 2.25 * 2.25) {
    const rawROasis = Math.sqrt(rawROasis2);
    const invRO = rawROasis > 1e-6 ? 1 / rawROasis : 0;
    const cx = rawROasis > 1e-6 ? dxO * invRO : 1;
    const sz = rawROasis > 1e-6 ? dzO * invRO : 0;
    const cos2 = cx * cx - sz * sz;
    const sin2 = 2 * cx * sz;
    const cos3 = cx * (cx * cx - 3 * sz * sz);
    const sin3 = sz * (3 * cx * cx - sz * sz);
    const oasisLobe =
      0.06 * (cos2 * COS_05 - sin2 * SIN_05) + 0.035 * (sin3 * COS_08 - cos3 * SIN_08);
    const oasisWarp = fbmC2(sDetail + 911, x * 0.0046, z * 0.0046, 2) * 0.08 + oasisLobe;
    const rOasis = rawROasis + oasisWarp;

    if (rOasis < 1.95) {
      const rimTarget = Math.max(h, 25.4 + fbmC2(sDetail + 947, x * 0.005, z * 0.005, 2) * 0.85);
      const rimSupport = smoothstep(1.95, 1.18, rOasis);
      h = h + (rimTarget - h) * rimSupport;

      if (rOasis < 1.06) {
        const shoreBlend = smoothstep(1.06, 0.80, rOasis);
        const bowlNorm = Math.min(1, rOasis / 0.88);
        const springBed =
          15.8 -
          8.8 * Math.pow(Math.max(0, 1.0 - bowlNorm * bowlNorm), 0.76) +
          fbmC2(sDetail + 977, x * 0.014, z * 0.014, 2) * 0.35;
        h = h + (springBed - h) * shoreBlend;
      }

      oasisMask = (1.0 - smoothstep(0.96, 1.14, rOasis)) * smoothstep(0.52, 0.76, rOasis + 0.22);
    }
  }

  let lakeMask = 0;
  const dxL = (x + 880.0) * (1 / 470.0);
  const dzL = (z - 360.0) * (1 / 390.0);
  const rawRLake2 = dxL * dxL + dzL * dzL;
  if (rawRLake2 < 2.25 * 2.25) {
    const rawRLake = Math.sqrt(rawRLake2);
    const invRL = rawRLake > 1e-6 ? 1 / rawRLake : 0;
    const cx = rawRLake > 1e-6 ? dxL * invRL : 1;
    const sz = rawRLake > 1e-6 ? dzL * invRL : 0;
    const cos2 = cx * cx - sz * sz;
    const sin2 = 2 * cx * sz;
    const cos3 = cx * (cx * cx - 3 * sz * sz);
    const sin3 = sz * (3 * cx * cx - sz * sz);
    const bayMod =
      (1.0 - smoothstep(0.85, 1.22, rawRLake)) *
      (0.09 * (cos2 * COS_07 + sin2 * SIN_07) + 0.06 * (sin3 * COS_12 + cos3 * SIN_12));
    const lakeWarp = fbmC2(sCont + 613, x * 0.0022, z * 0.0022, 3) * 0.12 + bayMod;
    const rLake = rawRLake + lakeWarp;

    if (rLake < 1.95) {
      const moraineBench = 89.5 + fbmC2(sDetail + 641, x * 0.0042, z * 0.0042, 3) * 4.2;

      if (h > moraineBench) {
        const valleyGrade = smoothstep(1.95, 1.18, rLake);
        const headwallTarget = moraineBench + (h - moraineBench) * 0.14;
        h = h + (headwallTarget - h) * valleyGrade;
      } else {
        const rimRaise = smoothstep(1.72, 1.26, rLake);
        h = h + (moraineBench - h) * rimRaise;
      }

      if (rLake < 1.16) {
        const shoreBlend = smoothstep(1.16, 0.90, rLake);
        const tarnNorm = Math.min(1, rLake / 0.95);
        const tarnFloor =
          74.2 -
          29.0 * Math.pow(Math.max(0, 1.0 - tarnNorm * tarnNorm), 0.80) +
          fbmC2(sDetail + 677, x * 0.0085, z * 0.0085, 3) * 1.45;
        h = h + (tarnFloor - h) * shoreBlend;
      }

      lakeMask = 1.0 - smoothstep(0.90, 1.28, rLake);
    }
  }

  const riverHit = getIslandAlpineRiver(bank.seedInt, LAKE_WATER_LEVEL).evaluateCarve(x, z, h);
  if (riverHit.inInfluence) {
    h = riverHit.bedY;
    lakeMask = Math.max(lakeMask, riverHit.channelMask * 0.85);
    desertMask *= 1.0 - riverHit.bankBlend * 0.85;
  }

  let snowMask = 0;
  if (h > 195.0 && desertMask < 0.999) {
    const northCoolBias = smoothstep(-250, -950, z) * 48.0;
    const snowNoise = fbmC2(sDetail + 1201, x * 0.0035, z * 0.0035, 3) * 28.0;
    const effectiveAlt = h + northCoolBias + snowNoise;
    snowMask = smoothstep(275.0, 395.0, effectiveAlt) * (1.0 - desertMask);
  }

  out.h = h;
  out.desert = desertMask * (1.0 - oasisMask * 0.85);
  out.oasis = oasisMask;
  out.lake = lakeMask;
  out.snow = snowMask;
  return out;
}

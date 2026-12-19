import { childSeed, mulberry32 } from "@khr3/roads";
import type { CityPresetId } from "../types.js";
import {
  evaluateForeverCorridor,
  evaluateForeverSectorGate,
  FOREVER_SECTOR_LEN,
} from "../roadNetwork.js";
import { getC12CyclotomicBasis } from "../c12Basis.js";
import type { LotPadOBB, MultiRoadSpatialIndex, NearestRoadHit } from "../spatialIndex.js";
import {
  erodedAlpineMassif,
  fastPow135,
  fbmC2,
  getSeedBank,
  smoothstep,
  type SeedBank,
} from "./noise.js";

/**
 * Evaluates flat, high-speed driveable Mojave / Alkali desert basin floor elevation at `(x, z)`.
 */
export function evaluateDesertBasinFloorFast(bank: SeedBank, x: number, z: number): number {
  const { sCont } = bank;
  return (
    11.0 +
    fbmC2(sCont, x * 0.00075, z * 0.00075, 2, 0.45) * 2.5 +
    fbmC2(sCont + 71, x * 0.0020, z * 0.0020, 2, 0.4) * 0.42
  );
}

/** Deterministic endless highway trunk X(z) & terrain-conformed Y(z) for Forever Road (`highway`). */
export function evaluateInfiniteHighwayX(seedInt: number, z: number): number {
  const bank = getSeedBank(seedInt);
  const evalBasin = (bx: number, bz: number) => evaluateDesertBasinFloorFast(bank, bx, bz);
  const k = Math.floor(z / FOREVER_SECTOR_LEN);
  const g0 = evaluateForeverSectorGate(seedInt, k, evalBasin);
  const g1 = evaluateForeverSectorGate(seedInt, k + 1, evalBasin);
  const u = (z - k * FOREVER_SECTOR_LEN) / FOREVER_SECTOR_LEN;
  return g0.x + (g1.x - g0.x) * (u * u * (3 - 2 * u));
}

export function evaluateInfiniteHighwayY(seedInt: number, z: number): number {
  const bank = getSeedBank(seedInt);
  const zM = z - 36;
  const zP = z + 36;
  const yM = evaluateDesertBasinFloorFast(bank, evaluateInfiniteHighwayX(seedInt, zM), zM);
  const y0 = evaluateDesertBasinFloorFast(bank, evaluateInfiniteHighwayX(seedInt, z), z);
  const yP = evaluateDesertBasinFloorFast(bank, evaluateInfiniteHighwayX(seedInt, zP), zP);
  return 0.25 * yM + 0.5 * y0 + 0.25 * yP + 0.42;
}

/**
 * Shared continental Basin-and-Range cordillera relief (`|x| > 1,500 m` .. `±240 km`)
 * evaluated identically by both `evaluateHighwayWildLandFast` (active Rapier chunks at arbitrary `activeChunkX`)
 * and `evaluateForeverMacroHorizonFast` (outer `ForeverHorizonSkirt`), eliminating rectangular patch discontinuities.
 */
function evaluateBasinAndRangeContinent(bank: SeedBank, x: number, z: number, absX: number): number {
  if (absX <= 1500) return 0;
  const { sCont, sRidge } = bank;
  const rangeRise = smoothstep(1500, 7400, absX);
  const farContinent = smoothstep(1600, 16500, absX);

  const province = 0.5 + 0.5 * fbmC2(sCont + 313, x * 0.000065, z * 0.000065, 3, 0.48);
  const rangeBelt = smoothstep(0.32, 0.78, province);
  const macroBasinSwell =
    farContinent * (fbmC2(sCont + 977, x * 0.000024, z * 0.000024, 2, 0.5) * 38.0 + 24.0);

  const cordillera = erodedAlpineMassif(sRidge + 733, x * 0.45 - 600, z * 0.45 + 340, 1450, 4);
  const ultraRange =
    farContinent > 0
      ? erodedAlpineMassif(sRidge + 1907, x * 0.14 + 2400, z * 0.14 - 1800, 2600, 3)
      : 0;
  const nearPeaks = fastPow135(cordillera) * 680.0;
  const continentalPeaks =
    nearPeaks * (0.35 + 0.85 * rangeBelt) + fastPow135(ultraRange) * 740.0 * rangeBelt;
  const blendedPeaks = nearPeaks + (continentalPeaks - nearPeaks) * farContinent;

  return macroBasinSwell + rangeRise * blendedPeaks;
}

/**
 * Forever Road (`highway`) geological evaluator supporting full 2D `(X, Z)` chunk streaming
 * across both the Mojave highway corridor (`|x| <= 1,500 m`) and distant Basin-and-Range cordilleras.
 */
export function evaluateHighwayWildLandFast(bank: SeedBank, x: number, z: number): number {
  const { seedInt, sRidge, sDetail } = bank;
  const basin = evaluateDesertBasinFloorFast(bank, x, z);
  const corr = evaluateForeverCorridor(seedInt, x, z, (bx, bz) =>
    evaluateDesertBasinFloorFast(bank, bx, bz),
  );

  let h = basin + corr.eastBenchBoost;
  if (corr.medianButteH > 0) {
    const crag = 0.72 + 0.45 * erodedAlpineMassif(sRidge, x + 60, z - 40, 140, 3);
    h += corr.medianButteH * crag;
  }

  const distOutside = x < corr.minX ? corr.minX - x : x > corr.maxX ? x - corr.maxX : 0;
  if (distOutside <= 92) return h;

  const mesaRise = smoothstep(92, 310, distOutside);
  const absX = Math.abs(x);
  const farBlend = smoothstep(1400, 3800, absX);
  const wl = 380 + farBlend * 240;
  const eroded = erodedAlpineMassif(sRidge, x + 180, z - 90, wl, 4);
  const rawBench = eroded * 4.2;
  const benchIdx = Math.floor(rawBench);
  const benchFrac = rawBench - benchIdx;
  const terraced = (benchIdx + smoothstep(0.18, 0.78, benchFrac)) / 4.2;
  const talus = fbmC2(sDetail, x * 0.0085, z * 0.0085, 3) * (3.8 * (1 - farBlend * 0.5));

  return (
    h +
    mesaRise * (terraced * 128.0 + talus) +
    evaluateBasinAndRangeContinent(bank, x, z, absX)
  );
}

/**
 * Fast macro-scale Mojave / Great Basin / Colorado Plateau horizon evaluator (`±420 km`)
 * smoothly matching `evaluateHighwayWildLandFast` across the near-to-mid transition.
 */
export function evaluateForeverMacroHorizonFast(bank: SeedBank, x: number, z: number): number {
  const absX = Math.abs(x);
  if (absX < 2800) {
    return evaluateHighwayWildLandFast(bank, x, z);
  }
  const { sCont, sRidge, sDetail } = bank;
  const basin = evaluateDesertBasinFloorFast(bank, x, z);
  const farContinent = smoothstep(1600, 16500, absX);
  const province = 0.5 + 0.5 * fbmC2(sCont + 313, x * 0.000065, z * 0.000065, 3, 0.48);
  const rangeBelt = smoothstep(0.32, 0.78, province);

  const eroded = erodedAlpineMassif(sRidge, x + 180, z - 90, 620, 4);
  const rawBench = eroded * 4.2;
  const benchIdx = Math.floor(rawBench);
  const benchFrac = rawBench - benchIdx;
  const terraced = (benchIdx + smoothstep(0.18, 0.78, benchFrac)) / 4.2;
  const talus = fbmC2(sDetail, x * 0.0025, z * 0.0025, 2) * 5.5;

  const macroH =
    basin +
    terraced * (128.0 - 42.0 * farContinent * (1.0 - rangeBelt)) +
    talus +
    evaluateBasinAndRangeContinent(bank, x, z, absX);

  if (absX < 4200) {
    const nearH = evaluateHighwayWildLandFast(bank, x, z);
    const t = smoothstep(2800, 4200, absX);
    return nearH + (macroH - nearH) * t;
  }
  return macroH;
}

export interface ForeverPlannedCityAnchor {
  id: string;
  seedInt: number;
  preset: CityPresetId;
  cx: number;
  cz: number;
  yawStep: number;
  groundY: number;
  blocksU: number;
  blocksV: number;
  halfW: number;
  halfD: number;
}

const _hitScratch: NearestRoadHit = {
  sdf: Infinity,
  y: 0,
  rawDist: Infinity,
  halfWidth: 3,
};

/**
 * Deterministic Forever Road sector city planner for sector `k` with strict 5-point
 * terrain relief screening (`|ySample - placedRoadY| <= 4.0 m` across pad center + 4 OBB corners)
 * so oases and desert towns sit naturally on flat alkali playas & bench plateaus with zero dark pit trenches.
 */
export function planForeverSectorCityAnchors(params: {
  seedInt: number;
  bank: SeedBank;
  kStart: number;
  kEnd: number;
  roadIndex: MultiRoadSpatialIndex | null;
  existingPads: readonly LotPadOBB[];
}): ForeverPlannedCityAnchor[] {
  const { seedInt, bank, kStart, kEnd, roadIndex, existingPads } = params;
  const foreverPresets: readonly CityPresetId[] = [
    "highway_oasis",
    "coastal_town",
    "suburb",
    "metropolis",
    "industrial_hub",
  ];
  const out: ForeverPlannedCityAnchor[] = [];
  const placedRects: Array<{ cx: number; cz: number; r: number }> = existingPads.map((p) => ({
    cx: p.cx,
    cz: p.cz,
    r: Math.hypot(p.hw, p.hd),
  }));

  for (let k = kStart; k <= kEnd; k++) {
    const sRng = mulberry32(childSeed(seedInt, `forever-city-sec-${k}`));
    for (let slot = 0; slot < 2; slot++) {
      const presetIdx =
        (((k * 2 + slot) % foreverPresets.length) + foreverPresets.length) %
        foreverPresets.length;
      const preset = foreverPresets[presetIdx]!;
      const blocksU = 2;
      const blocksV = preset === "highway_oasis" ? 1 : 2;
      // Local U/V extents of GeneratedCityResult pad (halfU = 39m, halfV = 18m or 39m)
      const halfU = 39;
      const halfV = blocksV === 1 ? 18 : 39;

      const baseZOffset = slot === 0 ? 168 + sRng() * 66 : 558 + sRng() * 144;
      const prefSide = ((k + slot) & 1) === 0 ? 1 : -1;

      let bestCand: {
        cx: number;
        cz: number;
        yawStep: number;
        groundY: number;
        maxRelief: number;
      } | null = null;

      // Search candidate Z shifts and lateral offsets on both sides of the corridor for flat natural ground
      const zShifts = [0, -54, 54, -108, 108];
      const lateralExtras = [18, 30, 44, 62, 84];

      for (let zi = 0; zi < zShifts.length && !bestCand; zi++) {
        const candZ = Math.round((k * FOREVER_SECTOR_LEN + baseZOffset + zShifts[zi]!) / 6) * 6;
        const hwyX = evaluateInfiniteHighwayX(seedInt, candZ);
        const hwyY = evaluateInfiniteHighwayY(seedInt, candZ);

        for (const side of [prefSide, -prefSide]) {
          const yawStep = side > 0 ? 9 : 3;
          const basis = getC12CyclotomicBasis(yawStep);

          for (const extra of lateralExtras) {
            // Note: with yawStep 9 or 3, local V points along ±X (toward/away from highway), local U points along ±Z
            const candX = Math.round((hwyX + side * (halfV + extra)) / 6) * 6;

            let nearBranchY = hwyY;
            let clear = true;

            const cornerOffsets: ReadonlyArray<[number, number]> = [
              [0, 0],
              [-halfU, -halfV],
              [halfU, -halfV],
              [-halfU, halfV],
              [halfU, halfV],
              [0, -halfV],
              [0, halfV],
            ];

            if (roadIndex) {
              const frontX = candX + basis.vx * halfV;
              const frontZ = candZ + basis.vz * halfV;
              const frontHit = roadIndex.nearest(frontX, frontZ, _hitScratch);
              if (frontHit) {
                nearBranchY = frontHit.y;
              } else {
                const centerHit = roadIndex.nearest(candX, candZ, _hitScratch);
                if (centerHit) nearBranchY = centerHit.y;
              }

              for (let p = 0; p < cornerOffsets.length; p++) {
                const [ou, ov] = cornerOffsets[p]!;
                const px = candX + basis.ux * ou + basis.vx * ov;
                const pz = candZ + basis.uz * ou + basis.vz * ov;
                const hit = roadIndex.nearest(px, pz, _hitScratch);
                if (hit && hit.rawDist < hit.halfWidth + 7.5) {
                  clear = false;
                  break;
                }
              }
            }

            if (!clear) continue;

            // Check overlap against already placed lot pads
            const padR = Math.hypot(halfU, halfV) + 14;
            for (let lp = 0; lp < placedRects.length; lp++) {
              const pr = placedRects[lp]!;
              if (Math.hypot(candX - pr.cx, candZ - pr.cz) < padR + pr.r) {
                clear = false;
                break;
              }
            }
            if (!clear) continue;

            // P0.2: Sample wild terrain elevation at center + 4 corners; reject steep cut/fill sites (> 4.2m)!
            let yMin = Infinity;
            let yMax = -Infinity;
            let ySum = 0;
            for (let c = 0; c < 5; c++) {
              const [ou, ov] = cornerOffsets[c]!;
              const sx = candX + basis.ux * ou + basis.vx * ov;
              const sz = candZ + basis.uz * ou + basis.vz * ov;
              const wh = evaluateHighwayWildLandFast(bank, sx, sz);
              if (wh < yMin) yMin = wh;
              if (wh > yMax) yMax = wh;
              ySum += wh;
            }

            const maxDiffFromRoad = Math.max(
              Math.abs(yMin - nearBranchY),
              Math.abs(yMax - nearBranchY),
            );
            if (maxDiffFromRoad > 4.2) {
              continue;
            }

            const meanWildY = ySum / 5;
            // Blend pad target Y smoothly between adjacent roadbed and natural site mean so entry spur & perimeter are both gentle
            const targetY = nearBranchY * 0.65 + meanWildY * 0.35;
            const groundY = Math.max(2.5, Math.round(targetY * 4) * 0.25);

            if (!bestCand || maxDiffFromRoad < bestCand.maxRelief) {
              bestCand = {
                cx: candX,
                cz: candZ,
                yawStep,
                groundY,
                maxRelief: maxDiffFromRoad,
              };
              if (maxDiffFromRoad <= 1.8) break;
            }
          }
          if (bestCand && bestCand.maxRelief <= 1.8) break;
        }
      }

      if (bestCand) {
        placedRects.push({
          cx: bestCand.cx,
          cz: bestCand.cz,
          r: Math.hypot(halfU, halfV),
        });
        out.push({
          id: `forever-city-${k}-${slot}`,
          seedInt: childSeed(seedInt, `forever-city-gen-${k}-${slot}`),
          preset,
          cx: bestCand.cx,
          cz: bestCand.cz,
          yawStep: bestCand.yawStep,
          groundY: bestCand.groundY,
          blocksU,
          blocksV,
          halfW: halfU,
          halfD: halfV,
        });
      }
    }
  }

  return out;
}

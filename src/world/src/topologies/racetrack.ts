import { childSeed, mulberry32 } from "@khr3/roads";
import { erodedAlpineMassif, fastPow135, fbmC2, smoothstep, type SeedBank } from "./noise.js";

export const TRACK_HALF_WIDTH = 6.0; // 12.0m FIA Grand Prix circuit

export function evaluateRacetrackWildLandFast(bank: SeedBank, x: number, z: number): number {
  const { sCont, sRidge } = bank;
  const r = Math.hypot(x, z);
  const invR = r > 1e-6 ? 1 / r : 0;
  const ux = r > 1e-6 ? x * invR : 1;
  const uz = r > 1e-6 ? z * invR : 0;
  const coastWarp = fbmC2(sCont, ux * 1.4, uz * 1.4, 3) * 38;
  const coastR = 408 + coastWarp;
  if (r > coastR) {
    const offDist = r - coastR;
    const shoalDrop = smoothstep(0, 48, offDist) * 4.2;
    const deepDrop = smoothstep(32, 165, offDist) * 20.0;
    return -0.28 - shoalDrop - deepDrop;
  }
  const valley = 9.2 + fbmC2(sCont, x * 0.0026, z * 0.0026, 4) * 5.0;
  const rim = smoothstep(285, 368, r);
  const coastFade = smoothstep(0, 56, coastR - r);
  const alpine = rim > 0 ? fastPow135(erodedAlpineMassif(sRidge, x, z, 280, 4)) * 68.0 : 0;
  return (valley + rim * alpine) * coastFade + 0.35 * (1 - coastFade);
}

export function generateRacetrackRoadNodes(seedInt: number): Array<{ x: number; z: number }> {
  const rng = mulberry32(childSeed(seedInt, "nodes-racetrack"));
  const count = 12;
  const nodes: Array<{ x: number; z: number }> = [];
  for (let i = 0; i < count; i++) {
    const a = (i / count) * Math.PI * 2;
    const sectorWave = i % 3 === 0 ? 1.16 : i % 3 === 1 ? 0.74 : 0.96;
    const rad = (242 + (rng() - 0.5) * 40) * sectorWave;
    nodes.push({ x: Math.cos(a) * rad, z: Math.sin(a) * rad * 0.86 });
  }
  return nodes;
}

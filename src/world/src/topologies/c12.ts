import { fbm2 } from "@khr3/roads";
import { SIDE_METRES } from "@khr3/c12";
import { erodedAlpineMassif, fastPow135, fbmC2, smoothstep, type SeedBank } from "./noise.js";

export const C12_ROAD_HALF_WIDTH = SIDE_METRES; // 3.0m -> 6.0m 2-lane C12 road

export function evaluateC12WildLandFast(bank: SeedBank, x: number, z: number): number {
  const { sCont, sRidge } = bank;
  const dx = x + 160;
  const dz = z + 160;
  const r = Math.hypot(dx, dz);
  const invR = r > 1e-6 ? 1 / r : 0;
  const ux = r > 1e-6 ? dx * invR : 1;
  const uz = r > 1e-6 ? dz * invR : 0;
  const coastWarp = fbmC2(sCont, ux * 1.2, uz * 1.2, 3) * 30;
  const coastR = 268 + coastWarp;
  if (r > coastR) {
    const offDist = r - coastR;
    const shoalDrop = smoothstep(0, 38, offDist) * 3.8;
    const deepDrop = smoothstep(24, 135, offDist) * 19.0;
    return -0.28 - shoalDrop - deepDrop;
  }
  const coastEase = smoothstep(0, 46, coastR - r);
  const backdrop =
    dz < -85
      ? Math.pow(smoothstep(-85, -235, dz), 1.25) *
        fastPow135(erodedAlpineMassif(sRidge, x, z, 240, 4)) *
        58
      : 0;
  return (
    0.35 +
    coastEase *
      (5.8 +
        fbm2(sCont, x, z, { wavelength: 420, octaves: 2, gain: 0.45, lacunarity: 2 }) * 1.8 +
        backdrop)
  );
}

export function generateC12RoadNodes(): Array<{ x: number; z: number }> {
  return [
    { x: -160, z: -285 },
    { x: -160, z: -180 },
    { x: -160, z: -75 },
    { x: -160, z: 36 },
  ];
}

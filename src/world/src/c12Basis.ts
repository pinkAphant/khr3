import { toFloat, wrapYaw, yawCos, yawRadians, yawSin } from "@khr3/c12";

export interface C12CyclotomicBasis {
  readonly yawStep: number;
  readonly yawRad: number;
  /** Exact @khr3/c12 local +X (`yawLeft`) unit vector `(cos θ, -sin θ)` */
  readonly ux: number;
  readonly uz: number;
  /** Exact @khr3/c12 local +Z (`yawForward`) unit vector `(sin θ, cos θ)` */
  readonly vx: number;
  readonly vz: number;
}

export function getC12CyclotomicBasis(rawYawStep: number): C12CyclotomicBasis {
  const yawStep = wrapYaw(Math.round(rawYawStep));
  const c = toFloat(yawCos(yawStep));
  const s = toFloat(yawSin(yawStep));
  return {
    yawStep,
    yawRad: yawRadians(yawStep),
    ux: c,
    uz: -s,
    vx: s,
    vz: c,
  };
}

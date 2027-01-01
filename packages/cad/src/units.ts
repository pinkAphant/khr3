import type { CadLengthUnit, CadParamUnit } from "./authoring.js";

// Exponents of length, mass, time and angle. Keep radians distinct from ratios.
export type Dimension = readonly [number, number, number, number];
export interface Unit {
  dim: Dimension;
  factor: number;
}
export const radiansPerDegree = Math.PI / 180;
const unit = (l = 0, m = 0, t = 0, a = 0, factor = 1): Unit => ({ dim: [l, m, t, a], factor });
const units = {
  m: unit(1),
  mm: unit(1, 0, 0, 0, 0.001),
  cm: unit(1, 0, 0, 0, 0.01),
  in: unit(1, 0, 0, 0, 0.0254),
  ft: unit(1, 0, 0, 0, 0.3048),
  kg: unit(0, 1),
  g: unit(0, 1, 0, 0, 0.001),
  lb: unit(0, 1, 0, 0, 0.45359237),
  s: unit(0, 0, 1),
  ms: unit(0, 0, 1, 0, 0.001),
  rad: unit(0, 0, 0, 1),
  deg: unit(0, 0, 0, 1, radiansPerDegree),
  "kg/m3": unit(-3, 1),
  "kg/m³": unit(-3, 1),
  "g/cm3": unit(-3, 1, 0, 0, 1000),
  "kg*m2": unit(2, 1),
  "kg*mm2": unit(2, 1, 0, 0, 1e-6),
  "m/s": unit(1, 0, -1),
  "mm/s": unit(1, 0, -1, 0, 0.001),
  "rad/s": unit(0, 0, -1, 1),
  "deg/s": unit(0, 0, -1, 1, radiansPerDegree),
  N: unit(1, 1, -2),
  Nm: unit(2, 1, -2),
  Ns: unit(1, 1, -1),
  hp: unit(2, 1, -3, 0, 745.6998715822702), // mechanical horsepower
  W: unit(2, 1, -3),
  "N/m": unit(0, 1, -2),
  "Ns/m": unit(0, 1, -1),
  "Nm/rad": unit(2, 1, -2, -1),
  "Nms/rad": unit(2, 1, -1, -1),
  Hz: unit(0, 0, -1),
  "1/m": unit(-1),
  ratio: unit(),
  count: unit(),
} satisfies Record<CadParamUnit, Unit>;

export function cadUnit(name: CadParamUnit): Unit {
  if (typeof name !== "string" || !Object.hasOwn(units, name)) throw new RangeError(`Unknown CAD unit "${name}"`);
  return units[name];
}

export function same(a: Dimension, b: Dimension): boolean {
  return a.every((v, i) => v === b[i]);
}

export function cadLengthFactor(name: CadLengthUnit = "m"): number {
  const u = cadUnit(name);
  if (!same(u.dim, units.m.dim)) throw new RangeError(`Expected length unit, got ${name}`);
  return u.factor;
}

/** Convert display values only between compatible units. */
export function convertCadValue(value: number, from: CadParamUnit, to: CadParamUnit): number {
  const a = cadUnit(from),
    b = cadUnit(to);
  if (!same(a.dim, b.dim) || (from !== to && (from === "count" || to === "count"))) {
    throw new RangeError(`Incompatible dimensions: ${from} to ${to}`);
  }
  const result = value * (a.factor / b.factor);
  if (!Number.isFinite(value) || !Number.isFinite(result)) throw new RangeError("Non-finite CAD measurement");
  return result;
}

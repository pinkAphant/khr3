import { makeChamferBox } from "@khr3/cad";
import { clampParamValue, patchBlueprintParam, readBlueprintParam } from "../dist/index.js";

/** Test fixture only. Not exported as game content. */
export const RIFLE_PARAMS = [
  { key: "barrelLength", label: "Barrel length", unit: "m", kind: "length", group: "barrel", min: 0.25, max: 0.72, step: 0.01, default: 0.45 },
  { key: "stockLength", label: "Stock length", unit: "m", kind: "length", group: "stock", min: 0.18, max: 0.4, step: 0.01, default: 0.28 },
];

export const RIFLE_SPEC = {
  id: "rifle-fixture",
  label: "Rifle fixture",
  dimensions: { barrelLength: 0.45, stockLength: 0.28 },
};

export const RIFLE_PIECE = {
  id: "bolt",
  joint: {
    kind: "click-clack",
    detentStages: [{ at: 0 }, { at: 0.04 }, { at: 0.08 }],
    breakawayImpulseNs: 18,
  },
};

export function resolveRifleParams(raw = {}) {
  let values = { ...RIFLE_SPEC.dimensions, ...raw };
  for (const def of RIFLE_PARAMS) {
    const current = readBlueprintParam(values, RIFLE_SPEC, def);
    values = patchBlueprintParam(values, RIFLE_PARAMS, def.key, current);
  }
  return values;
}

export function buildRifle(raw = {}) {
  const values = resolveRifleParams(raw);
  const barrelLength = values.barrelLength;
  const stockLength = values.stockLength;
  const geometry = makeChamferBox([0.028, 0.028, barrelLength + stockLength], 0.002, { snapToLattice: false });
  return {
    params: values,
    piece: RIFLE_PIECE,
    geometry,
    collider: { type: "box", size: [0.028, 0.028, barrelLength + stockLength] },
    socket: { name: "muzzle", position: [0, 0, (barrelLength + stockLength) * 0.5] },
  };
}

export { clampParamValue };

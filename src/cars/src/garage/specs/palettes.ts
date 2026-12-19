import type { FinishPresetId } from './types.js';

export const HARLEQUIN_PALETTE: Record<string, number> = {
  chassis: 0x5eead4,
  bumper_front: 0xe25aa8,
  bumper_rear: 0x5da949,
  grille: 0x84c93b,
  hood: 0x3b6bc4,
  fender: 0x0ea5e9,
  fender_flare: 0x9b55c7,
  rocker: 0x8b4cc7,
  cab_roof: 0xf4be37,
  cab_back: 0xf472b6,
  door_front: 0xd1322c,
  door_rear: 0xc93b98,
  door_slide: 0x2d8a4e,
  bed_quarter: 0x2d8a4e,
  bed_inner: 0xe5862e,
  tailgate: 0x9b55c7,
  trunk: 0xe5862e,
  interior_seat: 0x6f737a,
  interior_dash: 0x33373f,
  interior_wheel: 0x5c3e2e,
  exhaust: 0x9ea5b0,
  thruster: 0xf97316,
  engine: 0xb91c1c,
  gearbox: 0x64748b,
  fuel_tank: 0xd97706,
};

export function resolvePanelColor(
  slot: keyof typeof HARLEQUIN_PALETTE,
  finish: FinishPresetId,
  bodyColorHex?: string,
): number {
  if (finish === 'cad-harlequin') return HARLEQUIN_PALETTE[slot] ?? 0x71717a;
  const customBody =
    bodyColorHex && /^#?[0-9a-fA-F]{6}$/.test(bodyColorHex)
      ? Number.parseInt(bodyColorHex.replace('#', ''), 16)
      : undefined;
  if (slot === 'exhaust') return 0x9ea5b0;
  if (finish === 'matte-primer') {
    if (slot === 'chassis' || slot === 'bumper_front' || slot === 'bumper_rear' || slot === 'fender_flare' || slot === 'rocker') return 0x23262b;
    if (slot === 'grille') return 0x181a1e;
    if (slot.startsWith('interior_')) return HARLEQUIN_PALETTE[slot];
    return customBody ?? 0x7a808a;
  }
  if (finish === 'kolmo-flat') {
    if (slot === 'bumper_front' || slot === 'bumper_rear' || slot === 'fender_flare' || slot === 'rocker') return 0x262626;
    if (slot === 'bed_inner') return 0x2c2c2c;
    if (slot.startsWith('interior_')) return HARLEQUIN_PALETTE[slot];
    return customBody ?? 0xc63a2b;
  }
  if (slot === 'chassis' || slot === 'fender_flare' || slot === 'rocker' || slot === 'bumper_front' || slot === 'bumper_rear') return 0x202328;
  if (slot === 'grille') return 0x1b1e23;
  if (slot === 'bed_inner') return 0x25282e;
  if (slot.startsWith('interior_')) return HARLEQUIN_PALETTE[slot];
  return customBody ?? 0x2563eb;
}

import * as THREE from 'three';
import { mergeOwnedGeometries } from "./finalize.js";
import { qMm } from './lattice.js';
import { loftClosedSectionRings } from './ops.js';
import { evaluateNaca4 } from './profiles.js';
import { finalizeCadGeometry } from './finalize.js';
import { makeLathe, makeNacaFoil } from './hardware.js';
import type { Vec3 } from './types.js';

export interface AirfoilStationSpec {
  x: number;
  y: number;
  zLead: number;
  zTrail: number;
  thicknessRatio: number;
}

/**
 * Samples a closed 2D NACA-4 airfoil loop at spanwise station `st` in Kolmo's `+Z` forward, `+Y` up frame.
 */
export function sampleAirfoilLoop(
  st: AirfoilStationSpec,
  m: number,
  p: number,
  uCoords: readonly number[],
  hasCoveStep = false,
): Vec3[] {
  const chord = Math.max(0.06, st.zLead - st.zTrail);
  const upper: Vec3[] = [];
  const lower: Vec3[] = [];

  for (let i = 0; i < uCoords.length; i++) {
    const u = uCoords[i]!;
    const { yc, yt } = evaluateNaca4(m, p, st.thicknessRatio, u);
    const z = qMm(st.zLead - u * chord);
    const yC = st.y + yc * chord;
    const yT = yt * chord;
    if (i === 0 && u <= 1e-4) {
      upper.push([qMm(st.x), qMm(yC), z]);
    } else if (i === uCoords.length - 1 && u >= 0.999) {
      const teHalf = Math.max(0.002, chord * 0.004);
      upper.push([qMm(st.x), qMm(yC + teHalf), z]);
      lower.push([qMm(st.x), qMm(yC - teHalf), z]);
    } else {
      upper.push([qMm(st.x), qMm(yC + yT), z]);
      lower.push([qMm(st.x), qMm(yC - yT), z]);
    }
  }

  if (hasCoveStep) {
    const uCove = uCoords[uCoords.length - 1]!;
    const { yc } = evaluateNaca4(m, p, st.thicknessRatio, uCove);
    const zCove = qMm(st.zLead - (uCove - 0.015) * chord);
    const yMid = qMm(st.y + yc * chord);
    return [...upper, [qMm(st.x), yMid, zCove], ...lower.reverse()];
  }

  return [...upper, ...lower.reverse()];
}

export interface CadFoilLoftOptions {
  camberM?: number;
  camberP?: number;
  uCoords?: readonly number[];
  capStart?: boolean;
  capEnd?: boolean;
  material: THREE.Material;
}

const DEFAULT_FOIL_U: readonly number[] = [0, 0.06, 0.18, 0.36, 0.56, 0.78, 1.0];

/** Lofts a closed multi-station NACA-4 airfoil solid mesh along `stations`. */
export function buildCadFoilLoftMesh(
  name: string,
  stations: readonly AirfoilStationSpec[],
  opts: CadFoilLoftOptions,
): THREE.Mesh {
  const m = opts.camberM ?? 0.024;
  const p = opts.camberP ?? 0.4;
  const uCoords = opts.uCoords ?? DEFAULT_FOIL_U;
  const rings = stations.map((st) => sampleAirfoilLoop(st, m, p, uCoords));
  return loftClosedSectionRings(name, rings, opts.material, {
    capStart: opts.capStart,
    capEnd: opts.capEnd,
  });
}

export interface CadPropellerOptions {
  blades: number;
  radiusM: number;
  hubRadiusM?: number;
  rootChordM?: number;
  tipChordM?: number;
  pitchRad?: number;
  sweepM?: number;
}

/**
 * Builds a reusable multi-blade NACA hydrofoil/propeller screw centered on `[0, 0, 0]`
 * with its rotation shaft aligned along local `+Z`.
 */
export function buildCadPropellerGeometry(opts: CadPropellerOptions): THREE.BufferGeometry {
  const blades = Math.max(2, Math.round(opts.blades));
  const radiusM = opts.radiusM;
  const hubRadiusM = opts.hubRadiusM ?? radiusM * 0.28;
  const hubLen = Math.max(0.08, radiusM * 0.46);

  const hub = makeLathe(
    [
      [0, -hubLen * 0.55],
      [hubRadiusM, -hubLen * 0.48],
      [hubRadiusM, hubLen * 0.36],
      [hubRadiusM * 0.45, hubLen * 0.62],
      [0, hubLen * 0.68],
    ],
    12,
    { skipFinalize: true },
  );
  hub.rotateX(Math.PI / 2);

  const pieces: THREE.BufferGeometry[] = [hub];
  const bladeSpan = Math.max(0.06, radiusM - hubRadiusM * 0.55);
  const rootChord = opts.rootChordM ?? radiusM * (blades >= 4 ? 0.54 : 0.46);
  const tipChord = opts.tipChordM ?? radiusM * (blades >= 4 ? 0.36 : 0.28);
  const pitchRad = opts.pitchRad ?? 0.47;
  const sweepM = opts.sweepM ?? radiusM * 0.15;

  for (let i = 0; i < blades; i += 1) {
    const angle = (i / blades) * Math.PI * 2;
    const blade = makeNacaFoil({
      rootChord,
      tipChord,
      span: bladeSpan,
      thicknessRatio: 0.11,
      sweepM,
      spanSteps: 3,
      chordSamples: 6,
      upward: true,
      cad: { skipFinalize: true },
    });
    blade.rotateY(pitchRad);
    blade.translate(0, hubRadiusM * 0.62, 0);
    blade.rotateZ(angle);
    pieces.push(blade);
  }

  const merged = mergeOwnedGeometries(pieces);
  return finalizeCadGeometry(merged);
}

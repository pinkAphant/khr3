import type { Vec3 } from './types.js';

export interface SharedCadOptions {
  /** Faceted CAD flat normals (default `true`); when `false`, uses `toCreasedNormals`. */
  flatShading?: boolean;
  /** Smooth normal split angle in degrees when `flatShading` is `false` (default `34`). */
  creaseDeg?: number;
  /** Dihedral angle threshold in degrees for `1px` screen-space CAD crease ink lines (default `18`). */
  edgeInkDeg?: number;
  /** World-space tri-planar box UV tile size in meters (default `0.48`). */
  uvTileM?: number;
  /** Optional 2D polygon tangent-circle corner fillet radius in meters. */
  cornerRadiusM?: number;
  /** Arc segment subdivisions per filleted corner (default `3`). */
  cornerSegs?: number;
  /** Optional 45-degree edge chamfer/bevel width in meters. */
  bevelM?: number;
  /** Click-clack shut-line gap tolerance between mating modular panels in meters (default `0.005`). */
  seamGapM?: number;
  /** Euler rotation `[rx, ry, rz]` in radians baked into local geometry space. */
  rotate?: Vec3;
  /** Local pivot offset `[tx, ty, tz]` baked into geometry space. */
  translate?: Vec3;
  /** Recompute box-projected UVs even when UV coordinates already exist. */
  forceBoxUVs?: boolean;
  /** Snap vertices to the dyadic lattice during finalization (default `true`). */
  snapToLattice?: boolean;
  /** Weld shared vertices into a compact indexed BufferGeometry (`index` buffer + hardware `flatShading`). */
  sharedVertices?: boolean;
  /** Skip normal/UV/crease finalization when building intermediate parts to be merged once by a parent builder. */
  skipFinalize?: boolean;
}

export type ResolvedCadOptions = Required<Omit<SharedCadOptions, 'rotate' | 'translate' | 'skipFinalize'>> &
  Pick<SharedCadOptions, 'rotate' | 'translate' | 'skipFinalize'>;

export const DEFAULT_CAD_OPTIONS: Required<Omit<SharedCadOptions, 'rotate' | 'translate' | 'skipFinalize'>> = {
  flatShading: true,
  creaseDeg: 34,
  edgeInkDeg: 18,
  uvTileM: 0.48,
  cornerRadiusM: 0,
  cornerSegs: 3,
  bevelM: 0,
  seamGapM: 0.005,
  forceBoxUVs: false,
  snapToLattice: true,
  sharedVertices: false,
};

export function resolveCadOptions(opts?: SharedCadOptions): ResolvedCadOptions {
  return {
    flatShading: opts?.flatShading ?? DEFAULT_CAD_OPTIONS.flatShading,
    creaseDeg: opts?.creaseDeg ?? DEFAULT_CAD_OPTIONS.creaseDeg,
    edgeInkDeg: opts?.edgeInkDeg ?? DEFAULT_CAD_OPTIONS.edgeInkDeg,
    uvTileM: opts?.uvTileM ?? DEFAULT_CAD_OPTIONS.uvTileM,
    cornerRadiusM: opts?.cornerRadiusM ?? DEFAULT_CAD_OPTIONS.cornerRadiusM,
    cornerSegs: opts?.cornerSegs ?? DEFAULT_CAD_OPTIONS.cornerSegs,
    bevelM: opts?.bevelM ?? DEFAULT_CAD_OPTIONS.bevelM,
    seamGapM: opts?.seamGapM ?? DEFAULT_CAD_OPTIONS.seamGapM,
    forceBoxUVs: opts?.forceBoxUVs ?? DEFAULT_CAD_OPTIONS.forceBoxUVs,
    snapToLattice: opts?.snapToLattice ?? DEFAULT_CAD_OPTIONS.snapToLattice,
    sharedVertices: opts?.sharedVertices ?? DEFAULT_CAD_OPTIONS.sharedVertices,
    rotate: opts?.rotate,
    translate: opts?.translate,
    skipFinalize: opts?.skipFinalize,
  };
}

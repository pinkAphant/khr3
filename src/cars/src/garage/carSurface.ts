import * as THREE from 'three';
import {
  attachRgb555CadShader,
  createCadMaterial as createSharedCadMaterial,
} from '@khr3/cad';
import {
  createHullSkinEvaluator,
  resolveHullShape,
  type HullShapeSpec,
  type IndexedHull,
} from './indexedHull.js';
import {
  HARLEQUIN_PALETTE,
  resolvePanelColor,
  type VehicleLoadout,
} from './vehicleSpecs.js';

/**
 * Attaches exact `1px` `fwidth()` crease/panel-edge ink borders (`_cadBary` + `_cadEdge`) and
 * `1px` screen-space RGB555 (`0..31`) `4x4` Bayer ordered dithering (`gl_FragCoord.xy`) via
 * shared `src/cad/materials.ts` without mutating panel texture slots.
 */
export function attachCadSurfaceShader<T extends THREE.MeshStandardMaterial | THREE.MeshPhysicalMaterial>(
  mat: T,
): T {
  return attachRgb555CadShader(mat, {
    attachSurfaceTextures: false,
    steppedDiffuse: false,
    ditherMix: 0.65,
    edgeInkStrength: 0.85,
  });
}

export interface CadMaterialOptions {
  roughness?: number;
  metalness?: number;
  transparent?: boolean;
  opacity?: number;
  emissive?: number;
  clearcoat?: number;
  clearcoatRoughness?: number;
  /** Disable CAD screen-space dither/edge shader (used for glass, mirrors, and emissive lenses). */
  noGrime?: boolean;
}

export function createCadMaterial(
  name: string,
  color: number,
  flatShading = true,
  opts?: CadMaterialOptions,
): THREE.MeshPhysicalMaterial {
  const transparent = opts?.transparent ?? false;
  const useSurfaceShader = !opts?.noGrime && !transparent;
  const mat = createSharedCadMaterial(name, color, {
    roughness: opts?.roughness ?? 0.52,
    metalness: opts?.metalness ?? 0.14,
    transparent,
    opacity: opts?.opacity ?? 1,
    ...(opts?.emissive ? { emissive: opts.emissive, emissiveIntensity: 0.65 } : {}),
    clearcoat: opts?.clearcoat ?? 0,
    clearcoatRoughness: opts?.clearcoatRoughness ?? 0.24,
    flatShading,
    side: transparent ? THREE.DoubleSide : THREE.FrontSide,
    noCadShader: true,
  });
  return useSurfaceShader ? attachCadSurfaceShader(mat) : mat;
}

export interface VehicleMaterialPalette {
  readonly flatShading: boolean;
  panel: (slot: keyof typeof HARLEQUIN_PALETTE) => THREE.MeshPhysicalMaterial;
  readonly glass: THREE.MeshPhysicalMaterial;
  readonly mirror: THREE.MeshPhysicalMaterial;
  readonly trim: THREE.MeshPhysicalMaterial;
  readonly headlight: THREE.MeshPhysicalMaterial;
  readonly reverseLens: THREE.MeshPhysicalMaterial;
  readonly amber: THREE.MeshPhysicalMaterial;
  readonly taillight: THREE.MeshPhysicalMaterial;
  readonly chmsl: THREE.MeshPhysicalMaterial;
}

export function createVehicleMaterialPalette(
  loadout: VehicleLoadout,
  flatShadingOverride?: boolean,
): VehicleMaterialPalette {
  const flat = flatShadingOverride ?? (loadout.flatShading ?? true);
  const glossy = loadout.finish === 'factory-gloss';
  const coated = loadout.finish === 'cad-harlequin' || glossy;
  const bodyRough = glossy
    ? 0.28
    : loadout.finish === 'matte-primer'
      ? 0.86
      : loadout.finish === 'kolmo-flat'
        ? 0.76
        : 0.48;
  const bodyMetal = glossy ? 0.42 : loadout.finish === 'cad-harlequin' ? 0.14 : 0.12;
  const bodyClearcoat = glossy ? 0.54 : coated ? 0.24 : 0;

  const panelCache = new Map<keyof typeof HARLEQUIN_PALETTE, THREE.MeshPhysicalMaterial>();
  const panel = (slot: keyof typeof HARLEQUIN_PALETTE) => {
    let mat = panelCache.get(slot);
    if (!mat) {
      mat = createCadMaterial(`Mat_${slot}`, resolvePanelColor(slot, loadout.finish, loadout.bodyColorHex), flat, {
        roughness: bodyRough,
        metalness: bodyMetal,
        clearcoat: bodyClearcoat,
        clearcoatRoughness: glossy ? 0.18 : 0.3,
      });
      panelCache.set(slot, mat);
    }
    return mat;
  };

  const glass = createCadMaterial('Mat_Glass', 0x93c5fd, false, {
    roughness: 0.08,
    metalness: 0.1,
    transparent: true,
    opacity: 0.34,
    noGrime: true,
  });
  glass.depthWrite = false;
  glass.polygonOffset = true;
  glass.polygonOffsetFactor = 1;
  glass.polygonOffsetUnits = 1;

  const mirror = createCadMaterial('Mat_MirrorPlane', 0xe2e8f0, false, {
    roughness: 0.04,
    metalness: 0.96,
    noGrime: true,
  });

  const trim = createCadMaterial('Mat_TrimDark', 0x18181b, flat, {
    roughness: 0.72,
    metalness: 0.1,
  });

  const reverseLens = createCadMaterial('Mat_ReverseLens', 0xd4d6d5, flat, { roughness: 0.24, noGrime: true });
  const headlight = createCadMaterial('Mat_Headlight', 0xfefce8, flat, {
    emissive: 0xfef08a,
    roughness: 0.2,
    noGrime: true,
  });

  const amber = createCadMaterial('Mat_AmberSignal', 0xf59e0b, flat, {
    emissive: 0xd97706,
    roughness: 0.25,
    noGrime: true,
  });

  const taillight = createCadMaterial('Mat_Taillight', 0xdc2626, flat, {
    emissive: 0xef4444,
    roughness: 0.25,
    noGrime: true,
  });

  const chmsl = createCadMaterial('Mat_ChmslRed', 0xdc2626, flat, {
    emissive: 0xef4444,
    roughness: 0.25,
    noGrime: true,
  });

  return { flatShading: flat, panel, glass, mirror, trim, headlight, reverseLens, amber, taillight, chmsl };
}

/**
 * Exact continuous surface queries matching `IndexedHull`'s outer skin equations.
 * Every interior bulkhead, dashboard, jamb flange, mirror stalk, and roll-down window
 * queries this surface so zero internal geometry can ever protrude through the hull.
 */
export interface HullSurfaceQuery {
  readonly hull: IndexedHull;
  readonly shape: HullShapeSpec;
  /** Exact outer half-width at `(z, y)` including taper, rocker tuck, tumblehome, crease, and arch flare. */
  wallXAt: (z: number, y: number) => number;
  /** Exact hood/deck lateral seam half-width at longitudinal station `z`. */
  xSeamAt: (z: number) => number;
  /** Exact beltline height `y` at longitudinal station `z`. */
  beltAt: (z: number) => number;
  /** Exact outer top height `y` at longitudinal station `z`. */
  topAt: (z: number) => number;
  /** Exact bottom arch/sill height `y` at longitudinal station `z`. */
  bottomAt: (z: number) => number;
  /** Exact crown rise at longitudinal station `z`. */
  crownAt: (z: number) => number;
  /**
   * Exact maximum safe interior half-width at `(z, y)` with `clearanceM` inboard margin,
   * accounting for both the outer wall slope and the shoulder rounding arc (`shoulderRadiusM`).
   */
  safeInteriorHalfW: (z: number, y: number, clearanceM?: number) => number;
  /** Exact 3D point on the outer body skin (`side = +1` left, `-1` right). */
  outerSkinPoint: (z: number, y: number, side: 1 | -1) => [number, number, number];
}

export function createHullSurface(
  hull: IndexedHull,
  shapeOverride?: Partial<HullShapeSpec>,
): HullSurfaceQuery {
  const { spec, frame, planes, arches } = hull;
  const shape = shapeOverride ? resolveHullShape({ ...hull.shape, ...shapeOverride }) : hull.shape;
  const t = spec.panelThicknessM;
  const { wallXAt, xSeamAt, beltAt, topAt, bottomAt, crownAt, xOutAt } = createHullSkinEvaluator(
    spec,
    shape,
    frame,
    planes,
    arches,
  );

  const safeInteriorHalfW = (z: number, y: number, clearanceM = t + 0.012): number => {
    const yBot = bottomAt(z);
    const yTop = topAt(z);
    const crown = Math.min(crownAt(z), 0.25 * Math.max(0.05, yTop - yBot));
    const yEdge = yTop - crown;
    const rS = Math.min(shape.shoulderRadiusM, 0.5 * Math.max(0.02, yEdge - yBot), 0.5 * wallXAt(z, yEdge));
    const yWallTop = yEdge - rS;
    let xSkin = wallXAt(z, y);
    if (y > yWallTop && rS > 1e-4) {
      const dy = Math.min(rS, y - yWallTop);
      const xBase = wallXAt(z, yWallTop) - rS;
      xSkin = Math.min(xSkin, xBase + Math.sqrt(Math.max(0, rS * rS - dy * dy)));
    }
    // Also respect the base outer skin without positive crease/flare bumps so interior parts never rely on exterior flares
    xSkin = Math.min(xSkin, xOutAt(z, y));
    return Math.max(0.06, xSkin - clearanceM);
  };

  const outerSkinPoint = (z: number, y: number, side: 1 | -1): [number, number, number] => [
    side * wallXAt(z, y),
    y,
    z,
  ];

  return {
    hull,
    shape,
    wallXAt,
    xSeamAt,
    beltAt,
    topAt,
    bottomAt,
    crownAt,
    safeInteriorHalfW,
    outerSkinPoint,
  };
}

import { indexedDrawing, recordPanel } from "./drawing.js";
import * as THREE from "three";
import { ConvexGeometry } from "three/addons/geometries/ConvexGeometry.js";
import { analyzeGeometry } from "./diagnostics.js";
import {
    buildLoftedSolid,
    buildLatticeQuadShellGeometry as buildQuadShellGeometry,
    buildLatticeShellOffsetMap as buildSharedShellOffsetMap,
    snapMacroScalar,
    snapMacroVec3,
    snapVertexScalar,
    vertexKey,
    type ShellFace,
    type Vec2,
    type Vec3,
} from "./mesh.js";

export interface DisplacementCell { id: string; vertices: Vec3[]; volume: number }

export function convexGeometry(vertices: readonly Vec3[]): THREE.BufferGeometry {
  const geometry = new ConvexGeometry(vertices.map((point) => new THREE.Vector3(...point)));
  geometry.computeVertexNormals();
  return geometry;
}

export function convexCell(id: string, vertices: readonly Vec3[]): DisplacementCell {
  const geometry = convexGeometry(vertices);
  const volume = Math.abs(analyzeGeometry(geometry).signedVolume);
  geometry.dispose();
  return { id, vertices: [...vertices], volume };
}

export interface HullStation {
  z: number;
  width: number;
  chineWidth: number;
  bottomY: number;
  chineY: number;
  sheerY: number;
  deck?: boolean;
}

export interface HullDimensions {
  lengthScale?: number;
  beamScale?: number;
  heightScale?: number;
}

// Keep the deck datum fixed. The keel and chine move together below the sheer.
export function hullStations(stock: readonly HullStation[], {
  lengthScale = 1, beamScale = 1, heightScale = 1,
}: HullDimensions): HullStation[] {
  return stock.map(s => ({
    ...s, z: s.z * lengthScale, width: s.width * beamScale, chineWidth: s.chineWidth * beamScale,
    bottomY: s.bottomY + (s.bottomY - s.sheerY) * (heightScale - 1),
    chineY: s.chineY + (s.chineY - s.sheerY) * (heightScale - 1),
  }));
}

export type HullPieceZone =
  | "bottom"
  | "strake-port"
  | "strake-stbd"
  | "topside-port"
  | "topside-stbd"
  | "deck"
  | "transom"
  | "bow";

export interface HullPanel {
  id: string;
  zone: HullPieceZone;
  band: number;
  face: ShellFace;
}

export interface MarineHullSurface {
  readonly zMin: number;
  readonly zMax: number;
  stationAt(z: number): HullStation;
  beamHalfAt(z: number): number;
  chineHalfAt(z: number): number;
  bottomYAt(z: number): number;
  chineYAt(z: number): number;
  sheerYAt(z: number): number;
  /** Exact safe interior half-width at `(z, y)` inset by `clearanceM` so joinery never pokes through hull skins. */
  safeInteriorHalfW(z: number, y: number, clearanceM?: number): number;
}

export interface HullLoft {
  id: string;
  stations: HullStation[];
  controlStations: HullStation[];
  surface: MarineHullSurface;
  panels: HullPanel[];
  faces: ShellFace[];
  offsets: Map<string, Vec3>;
  geometry: THREE.BufferGeometry | null;
  pieceGeometries: Partial<Record<HullPieceZone, THREE.BufferGeometry>>;
  waterMaskGeometry: THREE.BufferGeometry;
  displacement: DisplacementCell | null;
  displacementCells: DisplacementCell[];
  bounds: THREE.Box3;
  thickness: number;
}

function catmullRom1D(p0: number, p1: number, p2: number, p3: number, t: number): number {
  const v0 = (p2 - p0) * 0.5;
  const v1 = (p3 - p1) * 0.5;
  const t2 = t * t;
  const t3 = t2 * t;
  const raw = (2 * p1 - 2 * p2 + v0 + v1) * t3 + (-3 * p1 + 3 * p2 - 2 * v0 - v1) * t2 + v0 * t + p1;
  const lo = Math.min(p1, p2);
  const hi = Math.max(p1, p2);
  const pad = (hi - lo) * 0.08;
  return THREE.MathUtils.clamp(raw, lo - pad, hi + pad);
}

function snapStation(st: HullStation): HullStation {
  const z = snapMacroScalar(st.z);
  const width = Math.max(1 / 128, snapMacroScalar(st.width));
  const chineWidth = THREE.MathUtils.clamp(snapMacroScalar(st.chineWidth), 1 / 128, width);
  const bottomY = snapMacroScalar(st.bottomY);
  const sheerY = Math.max(bottomY + 2 / 128, snapMacroScalar(st.sheerY));
  const chineY = THREE.MathUtils.clamp(snapMacroScalar(st.chineY), bottomY + 1 / 128, sheerY - 1 / 128);
  return { z, width, chineWidth, bottomY, chineY, sheerY, deck: st.deck };
}

export function createMarineHullSurface(sortedControls: readonly HullStation[], thicknessM: number): MarineHullSurface {
  const n = sortedControls.length;
  const zMin = sortedControls[0]!.z;
  const zMax = sortedControls[n - 1]!.z;

  const stationAt = (zQuery: number): HullStation => {
    const z = THREE.MathUtils.clamp(zQuery, zMin, zMax);
    let idx = 0;
    while (idx + 1 < n - 1 && sortedControls[idx + 1]!.z < z) idx += 1;
    const s1 = sortedControls[idx]!;
    const s2 = sortedControls[Math.min(n - 1, idx + 1)]!;
    const s0 = sortedControls[Math.max(0, idx - 1)]!;
    const s3 = sortedControls[Math.min(n - 1, idx + 2)]!;
    const span = Math.max(1e-6, s2.z - s1.z);
    const t = THREE.MathUtils.clamp((z - s1.z) / span, 0, 1);
    const width = Math.max(0.012, catmullRom1D(s0.width, s1.width, s2.width, s3.width, t));
    const chineWidth = THREE.MathUtils.clamp(
      catmullRom1D(s0.chineWidth, s1.chineWidth, s2.chineWidth, s3.chineWidth, t),
      0.008,
      width * 0.98,
    );
    const bottomY = catmullRom1D(s0.bottomY, s1.bottomY, s2.bottomY, s3.bottomY, t);
    const sheerY = catmullRom1D(s0.sheerY, s1.sheerY, s2.sheerY, s3.sheerY, t);
    const chineY = THREE.MathUtils.clamp(
      catmullRom1D(s0.chineY, s1.chineY, s2.chineY, s3.chineY, t),
      bottomY + 0.005,
      sheerY - 0.01,
    );
    const deck = s1.deck !== false && s2.deck !== false;
    return { z, width, chineWidth, bottomY, chineY, sheerY, deck };
  };

  return {
    zMin,
    zMax,
    stationAt,
    beamHalfAt: (z) => stationAt(z).width,
    chineHalfAt: (z) => stationAt(z).chineWidth,
    bottomYAt: (z) => stationAt(z).bottomY,
    chineYAt: (z) => stationAt(z).chineY,
    sheerYAt: (z) => stationAt(z).sheerY,
    safeInteriorHalfW: (z, y, clearanceM = thicknessM + 0.018) => {
      const st = stationAt(z);
      let outerW: number;
      if (y <= st.bottomY) {
        outerW = st.chineWidth * 0.16;
      } else if (y <= st.chineY) {
        const u = (y - st.bottomY) / Math.max(0.01, st.chineY - st.bottomY);
        outerW = THREE.MathUtils.lerp(st.chineWidth * 0.16, st.chineWidth, u);
      } else {
        const u = THREE.MathUtils.clamp((y - st.chineY) / Math.max(0.01, st.sheerY - st.chineY), 0, 1);
        outerW = THREE.MathUtils.lerp(st.chineWidth, st.width, u);
      }
      return Math.max(0.03, outerW - clearanceM);
    },
  };
}

export function resampleHullStations(
  controls: readonly HullStation[],
  surface: MarineHullSurface,
  subdivisionsPerSpan = 3,
): HullStation[] {
  const subs = Math.max(1, Math.round(subdivisionsPerSpan));
  const out: HullStation[] = [];
  for (let i = 0; i + 1 < controls.length; i += 1) {
    const a = controls[i]!;
    const b = controls[i + 1]!;
    const spanDeck = a.deck !== false && b.deck !== false;
    for (let k = 0; k < subs; k += 1) {
      const z = snapMacroScalar(THREE.MathUtils.lerp(a.z, b.z, k / subs));
      const st = snapStation(surface.stationAt(z));
      if (out.length === 0 || Math.abs(out[out.length - 1]!.z - st.z) > 1e-5) {
        out.push({ ...st, deck: spanDeck ? undefined : false });
      }
    }
  }
  const last = controls[controls.length - 1]!;
  const snappedLast = snapStation({ ...surface.stationAt(last.z), deck: last.deck });
  if (out.length === 0 || Math.abs(out[out.length - 1]!.z - snappedLast.z) > 1e-5) {
    out.push(snappedLast);
  }
  return out;
}

/**
 * Generates a 13-vertex multi-chine naval architecture cross-section whose shared
 * coordinates lie on the exact `@khr3/core` dyadic integer lattice (`1/128 m`).
 */
export function stationSection(station: HullStation): Vec3[] {
  const { z, width, chineWidth, bottomY, chineY, sheerY } = station;
  const deadriseH = Math.max(0.008, chineY - bottomY);
  const topsideH = Math.max(0.015, sheerY - chineY);
  const safeWidth = Math.max(width, 6 / 1024);
  const safeChineW = Math.max(chineWidth, 5 / 1024);
  const keelW = Math.max(2 / 1024, Math.min(safeChineW * 0.24, safeWidth * 0.18));
  const strakeW = Math.max(keelW + 2 / 1024, THREE.MathUtils.lerp(keelW, safeChineW, 0.58));
  const garboardY = Math.max(bottomY + 2 / 1024, bottomY + deadriseH * 0.24);
  const strakeY = Math.max(garboardY + 2 / 1024, bottomY + deadriseH * 0.66);
  const safeChineY = Math.max(strakeY + 2 / 1024, chineY);
  const bootY = Math.max(safeChineY + 2 / 1024, safeChineY + topsideH * 0.28);
  const bootW = Math.max(safeChineW, THREE.MathUtils.lerp(safeChineW, safeWidth, 0.34));
  const midFlareY = Math.max(bootY + 2 / 1024, safeChineY + topsideH * 0.68);
  const midFlareW = Math.max(bootW, THREE.MathUtils.lerp(safeChineW, safeWidth, 0.76));
  const safeSheerY = Math.max(midFlareY + 2 / 1024, sheerY);

  const sv = (p: Vec3): Vec3 => [snapVertexScalar(p[0]), snapVertexScalar(p[1]), snapMacroScalar(p[2])];
  return (
    [
      [0, bottomY, z],
      [keelW, garboardY, z],
      [strakeW, strakeY, z],
      [safeChineW, safeChineY, z],
      [bootW, bootY, z],
      [midFlareW, midFlareY, z],
      [safeWidth, safeSheerY, z],
      [-safeWidth, safeSheerY, z],
      [-midFlareW, midFlareY, z],
      [-bootW, bootY, z],
      [-safeChineW, safeChineY, z],
      [-strakeW, strakeY, z],
      [-keelW, garboardY, z],
    ] as Vec3[]
  ).map(sv);
}

/**
 * Builds a closed inner hull + sheer gunwale deck-lid depth-mask volume slightly inset inside
 * the outer hull skin.
 */
export function buildHullWaterMaskGeometry(
  stations: readonly HullStation[],
  thickness: number,
): THREE.BufferGeometry {
  const insetX = Math.min(thickness * 0.45, 0.032);
  const insetY = Math.min(thickness * 0.45, 0.024);
  const zCount = stations.length;

  const maskRings: Vec3[][] = stations.map((st, idx) => {
    const raw = stationSection(st);
    const zInset = idx === 0 ? insetX * 0.5 : idx === zCount - 1 ? -insetX * 0.5 : 0;
    const midY = (st.bottomY + st.sheerY) * 0.5;
    return raw.map(([x, y, z], vIdx) => {
      const shrinkX =
        Math.abs(x) < 1e-5
          ? 0
          : Math.sign(x) * Math.max(2 / 1024, Math.abs(x) <= insetX ? Math.abs(x) * 0.55 : Math.abs(x) - insetX);
      const isSheer = vIdx === 6 || vIdx === 7;
      const adjustedY = isSheer
        ? y - Math.min(0.016, Math.max(0.004, (st.sheerY - st.bottomY) * 0.04))
        : y < midY
          ? Math.min(st.sheerY - 0.02, y + insetY)
          : y;
      return [shrinkX, adjustedY, z + zInset] as Vec3;
    });
  });

  const geo = buildLoftedSolid(maskRings, { flatShading: true });
  geo.deleteAttribute("_cadBary");
  geo.deleteAttribute("_cadEdge");
  geo.name = "hull-water-exclusion-mask";
  return geo;
}

function segmentZone(segIndex: number): HullPieceZone {
  if (segIndex === 6) return "deck";
  if (segIndex === 3) return "strake-port";
  if (segIndex === 9) return "strake-stbd";
  if (segIndex === 4 || segIndex === 5) return "topside-port";
  if (segIndex === 7 || segIndex === 8) return "topside-stbd";
  return "bottom";
}

export function computeConvexDisplacement(id: string, vertices: Vec3[]): DisplacementCell {
  return convexCell(id, vertices.map(snapMacroVec3));
}

export function buildHullLoft({
  id,
  stations: input,
  thickness = 0.045,
  subdivisions = 3,
  includeCombinedGeometry = false,
  includeSingleDisplacement = false,
}: {
  id: string;
  stations: readonly HullStation[];
  thickness?: number;
  subdivisions?: number;
  includeCombinedGeometry?: boolean;
  includeSingleDisplacement?: boolean;
}): HullLoft {
  if (input.length < 2) throw new Error("Hull loft needs at least two stations");
  const controlStations = [...input].sort((a, b) => a.z - b.z).map(snapStation);
  const surface = createMarineHullSurface(controlStations, thickness);
  const stations = subdivisions > 1 ? resampleHullStations(controlStations, surface, subdivisions) : controlStations;
  const sections = stations.map(stationSection);
  const ringCount = sections[0]!.length;

  const panels: HullPanel[] = [];
  for (let band = 0; band + 1 < sections.length; band += 1) {
    const a = sections[band]!;
    const b = sections[band + 1]!;
    const hasDeck = !(stations[band]!.deck === false || stations[band + 1]!.deck === false);
    for (let segment = 0; segment < ringCount; segment += 1) {
      const zone = segmentZone(segment);
      if (zone === "deck" && !hasDeck) continue;
      const next = (segment + 1) % ringCount;
      const face: ShellFace = [a[segment]!, a[next]!, b[next]!, b[segment]!];
      panels.push({ id: `${id}-${zone}-${band}-${segment}`, zone, band, face });
    }
  }

  // A perimeter fan can lose a collinear chine vertex when the CAD kernel
  // culls zero-area triangles. Every boundary edge gets its own triangle.
  const capCenters: Vec3[] = [];
  const appendCap = (cap: Vec3[], zone: "transom" | "bow", band: number): void => {
    const station = stations[band]!;
    const center: Vec3 = [0, snapVertexScalar((station.bottomY + station.sheerY) / 2), station.z];
    capCenters.push(center);
    cap.forEach((point, index) => {
      panels.push({ id: `${id}-${zone}-${index}`, zone, band, face: [center, point, cap[(index + 1) % cap.length]!] });
    });
  };
  appendCap([...sections[0]!].reverse(), "transom", 0);
  appendCap(sections.at(-1)!, "bow", sections.length - 1);

  const faces = panels.map((panel) => panel.face);
  const rawOffsets = buildSharedShellOffsetMap(faces);
  const offsets = new Map<string, Vec3>();
  const invThick = 1 / Math.max(0.001, thickness);
  for (let sIdx = 0; sIdx < sections.length; sIdx += 1) {
    const st = stations[sIdx]!;
    const halfH = Math.max(0.008, (st.sheerY - st.bottomY) * 0.38);
    for (const pt of sections[sIdx]!) {
      const key = vertexKey(pt);
      const off = rawOffsets.get(key);
      if (!off) continue;
      let ox = off[0];
      let oy = off[1];
      const oz = off[2];
      if (Math.abs(pt[0]) > 1e-4 && pt[0] * ox < 0) {
        const minSideX = Math.max(1.5 / 1024, Math.min(Math.abs(pt[0]) * 0.35, 0.006));
        const maxMoveX = Math.max(0, Math.abs(pt[0]) - minSideX);
        ox = Math.sign(ox) * Math.min(Math.abs(ox), maxMoveX * invThick);
      }
      if (Math.abs(oy) * thickness > halfH) {
        oy = Math.sign(oy) * halfH * invThick;
      }
      offsets.set(key, [ox, oy, oz]);
    }
  }
  let geometry: THREE.BufferGeometry | null = null;
  if (includeCombinedGeometry) {
    geometry = buildQuadShellGeometry(faces, thickness, offsets);
    geometry.name = `${id}-fitted-shell`;
  }

  const drawing = indexedDrawing([...sections.flat(), ...capCenters]);
  const byZone = new Map<HullPieceZone, ShellFace[]>();
  for (const panel of panels) {
    drawing.add(panel.zone, [...panel.face]);
    const list = byZone.get(panel.zone);
    if (list) list.push(panel.face);
    else byZone.set(panel.zone, [panel.face]);
  }
  const pieceGeometries: Partial<Record<HullPieceZone, THREE.BufferGeometry>> = {};
  for (const [zone, zoneFaces] of byZone.entries()) {
    if (zoneFaces.length === 0) continue;
    const pieceGeo = buildQuadShellGeometry(zoneFaces, thickness, offsets);
    pieceGeo.name = `${id}-${zone}-piece`;
    recordPanel(pieceGeo, drawing.source, zone);
    pieceGeometries[zone] = pieceGeo;
  }

  const waterMaskGeometry = buildHullWaterMaskGeometry(stations, thickness);

  const allVertices = sections.flat();
  const displacement = includeSingleDisplacement ? computeConvexDisplacement(`${id}-displacement`, allVertices) : null;

  const cellBands = Math.min(4, Math.max(1, sections.length - 1));
  const displacementCells: DisplacementCell[] = [];
  for (let c = 0; c < cellBands; c += 1) {
    const i0 = Math.floor((c * (sections.length - 1)) / cellBands);
    const i1 = Math.max(i0 + 1, Math.floor(((c + 1) * (sections.length - 1)) / cellBands));
    const sliceVerts: Vec3[] = [];
    for (let s = i0; s <= i1; s += 1) sliceVerts.push(...sections[s]!);
    displacementCells.push(computeConvexDisplacement(`${id}-hydro-cell-${c}`, sliceVerts));
  }

  const bounds = new THREE.Box3();
  allVertices.forEach((point) => bounds.expandByPoint(new THREE.Vector3(...point)));

  return {
    id,
    stations,
    controlStations,
    surface,
    panels,
    faces,
    offsets,
    geometry,
    pieceGeometries,
    waterMaskGeometry,
    displacement,
    displacementCells,
    bounds,
    thickness,
  };
}

export function stationOutline(stations: readonly HullStation[], insetM = 0): Vec2[] {
  const outline: Vec2[] = stations.map((station) => [
    snapMacroScalar(Math.max(0.015, station.width - insetM)),
    snapMacroScalar(station.z),
  ]);
  for (let index = stations.length - 1; index >= 0; index -= 1) {
    const station = stations[index]!;
    outline.push([
      -snapMacroScalar(Math.max(0.015, station.width - insetM)),
      snapMacroScalar(station.z),
    ]);
  }
  return outline;
}

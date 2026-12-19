import { roadFromPoints, type Road, type V3 } from "@khr3/roads";
import type { MapTopology } from "./types.js";
import { createPeriodicSplineRoad, generateIslandRingNodes2D } from "./roadNetwork.js";
import { getSeedBank, gradNoise2D, sharpRidged2, type GradSample, type SeedBank } from "./topologies/noise.js";
import {
  evaluateIslandGeologyFast,
  ISLAND_CAMERA_PRESETS,
  ISLAND_CHUNK_SEGMENTS,
  ISLAND_CHUNK_SIZE,
  ISLAND_DIAMETER,
  LAKE_WATER_LEVEL,
  OASIS_WATER_LEVEL,
  type IslandEvalOut,
  type IslandFocusId,
} from "./topologies/island.js";
import {
  evaluateHighwayWildLandFast,
  evaluateInfiniteHighwayX,
  evaluateInfiniteHighwayY,
} from "./topologies/highway.js";
import {
  evaluateRacetrackWildLandFast,
  generateRacetrackRoadNodes,
  TRACK_HALF_WIDTH,
} from "./topologies/racetrack.js";
import {
  C12_ROAD_HALF_WIDTH,
  evaluateC12WildLandFast,
  generateC12RoadNodes,
} from "./topologies/c12.js";

/**
 * Terrain field: seeds, chunk constants, wild-land height per topology and road adapters.
 * Depends only on `@khr3/roads`, `@khr3/c12` math and the terrain topologies, never on city, zoning or silo code.
 */
export {
  C12_ROAD_HALF_WIDTH,
  evaluateInfiniteHighwayX,
  evaluateInfiniteHighwayY,
  gradNoise2D,
  ISLAND_CAMERA_PRESETS,
  ISLAND_CHUNK_SEGMENTS,
  ISLAND_CHUNK_SIZE,
  ISLAND_DIAMETER,
  LAKE_WATER_LEVEL,
  OASIS_WATER_LEVEL,
  sharpRidged2,
  TRACK_HALF_WIDTH,
};
export type { GradSample, IslandFocusId };

export const CHUNK_SIZE = 320;
export const CHUNK_SEGMENTS = 64; // 5.0m exact SI grid step
export const CHUNK_VERTS = CHUNK_SEGMENTS + 1;
export const WATER_LEVEL = 0.0;

const SEED_ALPHABET = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";

export function sanitizeSeed(raw: string): string {
  return raw
    .toUpperCase()
    .replace(/[^A-Z0-9]/g, "")
    .slice(0, 8);
}

export function randomSeed(): string {
  let out = "";
  const buf = new Uint32Array(8);
  crypto.getRandomValues(buf);
  for (let i = 0; i < 8; i++) out += SEED_ALPHABET[buf[i]! % SEED_ALPHABET.length];
  return out;
}

export interface RoadNode2D {
  x: number;
  z: number;
}

export interface ClutterInstance {
  x: number;
  y: number;
  z: number;
  scale: number;
  rotY: number;
  tint: number;
}

export interface InlandWaterBody {
  id: string;
  centerX: number;
  centerZ: number;
  spanX: number;
  spanZ: number;
  rx: number;
  rz: number;
  levelY: number;
  segments: number;
  style: "lake" | "oasis";
}

export interface TerrainChunkBuilt {
  key: string;
  cx: number;
  cz: number;
  size: number;
  segments: number;
  centerX: number;
  centerZ: number;
  /** Row-major `(segments + 1)^2` heights for `createHeightfieldGeometry(..., "row-major")` */
  heights: Float32Array;
  /** Column-major `(segments + 1)^2` heights for `@khr3/core` `<KhrHeightfield>` */
  rapierHeights: Float32Array;
  /** Seamless cross-chunk central-difference normals `(segments + 1)^2 * 3` */
  normals: Float32Array;
  roadMask: Float32Array;
  /** Per-vertex hydrological & geological splat weights `[desert, oasis, lake, snow]` */
  biomeData: Float32Array;
  /** Per-vertex crater scorch weight `[0..1]` (`aScorch`) */
  scorch: Float32Array;
}

export interface CausewaySpan {
  startZ: number;
  endZ: number;
  deckY: number;
  halfWidth: number;
}

const _islandOut: IslandEvalOut = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };

/** Internal fast path shared with `buildKolmogorovWorld`. */
export function evaluateWildLandFast(bank: SeedBank, mode: MapTopology, x: number, z: number): number {
  if (mode === "island") return evaluateIslandGeologyFast(bank, x, z, _islandOut).h;
  if (mode === "highway") return evaluateHighwayWildLandFast(bank, x, z);
  if (mode === "racetrack") return evaluateRacetrackWildLandFast(bank, x, z);
  if (mode === "c12") return evaluateC12WildLandFast(bank, x, z);
  throw new RangeError(`Unsupported map topology: ${String(mode)}`);
}

/** Evaluates geological height at `(x, z)` in SI metres (`WATER_LEVEL = 0`). */
export function evaluateWildLand(seedInt: number, mode: MapTopology, x: number, z: number): number {
  if (![x, z].every(Number.isFinite)) throw new RangeError("Terrain coordinates must be finite");
  return evaluateWildLandFast(getSeedBank(seedInt), mode, x, z);
}

/** Pluggable `RoadLike` adapter over the endless Forever Road trunk curve over `[zMin, zMax]`. */
export function createHighwayWindowRoad(
  seedInt: number,
  zMin: number,
  zMax: number,
  step = 3.5,
): Road {
  if (![zMin, zMax, step].every(Number.isFinite) || step <= 0 || zMax <= zMin) {
    throw new RangeError("Highway windows need finite zMax > zMin and a positive step");
  }
  const pts: V3[] = [];
  const zStart = Math.floor(zMin / 32) * 32;
  const zEnd = Math.ceil(zMax / 32) * 32;
  for (let z = zStart; z <= zEnd; z += 32) {
    pts.push([evaluateInfiniteHighwayX(seedInt, z), evaluateInfiniteHighwayY(seedInt, z), z]);
  }
  return roadFromPoints(pts, C12_ROAD_HALF_WIDTH, step);
}

/** Builds a smooth C2 periodic closed `RoadLike` loop (and `@khr3/roads` `Road`-compatible shape). */
export function closedRoadFromPoints(points: readonly V3[], halfWidth: number, step = 3.0): Road {
  const periodic = createPeriodicSplineRoad(points, halfWidth);
  const densePts: V3[] = [];
  const n = Math.max(8, Math.ceil(periodic.length / Math.max(2.0, step * 2)));
  for (let i = 0; i <= n; i++) {
    const s = i === n ? 0 : (i / n) * periodic.length;
    const p = periodic.at(s).pos;
    densePts.push([p[0], p[1], p[2]]);
  }
  return roadFromPoints(densePts, halfWidth, step);
}

export function generateDefaultRoadNodes(seedInt: number, mode: MapTopology): RoadNode2D[] {
  if (mode === "island") return generateIslandRingNodes2D(seedInt);
  if (mode === "racetrack") return generateRacetrackRoadNodes(seedInt);
  if (mode === "c12") return generateC12RoadNodes();
  if (mode === "highway") return [];
  throw new RangeError(`Unsupported map topology: ${String(mode)}`);
}

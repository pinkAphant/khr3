import { SIDE_METRES } from "@khr3/c12";
import type { RoadLike, RoadSamplePoint } from "./roadNetwork.js";
import { FlatSpatialGrid, sminPoly, type SmoothMinOut } from "./spatialGrid.js";

const SHOULDER_K = 1.5;

function smoothstep01(t: number): number {
  const c = t < 0 ? 0 : t > 1 ? 1 : t;
  return c * c * (3 - 2 * c);
}

export interface IndexedRoadEntry {
  samples: RoadSamplePoint[];
  segAx: Float64Array;
  segAz: Float64Array;
  segInvLen2: Float64Array;
  segDy: Float64Array;
  halfWidth: number;
  closed: boolean;
}

export interface NearestRoadHit {
  /** Signed distance from flat carriageway + verge edge (`<= 0` means on flat roadbed/junction). */
  sdf: number;
  /** Smoothed roadbed elevation `y` (using polynomial `smin` across Y-splits). */
  y: number;
  /** Closest single-branch centerline distance (for C12 building clearance checks). */
  rawDist: number;
  halfWidth: number;
}

export interface MultiRoadSpatialIndex {
  entries: IndexedRoadEntry[];
  /** The default result object is reused by later queries; pass `out` to own the result storage. */
  nearest: (x: number, z: number, out?: NearestRoadHit) => NearestRoadHit | null;
}

const _sminScratch: SmoothMinOut = { d: 0, t: 0 };
const _defaultRoadHitScratch: NearestRoadHit = {
  sdf: Infinity,
  y: 0,
  rawDist: Infinity,
  halfWidth: SIDE_METRES,
};

/**
 * Zero-Allocation Integer-Hashed Multi-Road Spatial Index with Polynomial `smin` Split Blending.
 * - Uses `FlatSpatialGrid` (zero string allocations, zero Map lookups across 600k+ vertices)
 * - Projects `(x, z)` continuously onto adjacent spline segments
 * - Blends Y-split forks & junctions via Inigo Quilez `sminPoly(..., k = 5.2m)` so diverging
 *   carriageways and gore wedges grade into a single C1-smooth junction pad with zero steps.
 */
export function buildMultiRoadSpatialIndex(
  roads: ReadonlyArray<{ road: RoadLike; closed: boolean }>,
  verge: number,
  step = 3.5,
): MultiRoadSpatialIndex {
  const cell = 96;
  const entries: IndexedRoadEntry[] = [];
  let totalSamples = 0;

  const rawSamplesPerRoad: RoadSamplePoint[][] = [];
  for (let rIdx = 0; rIdx < roads.length; rIdx++) {
    const { road, closed } = roads[rIdx]!;
    const samples: RoadSamplePoint[] = [];
    for (let s = 0; s <= road.length + 1e-6; s += step) {
      const smp = road.at(Math.min(s, road.length));
      samples.push({
        x: smp.pos[0],
        y: smp.pos[1],
        z: smp.pos[2],
        tx: smp.tangent[0],
        tz: smp.tangent[2],
      });
      if (s >= road.length) break;
    }
    rawSamplesPerRoad.push(samples);
    totalSamples += samples.length;
  }

  const grid = new FlatSpatialGrid(cell, Math.max(64, totalSamples + 16), totalSamples + 16);
  if (totalSamples > 0x7fffffff) throw new RangeError("Too many road samples to index");
  const sampleRoads = new Int32Array(totalSamples);
  const sampleIndices = new Int32Array(totalSamples);
  let sampleOffset = 0;
  for (let rIdx = 0; rIdx < roads.length; rIdx++) {
    const samples = rawSamplesPerRoad[rIdx]!;
    const { road, closed } = roads[rIdx]!;
    const n = samples.length;
    const segAx = new Float64Array(n);
    const segAz = new Float64Array(n);
    const segInvLen2 = new Float64Array(n);
    const segDy = new Float64Array(n);

    for (let i = 0; i < n; i++) {
      const p = samples[i]!;
      const packed = sampleOffset + i;
      grid.insertPoint(p.x, p.z, packed);
      sampleRoads[packed] = rIdx;
      sampleIndices[packed] = i;

      let nextIdx = i + 1;
      if (nextIdx >= n) {
        nextIdx = closed && n > 2 ? 0 : i;
      }
      const b = samples[nextIdx]!;
      const ax = b.x - p.x;
      const az = b.z - p.z;
      const len2 = ax * ax + az * az;
      segAx[i] = ax;
      segAz[i] = az;
      segInvLen2[i] = len2 > 1e-6 ? 1 / len2 : 0;
      segDy[i] = b.y - p.y;
    }
    sampleOffset += n;

    entries.push({
      samples,
      segAx,
      segAz,
      segInvLen2,
      segDy,
      halfWidth: road.halfWidth,
      closed,
    });
  }

  const roadCount = entries.length;
  const bestPerRoad = new Int32Array(roadCount);
  const bestD2PerRoad = new Float64Array(roadCount);
  const touchedRoads = new Int32Array(roadCount);

  const nearest = (
    x: number,
    z: number,
    out: NearestRoadHit = _defaultRoadHitScratch,
  ): NearestRoadHit | null => {
    if (roadCount === 0) return null;

    const cx = Math.floor(x * grid.invCell);
    const cz = Math.floor(z * grid.invCell);
    let touchedCount = 0;

    for (let dx = -1; dx <= 1; dx++) {
      const gx = cx + dx;
      for (let dz = -1; dz <= 1; dz++) {
        let ptr = grid.getHead(gx, cz + dz);
        while (ptr !== -1) {
          const packed = grid.getItem(ptr);
          const rIdx = sampleRoads[packed]!;
          const sIdx = sampleIndices[packed]!;
          const p = entries[rIdx]!.samples[sIdx]!;
          const ddx = p.x - x;
          const ddz = p.z - z;
          const d2 = ddx * ddx + ddz * ddz;

          if (bestPerRoad[rIdx] === 0) {
            touchedRoads[touchedCount++] = rIdx;
            bestPerRoad[rIdx] = sIdx + 1;
            bestD2PerRoad[rIdx] = d2;
          } else if (d2 < bestD2PerRoad[rIdx]!) {
            bestD2PerRoad[rIdx] = d2;
            bestPerRoad[rIdx] = sIdx + 1;
          }
          ptr = grid.getNext(ptr);
        }
      }
    }

    if (touchedCount === 0) return null;

    let combinedSdf = Infinity;
    let combinedY = 0;
    let minRawDist = Infinity;
    let minHw = SIDE_METRES;

    for (let tIdx = 0; tIdx < touchedCount; tIdx++) {
      const rIdx = touchedRoads[tIdx]!;
      const best = bestPerRoad[rIdx]! - 1;
      bestPerRoad[rIdx] = 0;

      const entry = entries[rIdx]!;
      const smps = entry.samples;
      const n = smps.length;

      let rDist2 = bestD2PerRoad[rIdx]!;
      let rY = smps[best]!.y;

      for (let k = -1; k <= 0; k++) {
        let j0 = best + k;
        if (entry.closed && n > 2) {
          j0 = ((j0 % n) + n) % n;
        } else if (j0 < 0 || j0 >= n - 1) {
          continue;
        }
        const invLen2 = entry.segInvLen2[j0]!;
        if (invLen2 === 0) continue;

        const a = smps[j0]!;
        const ax = entry.segAx[j0]!;
        const az = entry.segAz[j0]!;
        let u = ((x - a.x) * ax + (z - a.z) * az) * invLen2;
        if (u < 0) u = 0;
        else if (u > 1) u = 1;

        const dpx = x - (a.x + ax * u);
        const dpz = z - (a.z + az * u);
        const d2 = dpx * dpx + dpz * dpz;
        if (d2 < rDist2) {
          rDist2 = d2;
          rY = a.y + entry.segDy[j0]! * u;
        }
      }

      const rDist = Math.sqrt(rDist2);
      const rSdf = rDist - (entry.halfWidth + verge);

      if (rDist < minRawDist) {
        minRawDist = rDist;
        minHw = entry.halfWidth;
      }

      if (combinedSdf === Infinity) {
        combinedSdf = rSdf;
        combinedY = rY;
      } else {
        sminPoly(combinedSdf, rSdf, 5.2, _sminScratch);
        combinedSdf = _sminScratch.d;
        combinedY = combinedY + (rY - combinedY) * _sminScratch.t;
      }
    }

    out.sdf = combinedSdf;
    out.y = combinedY;
    out.rawDist = minRawDist;
    out.halfWidth = minHw;
    return out;
  };

  return { entries, nearest };
}

export interface LotPadOBB {
  cx: number;
  cz: number;
  ux: number;
  uz: number;
  vx: number;
  vz: number;
  hw: number;
  hd: number;
  groundY: number;
  /** Minimum C1 smoothstep embankment apron width (metres) outside `hw × hd`. */
  minApronM?: number;
  /** Maximum embankment slope tangent (`<= 0.36` prevents steep dark retaining-wall trenches). */
  maxEmbankmentTan?: number;
  reach: number;
  reach2: number;
}

/**
 * Zero-Allocation `FlatSpatialGrid` OBB Index for automatic level lot-pad grading
 * with wide C1-smooth cut/fill embankments (`maxSlope <= 0.36` around city pads so
 * zero rectangular pit-wall trenches appear on hillsides or desert benches).
 */
export function buildLotPadSpatialIndex(
  pads: readonly LotPadOBB[],
): (x: number, z: number, wildH: number, maxSlopeTan: number) => number {
  if (pads.length === 0) {
    return (_x: number, _z: number, wildH: number, _maxSlopeTan: number): number => wildH;
  }

  const cell = 64;
  const invCell = 1 / cell;
  let totalCellEntries = 0;
  for (let i = 0; i < pads.length; i++) {
    const p = pads[i]!;
    const nx = Math.floor((p.cx + p.reach) * invCell) - Math.floor((p.cx - p.reach) * invCell) + 1;
    const nz = Math.floor((p.cz + p.reach) * invCell) - Math.floor((p.cz - p.reach) * invCell) + 1;
    totalCellEntries += Math.max(1, nx) * Math.max(1, nz);
  }

  const grid = new FlatSpatialGrid(
    cell,
    Math.max(64, totalCellEntries + 16),
    Math.max(64, totalCellEntries + 16),
  );
  for (let i = 0; i < pads.length; i++) {
    const p = pads[i]!;
    grid.insertAABB(p.cx - p.reach, p.cz - p.reach, p.cx + p.reach, p.cz + p.reach, i);
  }

  return (x: number, z: number, wildH: number, maxSlopeTan: number): number => {
    let ptr = grid.getHead(Math.floor(x * grid.invCell), Math.floor(z * grid.invCell));
    if (ptr === -1) return wildH;

    let maxW = 0;
    let wSum = 0;
    let targetAcc = 0;

    while (ptr !== -1) {
      const p = pads[grid.getItem(ptr)]!;
      ptr = grid.getNext(ptr);

      const dx = x - p.cx;
      const dz = z - p.cz;
      if (dx * dx + dz * dz > p.reach2) continue;

      const ox = Math.max(0, Math.abs(dx * p.ux + dz * p.uz) - p.hw);
      const oz = Math.max(0, Math.abs(dx * p.vx + dz * p.vz) - p.hd);
      const distOut = Math.sqrt(ox * ox + oz * oz);

      if (distOut <= 0) {
        return p.groundY;
      }

      const slopeCap = Math.min(maxSlopeTan, p.maxEmbankmentTan ?? 0.38);
      const minApron = p.minApronM ?? 14.0;
      const maxOut = Math.max(minApron, p.reach - Math.hypot(p.hw, p.hd) - 1.0);
      const rawShoulder = Math.max(
        minApron,
        (Math.max(1.85, SHOULDER_K) * Math.abs(wildH - p.groundY)) / Math.max(0.18, slopeCap),
      );
      const shoulder = Math.min(maxOut, rawShoulder);

      if (distOut < shoulder) {
        const w = 1 - smoothstep01(distOut / shoulder);
        if (w > 0) {
          if (w > maxW) maxW = w;
          const pw = w * w;
          wSum += pw;
          targetAcc += p.groundY * pw;
        }
      }
    }

    if (maxW <= 0 || wSum <= 0) return wildH;
    const blendedPadY = targetAcc / wSum;
    return wildH + (blendedPadY - wildH) * maxW;
  };
}

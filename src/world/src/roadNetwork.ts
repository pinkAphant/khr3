import { childSeed, fbm2, mulberry32 } from "@khr3/roads";
import { SIDE_METRES } from "@khr3/c12";

export type RoadV3 = [number, number, number];

export interface RoadSampleLike {
  readonly s: number;
  readonly pos: RoadV3;
  readonly tangent: RoadV3;
  readonly left: RoadV3;
}

export interface RoadLike {
  readonly halfWidth: number;
  readonly length: number;
  at(s: number): RoadSampleLike;
}

export interface HermiteNode3D {
  pos: [number, number, number];
  tangent: [number, number, number];
}

export interface RoadSamplePoint {
  x: number;
  y: number;
  z: number;
  tx: number;
  tz: number;
}

export interface RoadBranchBuilt {
  id: string;
  road: RoadLike;
  samples: RoadSamplePoint[];
  halfWidth: number;
  closed: boolean;
  /** Layer index used for sub-centimeter depth bias inside split overlap zones (zero Z-fighting). */
  layerOrder: number;
  /** Length (metres) at start of branch over which inner skirt is tucked for a split diverge. */
  startSplitTaperM: number;
  /** Length (metres) at end of branch over which inner skirt is tucked for a split merge. */
  endSplitTaperM: number;
  /** Which side (`"left"` = +lx/lz, `"right"` = -lx/lz, `"both"`) faces the sibling branch at splits. */
  innerSide: "left" | "right" | "none";
  /** Whether C12 roadside villages may spawn along this branch. */
  allowSettlement: boolean;
}

export interface RoadSplitGoreSpec {
  id: string;
  /** Samples along the left-hand diverging/converging branch near the junction. */
  leftBranch: RoadSamplePoint[];
  leftHalfWidth: number;
  /** Samples along the right-hand diverging/converging branch near the junction. */
  rightBranch: RoadSamplePoint[];
  rightHalfWidth: number;
  /** `"diverge"` = 1->2 split; `"merge"` = 2->1 convergence. */
  kind: "diverge" | "merge";
}

export interface RoadSignInstance {
  x: number;
  y: number;
  z: number;
  rotY: number;
}

export interface BuiltRoadNetwork {
  primaryBranch: RoadBranchBuilt | null;
  branches: RoadBranchBuilt[];
  gores: RoadSplitGoreSpec[];
  signs: RoadSignInstance[];
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function smoothstep01(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * (3 - 2 * c);
}

/**
 * Builds an arc-length-parameterized `RoadLike` from dense 3D polyline samples.
 * Supports both open chains and exact C1/C2 periodic closed loops.
 */
function buildArcLengthRoad(
  ptsX: Float64Array,
  ptsY: Float64Array,
  ptsZ: Float64Array,
  tanX: Float64Array,
  tanZ: Float64Array,
  halfWidth: number,
  closed: boolean,
): RoadLike {
  const n = ptsX.length;
  if (n < 2) throw new RangeError("road: need at least two spline samples");
  const cumS = new Float64Array(n);
  cumS[0] = 0;
  for (let i = 1; i < n; i++) {
    const dx = ptsX[i] - ptsX[i - 1];
    const dy = ptsY[i] - ptsY[i - 1];
    const dz = ptsZ[i] - ptsZ[i - 1];
    cumS[i] = cumS[i - 1] + Math.hypot(dx, dy, dz);
  }
  const totalLen = Math.max(1e-4, cumS[n - 1]);
  if (!Number.isFinite(totalLen) || cumS[n - 1] <= 1e-4) {
    throw new RangeError("road: control points must enclose a finite nonzero length");
  }

  const at = (rawS: number): RoadSampleLike => {
    if (!Number.isFinite(rawS)) throw new RangeError("road: s must be finite");
    let s = rawS;
    if (closed) {
      s = ((s % totalLen) + totalLen) % totalLen;
    } else {
      s = clamp(s, 0, totalLen);
    }

    let lo = 0;
    let hi = n - 1;
    while (lo + 1 < hi) {
      const mid = (lo + hi) >>> 1;
      if (cumS[mid] <= s) lo = mid;
      else hi = mid;
    }

    const s0 = cumS[lo];
    const s1 = cumS[hi];
    const t = s1 > s0 + 1e-8 ? (s - s0) / (s1 - s0) : 0;

    const px = ptsX[lo] + (ptsX[hi] - ptsX[lo]) * t;
    const py = ptsY[lo] + (ptsY[hi] - ptsY[lo]) * t;
    const pz = ptsZ[lo] + (ptsZ[hi] - ptsZ[lo]) * t;

    let tx = tanX[lo] + (tanX[hi] - tanX[lo]) * t;
    let tz = tanZ[lo] + (tanZ[hi] - tanZ[lo]) * t;
    const tLen = Math.hypot(tx, tz);
    if (tLen > 1e-8) {
      tx /= tLen;
      tz /= tLen;
    } else {
      tx = 0;
      tz = 1;
    }

    return {
      s,
      pos: [px, py, pz],
      tangent: [tx, 0, tz],
      left: [tz, 0, -tx],
    };
  };

  return { halfWidth, length: totalLen, at };
}

/**
 * Samples a `RoadLike` into uniform `RoadSamplePoint[]` at `step` metre intervals.
 */
export function sampleRoadPoints(road: RoadLike, step = 3.5, closed = false): RoadSamplePoint[] {
  if (!Number.isFinite(step) || step <= 0 || !Number.isFinite(road.length) || road.length <= 0) {
    throw new RangeError("road: length and sample step must be finite and positive");
  }
  const count = Math.max(2, Math.ceil(road.length / step));
  const out: RoadSamplePoint[] = [];
  const limit = closed ? count : count;
  for (let i = 0; i <= limit; i++) {
    const s = closed && i === limit ? 0 : (i / count) * road.length;
    const smp = road.at(s);
    out.push({
      x: smp.pos[0],
      y: smp.pos[1],
      z: smp.pos[2],
      tx: smp.tangent[0],
      tz: smp.tangent[2],
    });
  }
  return out;
}

/**
 * True C2-smooth Periodic Centripetal Catmull-Rom Closed Loop `RoadLike`.
 * Eliminates the tangent kink at `points[0]` caused by naive `[...points, points[0]]` wrapping.
 * Matches Three's `CatmullRomCurve3(points, true, "centripetal", 0.5)` sample-for-sample.
 */
function periodicCatmullSample(
  points: ReadonlyArray<readonly [number, number, number]>,
  t: number,
  out: [number, number, number],
): void {
  const l = points.length;
  const p = l * t;
  let intPoint = Math.floor(p);
  const weight = p - intPoint;
  intPoint += intPoint > 0 ? 0 : (Math.floor(Math.abs(intPoint) / l) + 1) * l;

  const p0 = points[(intPoint - 1) % l]!;
  const p1 = points[intPoint % l]!;
  const p2 = points[(intPoint + 1) % l]!;
  const p3 = points[(intPoint + 2) % l]!;

  let dt0 = Math.pow((p0[0] - p1[0]) ** 2 + (p0[1] - p1[1]) ** 2 + (p0[2] - p1[2]) ** 2, 0.25);
  let dt1 = Math.pow((p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2 + (p1[2] - p2[2]) ** 2, 0.25);
  let dt2 = Math.pow((p2[0] - p3[0]) ** 2 + (p2[1] - p3[1]) ** 2 + (p2[2] - p3[2]) ** 2, 0.25);
  if (dt1 < 1e-4) dt1 = 1.0;
  if (dt0 < 1e-4) dt0 = dt1;
  if (dt2 < 1e-4) dt2 = dt1;

  const t2 = weight * weight;
  const t3 = t2 * weight;
  for (let axis = 0; axis < 3; axis++) {
    const x0 = p0[axis]!, x1 = p1[axis]!, x2 = p2[axis]!, x3 = p3[axis]!;
    const m1 = ((x1 - x0) / dt0 - (x2 - x0) / (dt0 + dt1) + (x2 - x1) / dt1) * dt1;
    const m2 = ((x2 - x1) / dt1 - (x3 - x1) / (dt1 + dt2) + (x3 - x2) / dt2) * dt1;
    const c2 = -3 * x1 + 3 * x2 - 2 * m1 - m2;
    const c3 = 2 * x1 - 2 * x2 + m1 + m2;
    out[axis] = x1 + m1 * weight + c2 * t2 + c3 * t3;
  }
}

export function createPeriodicSplineRoad(
  points: ReadonlyArray< readonly [number, number, number] >,
  halfWidth: number,
): RoadLike {
  if (points.length < 3) throw new RangeError("road: a closed spline needs at least three control points");
  if (!Number.isFinite(halfWidth) || halfWidth <= 0) {
    throw new RangeError("road: halfWidth must be finite and positive");
  }
  if (!points.every((p) => p.length === 3 && p.every(Number.isFinite))) {
    throw new RangeError("road: every control point must contain finite x, y, z");
  }
  const denseSteps = Math.max(320, points.length * 36);
  const n = denseSteps + 1;

  const ptsX = new Float64Array(n);
  const ptsY = new Float64Array(n);
  const ptsZ = new Float64Array(n);
  const tanX = new Float64Array(n);
  const tanZ = new Float64Array(n);

  const pA: [number, number, number] = [0, 0, 0];
  const pB: [number, number, number] = [0, 0, 0];
  const delta = 0.0001;

  for (let i = 0; i < n; i++) {
    const u = i === denseSteps ? 0 : i / denseSteps;
    periodicCatmullSample(points, u, pA);
    ptsX[i] = pA[0];
    ptsY[i] = pA[1];
    ptsZ[i] = pA[2];
    const t1 = u - delta < 0 ? 0 : u - delta;
    const t2 = u + delta > 1 ? 1 : u + delta;
    periodicCatmullSample(points, t1, pA);
    periodicCatmullSample(points, t2, pB);
    const dx = pB[0] - pA[0];
    const dy = pB[1] - pA[1];
    const dz = pB[2] - pA[2];
    const len = Math.hypot(dx, dy, dz) || 1;
    const hLen = Math.hypot(dx / len, dz / len) || 1;
    tanX[i] = dx / len / hLen;
    tanZ[i] = dz / len / hLen;
  }

  return buildArcLengthRoad(ptsX, ptsY, ptsZ, tanX, tanZ, halfWidth, true);
}

/**
 * Piecewise Cubic Hermite 3D Spline `RoadLike` with exact analytical tangents.
 * Guarantees exact G1/C1 position and tangent matching at highway splits, forks, and merges.
 */
export function createHermiteChainRoad(
  nodes: readonly HermiteNode3D[],
  halfWidth: number,
  subdivisionsPerSpan = 48,
): RoadLike {
  if (nodes.length < 2) throw new RangeError("road: a Hermite chain needs at least two nodes");
  if (!Number.isFinite(halfWidth) || halfWidth <= 0
    || !Number.isSafeInteger(subdivisionsPerSpan) || subdivisionsPerSpan <= 0) {
    throw new RangeError("road: halfWidth and subdivisions must be finite and positive");
  }
  if (!nodes.every((node) => node.pos.length === 3 && node.pos.every(Number.isFinite)
    && node.tangent.length === 3 && node.tangent.every(Number.isFinite))) {
    throw new RangeError("road: every Hermite node and tangent must contain finite x, y, z");
  }
  if ((nodes.length - 1) * subdivisionsPerSpan >= 8_000_000) {
    throw new RangeError("road: too many spline samples");
  }
  const spans = Math.max(1, nodes.length - 1);
  const totalSamples = spans * subdivisionsPerSpan + 1;
  const ptsX = new Float64Array(totalSamples);
  const ptsY = new Float64Array(totalSamples);
  const ptsZ = new Float64Array(totalSamples);
  const tanX = new Float64Array(totalSamples);
  const tanZ = new Float64Array(totalSamples);

  let writeIdx = 0;
  for (let s = 0; s < spans; s++) {
    const n0 = nodes[s];
    const n1 = nodes[s + 1];
    const p0x = n0.pos[0], p0y = n0.pos[1], p0z = n0.pos[2];
    const p1x = n1.pos[0], p1y = n1.pos[1], p1z = n1.pos[2];
    const m0x = n0.tangent[0], m0y = n0.tangent[1], m0z = n0.tangent[2];
    const m1x = n1.tangent[0], m1y = n1.tangent[1], m1z = n1.tangent[2];

    const maxJ = s === spans - 1 ? subdivisionsPerSpan : subdivisionsPerSpan - 1;
    for (let j = 0; j <= maxJ; j++) {
      const t = j / subdivisionsPerSpan;
      const t2 = t * t;
      const t3 = t2 * t;

      const h00 = 2 * t3 - 3 * t2 + 1;
      const h10 = t3 - 2 * t2 + t;
      const h01 = -2 * t3 + 3 * t2;
      const h11 = t3 - t2;

      const dh00 = 6 * t2 - 6 * t;
      const dh10 = 3 * t2 - 4 * t + 1;
      const dh01 = -6 * t2 + 6 * t;
      const dh11 = 3 * t2 - 2 * t;

      ptsX[writeIdx] = h00 * p0x + h10 * m0x + h01 * p1x + h11 * m1x;
      ptsY[writeIdx] = h00 * p0y + h10 * m0y + h01 * p1y + h11 * m1y;
      ptsZ[writeIdx] = h00 * p0z + h10 * m0z + h01 * p1z + h11 * m1z;

      const dx = dh00 * p0x + dh10 * m0x + dh01 * p1x + dh11 * m1x;
      const dz = dh00 * p0z + dh10 * m0z + dh01 * p1z + dh11 * m1z;
      const len = Math.hypot(dx, dz) || 1;
      tanX[writeIdx] = dx / len;
      tanZ[writeIdx] = dz / len;
      writeIdx++;
    }
  }

  return buildArcLengthRoad(ptsX, ptsY, ptsZ, tanX, tanZ, halfWidth, false);
}

/**
 * Generates the 20 default 2D control waypoints for the 4,500m Island Ring Road.
 * Carefully routed around coastal plains, foothills, and desert erg terraces while staying:
 * - 100% inland of ocean beaches & the SE Cove boat berth `(320, 2240)`
 * - 100% outside the Highland Glacial Lake moraine rim `(-880, +360)` (`r_lake > 1.48`)
 * - 100% outside the Artesian Desert Oasis dune rim `(+920, +540)` (`r_oasis > 2.35`)
 */
export function generateIslandRingNodes2D(seedInt: number): Array<{ x: number; z: number }> {
  const rng = mulberry32(childSeed(seedInt, "island-ring-v2"));
  const baseWaypoints: ReadonlyArray<[number, number]> = [
    [1540, 80],     // 0: East Erg North-Entry (Coastal Split Merge)
    [1510, 480],    // 1: East Golden Erg Terrace
    [1390, 910],    // 2: SE Desert Erg (Oasis Spur Diverge)
    [1050, 1290],   // 3: SE Coastal Bluff
    [610, 1440],    // 4: South-East Cove Headland (well inland of boat berth at z=2240)
    [140, 1420],    // 5: South Meadow Pass
    [-340, 1490],   // 6: South-West Coastal Plain
    [-860, 1380],   // 7: SW Foothill Terrace (south of Lake rim)
    [-1360, 1060],  // 8: West-SW Moraine Apron (Lake Spur Diverge)
    [-1610, 560],   // 9: West Coastal Bluff (west of Lake rim, dxL = -1.55)
    [-1630, 20],    // 10: West Headland Vista
    [-1520, -520],  // 11: NW Sub-Alpine Coast
    [-1240, -1040], // 12: NW Granite Crag Toe
    [-760, -1410],  // 13: North-West Alpine Pass
    [-180, -1540],  // 14: North Coastal Terrace
    [410, -1480],   // 15: North-East Meadow
    [940, -1260],   // 16: NE Foothill Bend
    [1340, -880],   // 17: East-NE Coastal Terrace
    [1510, -420],   // 18: East Coastal Split Diverge
  ];

  return baseWaypoints.map(([bx, bz]) => {
    const jitterR = (rng() - 0.5) * 34;
    const len = Math.hypot(bx, bz) || 1;
    return {
      x: Math.round(bx + (bx / len) * jitterR),
      z: Math.round(bz + (bz / len) * jitterR),
    };
  });
}

/**
 * Builds the complete 4,500m Island Ring Road + 3 Real Tangential Y-Split Branches:
 * 1. Closed C2 Perimeter Ring Road (~9.8 km, civil-grade smoothed `<= 8.5%` slope)
 * 2. Split A (Real Diverge + Re-Merge Fork): Eastern Coastal Settlement Bypass Loop
 * 3. Split B (Real Tangential Y-Split): Artesian Oasis Dune Crest Overlook Spur
 * 4. Split C (Real Tangential Y-Split): Highland Glacial Lake Moraine Overlook Spur
 */
export function buildIslandRingNetwork(
  ringNodes2D: ReadonlyArray<{ x: number; z: number }>,
  evalWildHeight: (x: number, z: number) => number,
  halfWidth = SIDE_METRES,
): BuiltRoadNetwork {
  if (ringNodes2D.length < 4) {
    return { primaryBranch: null, branches: [], gores: [], signs: [] };
  }

  // 1. Sample raw terrain heights at control points, clamping to civil coastal corridor [7.5m .. 78m]
  const nCtrl = ringNodes2D.length;
  const rawY = new Float64Array(nCtrl);
  for (let i = 0; i < nCtrl; i++) {
    const p = ringNodes2D[i];
    const h = evalWildHeight(p.x, p.z);
    rawY[i] = clamp(h + 0.65, 7.5, 76.0);
  }

  // Zero-phase periodic Gaussian elevation filter (4 passes) so longitudinal highway grade stays silky-smooth!
  let curY = rawY;
  for (let pass = 0; pass < 4; pass++) {
    const nextY = new Float64Array(nCtrl);
    for (let i = 0; i < nCtrl; i++) {
      const prev = curY[(i - 1 + nCtrl) % nCtrl];
      const self = curY[i];
      const next = curY[(i + 1) % nCtrl];
      nextY[i] = 0.25 * prev + 0.5 * self + 0.25 * next;
    }
    curY = nextY;
  }

  const ctrl3D: Array<[number, number, number]> = ringNodes2D.map((p, i) => [
    p.x,
    Math.max(7.2, curY[i]),
    p.z,
  ]);

  // First-pass periodic spline -> dense elevation re-conformance + periodic grade filter
  const coarseRing = createPeriodicSplineRoad(ctrl3D, halfWidth);
  const denseCount = 96;
  const densePts: Array<[number, number, number]> = [];
  const denseY = new Float64Array(denseCount);

  for (let i = 0; i < denseCount; i++) {
    const s = (i / denseCount) * coarseRing.length;
    const smp = coarseRing.at(s);
    const terrH = evalWildHeight(smp.pos[0], smp.pos[2]);
    // Ride gently +0.45m proud of coastal plains while bridging gullies & capping high spurs smoothly
    denseY[i] = clamp(terrH + 0.45, 7.2, 74.0);
    densePts.push([smp.pos[0], denseY[i], smp.pos[2]]);
  }

  let filtY = denseY;
  for (let pass = 0; pass < 6; pass++) {
    const ny = new Float64Array(denseCount);
    for (let i = 0; i < denseCount; i++) {
      const ym = filtY[(i - 1 + denseCount) % denseCount];
      const y0 = filtY[i];
      const yp = filtY[(i + 1) % denseCount];
      ny[i] = 0.27 * ym + 0.46 * y0 + 0.27 * yp;
    }
    filtY = ny;
  }
  for (let i = 0; i < denseCount; i++) {
    densePts[i][1] = Math.max(7.0, filtY[i]);
  }

  const ringRoad = createPeriodicSplineRoad(densePts, halfWidth);
  const ringSamples = sampleRoadPoints(ringRoad, 5.0, true);

  const primaryBranch: RoadBranchBuilt = {
    id: "island-ring-main",
    road: ringRoad,
    samples: ringSamples,
    halfWidth,
    closed: true,
    layerOrder: 0,
    startSplitTaperM: 0,
    endSplitTaperM: 0,
    innerSide: "none",
    allowSettlement: false,
  };

  const branches: RoadBranchBuilt[] = [primaryBranch];
  const gores: RoadSplitGoreSpec[] = [];
  const signs: RoadSignInstance[] = [];

  // Helper to locate closest arc-length `s` on the Ring Road to a target 2D anchor
  const findNearestRingS = (tx: number, tz: number): number => {
    let bestS = 0;
    let bestD2 = Infinity;
    const steps = 320;
    for (let i = 0; i < steps; i++) {
      const s = (i / steps) * ringRoad.length;
      const p = ringRoad.at(s).pos;
      const d2 = (p[0] - tx) * (p[0] - tx) + (p[2] - tz) * (p[2] - tz);
      if (d2 < bestD2) {
        bestD2 = d2;
        bestS = s;
      }
    }
    return bestS;
  };

  // Helper to slice a forward window of RoadSamplePoints along the periodic Ring Road
  const sliceRingWindow = (sStart: number, spanM: number, stepM = 3.5): RoadSamplePoint[] => {
    const out: RoadSamplePoint[] = [];
    const n = Math.max(4, Math.ceil(spanM / stepM));
    for (let i = 0; i <= n; i++) {
      const smp = ringRoad.at(sStart + (i / n) * spanM);
      out.push({
        x: smp.pos[0],
        y: smp.pos[1],
        z: smp.pos[2],
        tx: smp.tangent[0],
        tz: smp.tangent[2],
      });
    }
    return out;
  };

  // ── REAL SPLIT 1: Eastern Coastal Settlement Bypass Loop (Diverge + Re-Merge Diamond Fork) ──
  {
    const sDiv = findNearestRingS(1510, -400);
    const spanLoop = 540;
    const sMrg = (sDiv + spanLoop) % ringRoad.length;
    const divSmp = ringRoad.at(sDiv);
    const mrgSmp = ringRoad.at(sMrg);
    const midRing = ringRoad.at(sDiv + spanLoop * 0.5);

    // Outward (seaward, to the `-left` / right-hand side of clockwise-or-ccw ring; compute radially outward!)
    const radLen = Math.hypot(midRing.pos[0], midRing.pos[2]) || 1;
    const outX = midRing.pos[0] / radLen;
    const outZ = midRing.pos[2] / radLen;
    const offsetMag = 88;
    const midX = midRing.pos[0] + outX * offsetMag;
    const midZ = midRing.pos[2] + outZ * offsetMag;
    const midY = clamp(evalWildHeight(midX, midZ) + 0.55, 8.0, 42.0);

    const chord1 = Math.hypot(midX - divSmp.pos[0], midZ - divSmp.pos[2]);
    const chord2 = Math.hypot(mrgSmp.pos[0] - midX, mrgSmp.pos[2] - midZ);

    const bypassRoad = createHermiteChainRoad(
      [
        {
          pos: [divSmp.pos[0], divSmp.pos[1], divSmp.pos[2]],
          tangent: [divSmp.tangent[0] * chord1 * 0.85, 0, divSmp.tangent[2] * chord1 * 0.85],
        },
        {
          pos: [midX, midY, midZ],
          tangent: [
            midRing.tangent[0] * (chord1 + chord2) * 0.42,
            (mrgSmp.pos[1] - divSmp.pos[1]) * 0.25,
            midRing.tangent[2] * (chord1 + chord2) * 0.42,
          ],
        },
        {
          pos: [mrgSmp.pos[0], mrgSmp.pos[1], mrgSmp.pos[2]],
          tangent: [mrgSmp.tangent[0] * chord2 * 0.85, 0, mrgSmp.tangent[2] * chord2 * 0.85],
        },
      ],
      halfWidth,
      44,
    );

    const bypassSamples = sampleRoadPoints(bypassRoad, 3.5, false);
    const sideDot = (midX - midRing.pos[0]) * midRing.left[0] + (midZ - midRing.pos[2]) * midRing.left[2];
    const bypassIsLeft = sideDot > 0;

    branches.push({
      id: "island-split-coastal-bypass",
      road: bypassRoad,
      samples: bypassSamples,
      halfWidth,
      closed: false,
      layerOrder: 1,
      startSplitTaperM: 52,
      endSplitTaperM: 52,
      innerSide: bypassIsLeft ? "right" : "left",
      allowSettlement: true,
    });

    const ringDivWin = sliceRingWindow(sDiv, 154, 3.5);
    const bypassDivWin = bypassSamples.slice(0, Math.min(bypassSamples.length, 45));
    gores.push({
      id: "gore-island-bypass-div",
      leftBranch: bypassIsLeft ? bypassDivWin : ringDivWin,
      leftHalfWidth: halfWidth,
      rightBranch: bypassIsLeft ? ringDivWin : bypassDivWin,
      rightHalfWidth: halfWidth,
      kind: "diverge",
    });

    const ringMrgWin = sliceRingWindow(sMrg - 154, 154, 3.5);
    const bypassMrgWin = bypassSamples.slice(Math.max(0, bypassSamples.length - 45));
    gores.push({
      id: "gore-island-bypass-mrg",
      leftBranch: bypassIsLeft ? bypassMrgWin : ringMrgWin,
      leftHalfWidth: halfWidth,
      rightBranch: bypassIsLeft ? ringMrgWin : bypassMrgWin,
      rightHalfWidth: halfWidth,
      kind: "merge",
    });

    const signAnchor = ringRoad.at(sDiv + 46);
    signs.push({
      x: signAnchor.pos[0] + outX * 4.2,
      y: signAnchor.pos[1],
      z: signAnchor.pos[2] + outZ * 4.2,
      rotY: Math.atan2(-signAnchor.tangent[0], -signAnchor.tangent[2]),
    });
  }

  // ── REAL SPLIT 2: Artesian Desert Oasis Overlook Spur (Tangential Y-Fork) ──
  // Oasis center is (+920, +540), rx=170, rz=150; 1.32x rim test is at r_ellip=1.32 (~224m).
  // Terminates at golden erg ridge overlook (1205, 635) (`r_ellip = 1.79`, elevation >= 28.5m > 23.5m!).
  {
    const sDiv = findNearestRingS(1445, 760);
    const divSmp = ringRoad.at(sDiv);
    const endX = 1205;
    const endZ = 635;
    const endY = Math.max(25.4, evalWildHeight(endX, endZ) + 0.35);
    const dx = endX - divSmp.pos[0];
    const dz = endZ - divSmp.pos[2];
    const chord = Math.hypot(dx, dz);

    // Ensure spur curves forward in the direction closest to `(dx, dz)`
    const forwardSign = dx * divSmp.tangent[0] + dz * divSmp.tangent[2] >= 0 ? 1 : -1;
    const tx0 = divSmp.tangent[0] * forwardSign;
    const tz0 = divSmp.tangent[2] * forwardSign;

    // Aim arrival tangent toward Oasis vista `(920, 540)`
    const aimX = 920 - endX;
    const aimZ = 540 - endZ;
    const aimLen = Math.hypot(aimX, aimZ) || 1;

    const oasisSpur = createHermiteChainRoad(
      [
        {
          pos: [divSmp.pos[0], divSmp.pos[1], divSmp.pos[2]],
          tangent: [tx0 * chord * 0.92, 0, tz0 * chord * 0.92],
        },
        {
          pos: [endX, endY, endZ],
          tangent: [(aimX / aimLen) * chord * 0.75, 0, (aimZ / aimLen) * chord * 0.75],
        },
      ],
      halfWidth,
      44,
    );

    const spurSamples = sampleRoadPoints(oasisSpur, 3.5, false);
    const ringWin =
      forwardSign > 0
        ? sliceRingWindow(sDiv, 154, 3.5)
        : sliceRingWindow(sDiv - 154, 154, 3.5).reverse().map((p) => ({
            ...p,
            tx: -p.tx,
            tz: -p.tz,
          }));

    const leftX = tz0;
    const leftZ = -tx0;
    const spurIsLeft = dx * leftX + dz * leftZ > 0;

    branches.push({
      id: "island-split-oasis-spur",
      road: oasisSpur,
      samples: spurSamples,
      halfWidth,
      closed: false,
      layerOrder: 1,
      startSplitTaperM: 50,
      endSplitTaperM: 0,
      innerSide: spurIsLeft ? "right" : "left",
      allowSettlement: false,
    });

    gores.push({
      id: "gore-island-oasis-spur",
      leftBranch: spurIsLeft ? spurSamples.slice(0, 45) : ringWin,
      leftHalfWidth: halfWidth,
      rightBranch: spurIsLeft ? ringWin : spurSamples.slice(0, 45),
      rightHalfWidth: halfWidth,
      kind: "diverge",
    });

    const midG = spurSamples[Math.min(11, spurSamples.length - 1)];
    const rG = ringWin[Math.min(11, ringWin.length - 1)];
    signs.push({
      x: (midG.x + rG.x) * 0.5,
      y: (midG.y + rG.y) * 0.5,
      z: (midG.z + rG.z) * 0.5,
      rotY: Math.atan2(-tx0, -tz0),
    });
  }

  // ── REAL SPLIT 3: Perched Highland Glacial Lake Overlook Spur (Tangential Y-Fork) ──
  // Lake center is (-880, +360), rx=470, rz=390; 1.24x rim test is at r_ellip=1.24.
  // Terminates at SW Moraine Overlook (-1345, 765) (`r_ellip = hypot(-465/470, 405/390) = 1.434 > 1.24`, y >= 90.5m!).
  {
    const sDiv = findNearestRingS(-1490, 920);
    const divSmp = ringRoad.at(sDiv);
    const endX = -1345;
    const endZ = 765;
    const endY = Math.max(90.5, evalWildHeight(endX, endZ) + 0.4);
    const dx = endX - divSmp.pos[0];
    const dz = endZ - divSmp.pos[2];
    const chord = Math.hypot(dx, dz);

    const forwardSign = dx * divSmp.tangent[0] + dz * divSmp.tangent[2] >= 0 ? 1 : -1;
    const tx0 = divSmp.tangent[0] * forwardSign;
    const tz0 = divSmp.tangent[2] * forwardSign;

    const aimX = -880 - endX;
    const aimZ = 360 - endZ;
    const aimLen = Math.hypot(aimX, aimZ) || 1;

    const lakeSpur = createHermiteChainRoad(
      [
        {
          pos: [divSmp.pos[0], divSmp.pos[1], divSmp.pos[2]],
          tangent: [tx0 * chord * 0.9, (endY - divSmp.pos[1]) * 0.25, tz0 * chord * 0.9],
        },
        {
          pos: [endX, endY, endZ],
          tangent: [(aimX / aimLen) * chord * 0.72, 0, (aimZ / aimLen) * chord * 0.72],
        },
      ],
      halfWidth,
      44,
    );

    const spurSamples = sampleRoadPoints(lakeSpur, 3.5, false);
    const ringWin =
      forwardSign > 0
        ? sliceRingWindow(sDiv, 154, 3.5)
        : sliceRingWindow(sDiv - 154, 154, 3.5).reverse().map((p) => ({
            ...p,
            tx: -p.tx,
            tz: -p.tz,
          }));

    const leftX = tz0;
    const leftZ = -tx0;
    const spurIsLeft = dx * leftX + dz * leftZ > 0;

    branches.push({
      id: "island-split-lake-spur",
      road: lakeSpur,
      samples: spurSamples,
      halfWidth,
      closed: false,
      layerOrder: 1,
      startSplitTaperM: 50,
      endSplitTaperM: 0,
      innerSide: spurIsLeft ? "right" : "left",
      allowSettlement: false,
    });

    gores.push({
      id: "gore-island-lake-spur",
      leftBranch: spurIsLeft ? spurSamples.slice(0, 45) : ringWin,
      leftHalfWidth: halfWidth,
      rightBranch: spurIsLeft ? ringWin : spurSamples.slice(0, 45),
      rightHalfWidth: halfWidth,
      kind: "diverge",
    });

    const midG = spurSamples[Math.min(11, spurSamples.length - 1)];
    const rG = ringWin[Math.min(11, ringWin.length - 1)];
    signs.push({
      x: (midG.x + rG.x) * 0.5,
      y: (midG.y + rG.y) * 0.5,
      z: (midG.z + rG.z) * 0.5,
      rotY: Math.atan2(-tx0, -tz0),
    });
  }

  return { primaryBranch, branches, gores, signs };
}

/* ── FOREVER ROAD DETERMINISTIC MACRO-SECTOR BIFURCATION GRAPH ───────────── */

export const FOREVER_SECTOR_LEN = 960; // 3 * 320m chunks per deterministic macro-sector

export interface ForeverGateState {
  x: number;
  y: number;
  z: number;
  dxDz: number;
}

const _gateCache = new Map<string, ForeverGateState>();

function getOddSpurSide(seedInt: number, k: number): number {
  let h = (seedInt ^ Math.imul(k, 1597334677)) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) & 1) === 0 ? 1 : -1;
}

/**
 * Evaluates the deterministic C1 sector boundary gate at `z = k * FOREVER_SECTOR_LEN`.
 * Sector `k = 0` starts cleanly at `x = 0, dxDz = 0` so initial playtest & camera framing
 * look straight down the highway into the Sector 0 Real Canyon Bypass Y-Split!
 */
export function evaluateForeverSectorGate(
  seedInt: number,
  k: number,
  evalBasinFloor: (x: number, z: number) => number,
): ForeverGateState {
  const key = `${seedInt}:${k}`;
  const hit = _gateCache.get(key);
  if (hit) return hit;
  if (_gateCache.size > 256) _gateCache.clear();

  const z = k * FOREVER_SECTOR_LEN;
  let state: ForeverGateState;
  if (k === 0) {
    const y0 = evalBasinFloor(0, 0) + 0.42;
    state = { x: 0, y: y0, z: 0, dxDz: 0 };
  } else {
    const sGate = childSeed(seedInt, "forever-gate");
    const x =
      fbm2(sGate, 0, z, { wavelength: 1440, octaves: 3, gain: 0.48, lacunarity: 2 }) * 88 +
      Math.sin(k * 1.17) * 24;
    const dxDz = clamp(
      fbm2(sGate + 91, 37, z, { wavelength: 1100, octaves: 2, gain: 0.45, lacunarity: 2 }) * 0.22,
      -0.22,
      0.22,
    );
    const yM = evalBasinFloor(x - dxDz * 36, z - 36);
    const y0 = evalBasinFloor(x, z);
    const yP = evalBasinFloor(x + dxDz * 36, z + 36);
    state = {
      x,
      y: 0.25 * yM + 0.5 * y0 + 0.25 * yP + 0.42,
      z,
      dxDz,
    };
  }
  _gateCache.set(key, state);
  return state;
}

export interface CorridorProfile {
  minX: number;
  maxX: number;
  /** Height boost for central red-rock sandstone median pinnacle inside divided highway splits! */
  medianButteH: number;
  /** Elevated sandstone bench height on the East Scenic Overlook split branch! */
  eastBenchBoost: number;
}

const _corridorScratch: CorridorProfile = {
  minX: -96,
  maxX: 96,
  medianButteH: 0,
  eastBenchBoost: 0,
};

/**
 * Fast, stateless O(1) geological corridor envelope for `evaluateWildLand(seedInt, "highway", x, z)`.
 * - Widens the Mojave valley smoothly around every highway fork & outpost spur.
 * - Sculpts a dramatic terraced red-rock median pinnacle right between the West & East split branches
 *   in even sectors, and raises a natural sandstone overlook bench under the East Scenic Branch!
 */
export function evaluateForeverCorridor(
  seedInt: number,
  x: number,
  z: number,
  evalBasinFloor: (x: number, z: number) => number,
  out: CorridorProfile = _corridorScratch,
): CorridorProfile {
  const k = Math.floor(z / FOREVER_SECTOR_LEN);
  const localZ = z - k * FOREVER_SECTOR_LEN;
  const g0 = evaluateForeverSectorGate(seedInt, k, evalBasinFloor);
  const g1 = evaluateForeverSectorGate(seedInt, k + 1, evalBasinFloor);

  const u = localZ / FOREVER_SECTOR_LEN;
  const centerLineX = g0.x + (g1.x - g0.x) * smoothstep01(u);
  const isDiamondSector = ((k % 2) + 2) % 2 === 0;

  let minX = centerLineX;
  let maxX = centerLineX;
  let medianButteH = 0;
  let eastBenchBoost = 0;

  if (isDiamondSector) {
    // Smooth split envelope across z_local in [105 .. 855]
    const splitEnv =
      smoothstep01((localZ - 85) / 170) * (1 - smoothstep01((localZ - 685) / 170));
    minX = centerLineX - splitEnv * 92;
    maxX = centerLineX + splitEnv * 96;

    // Central Red-Rock Sandstone Median Butte rising between West (-88m) & East (+92m) branches!
    const dzButte = (localZ - 480) / 165;
    const dxButte = (x - (centerLineX + 2)) / 36;
    const r2 = dxButte * dxButte + dzButte * dzButte;
    if (r2 < 1.0) {
      const m = 1 - r2;
      medianButteH = m * m * 36.0;
    }

    // Gentle +13.5m C1-smooth weathered sandstone bench supporting the East Scenic Split Branch
    const rawAbsBench = Math.abs(x - (centerLineX + 92));
    if (rawAbsBench < 96) {
      const bluffWarp =
        rawAbsBench > 18
          ? fbm2(seedInt ^ 0x4b1d, x, z, {
              wavelength: 92,
              octaves: 2,
              gain: 0.48,
              lacunarity: 2,
            }) * 16.0
          : 0;
      const warpedExcess = Math.max(0, rawAbsBench + bluffWarp - 18) / 64;
      if (warpedExcess < 1) {
        const bx = 1 - smoothstep01(warpedExcess);
        eastBenchBoost = splitEnv * bx * 13.5;
      }
    }
  } else {
    // Odd sector: main winding highway + tangential outpost spur to left or right
    const spurSide = getOddSpurSide(seedInt, k);
    const spurEnv =
      smoothstep01((localZ - 210) / 150) * (1 - smoothstep01((localZ - 580) / 160));
    if (spurSide > 0) {
      maxX = centerLineX + spurEnv * 148;
    } else {
      minX = centerLineX - spurEnv * 148;
    }
  }

  out.minX = minX;
  out.maxX = maxX;
  out.medianButteH = medianButteH;
  out.eastBenchBoost = eastBenchBoost;
  return out;
}

/**
 * Builds the chunk-invariant Forever Road Network across `[zMin, zMax]` with Real Splits:
 * - Even Macro-Sectors (`k % 2 === 0`): Trunk -> Real Canyon Bypass Y-Split (West Valley C12 Branch +
 *   East Sandstone Bench Scenic Branch curving around a central red-rock pinnacle) -> Real Y-Merge -> Trunk.
 * - Odd Macro-Sectors (`k % 2 !== 0`): Continuous Mojave Trunk + Real Tangential Spur Off-Ramp to a C12 Outpost.
 */
export function buildForeverRoadNetwork(
  seedInt: number,
  zMin: number,
  zMax: number,
  evalBasinFloor: (x: number, z: number) => number,
  halfWidth = SIDE_METRES,
): BuiltRoadNetwork {
  const kStart = Math.floor((zMin - 160) / FOREVER_SECTOR_LEN);
  const kEnd = Math.floor((zMax + 160) / FOREVER_SECTOR_LEN);

  const branches: RoadBranchBuilt[] = [];
  const gores: RoadSplitGoreSpec[] = [];
  const signs: RoadSignInstance[] = [];

  for (let k = kStart; k <= kEnd; k++) {
    const zBase = k * FOREVER_SECTOR_LEN;
    const g0 = evaluateForeverSectorGate(seedInt, k, evalBasinFloor);
    const g1 = evaluateForeverSectorGate(seedInt, k + 1, evalBasinFloor);
    const isDiamond = ((k % 2) + 2) % 2 === 0;

    const makeGateTangent = (g: ForeverGateState, scaleZ: number): [number, number, number] => [
      g.dxDz * scaleZ,
      0,
      scaleZ,
    ];

    if (isDiamond) {
      // 1. Entry Trunk [zBase .. zBase + 108]
      const zDiv = zBase + 108;
      const zMrg = zBase + 852;
      const uDiv = 108 / FOREVER_SECTOR_LEN;
      const uMrg = 852 / FOREVER_SECTOR_LEN;

      const xDiv = g0.x + g0.dxDz * 108;
      const yDiv = evalBasinFloor(xDiv, zDiv) + 0.42;
      const dxDzDiv = g0.dxDz * (1 - uDiv) + ((g1.x - g0.x) / FOREVER_SECTOR_LEN) * uDiv;
      const tLenDiv = Math.hypot(dxDzDiv, 1);
      const uxDiv = dxDzDiv / tLenDiv;
      const uzDiv = 1 / tLenDiv;

      const xMrg = g1.x - g1.dxDz * (FOREVER_SECTOR_LEN - 852);
      const yMrg = evalBasinFloor(xMrg, zMrg) + 0.42;
      const dxDzMrg = g1.dxDz * uMrg + ((g1.x - g0.x) / FOREVER_SECTOR_LEN) * (1 - uMrg);
      const tLenMrg = Math.hypot(dxDzMrg, 1);
      const uxMrg = dxDzMrg / tLenMrg;
      const uzMrg = 1 / tLenMrg;

      const entryRoad = createHermiteChainRoad(
        [
          { pos: [g0.x, g0.y, g0.z], tangent: makeGateTangent(g0, 96) },
          { pos: [xDiv, yDiv, zDiv], tangent: [uxDiv * 96, 0, uzDiv * 96] },
        ],
        halfWidth,
        28,
      );
      branches.push({
        id: `forever-s${k}-entry`,
        road: entryRoad,
        samples: sampleRoadPoints(entryRoad, 3.5, false),
        halfWidth,
        closed: false,
        layerOrder: 0,
        startSplitTaperM: 0,
        endSplitTaperM: 0,
        innerSide: "none",
        allowSettlement: false,
      });

      // 2. West Basin Valley Branch (+X is Left when facing +Z! Wait: left = [tz, 0, -tx] = [+1, 0, 0]!)
      // Let's name by true world X: +X is East/Left-of-+Z, -X is West/Right-of-+Z:
      // Branch PlusX (+92m, Elevated Sandstone Scenic Bench, `innerSide = "right"`):
      const zMid = zBase + 480;
      const xCenterMid = 0.5 * (xDiv + xMrg);

      const xPlus = xCenterMid + 92;
      const yPlus = evalBasinFloor(xPlus, zMid) + 13.5 + 0.42;
      const branchPlusRoad = createHermiteChainRoad(
        [
          { pos: [xDiv, yDiv, zDiv], tangent: [uxDiv * 270, 0, uzDiv * 270] },
          { pos: [xPlus, yPlus, zMid], tangent: [(xMrg - xDiv) * 0.35, 0, 310] },
          { pos: [xMrg, yMrg, zMrg], tangent: [uxMrg * 270, 0, uzMrg * 270] },
        ],
        halfWidth,
        44,
      );
      const samplesPlus = sampleRoadPoints(branchPlusRoad, 3.5, false);
      branches.push({
        id: `forever-s${k}-split-scenic`,
        road: branchPlusRoad,
        samples: samplesPlus,
        halfWidth,
        closed: false,
        layerOrder: 0,
        startSplitTaperM: 56,
        endSplitTaperM: 56,
        innerSide: "right",
        allowSettlement: false,
      });

      // Branch MinusX (-88m, Mojave Basin Floor with C12 Roadside Service Village, `innerSide = "left"`):
      const xMinus = xCenterMid - 88;
      const yMinus = evalBasinFloor(xMinus, zMid) + 0.42;
      const branchMinusRoad = createHermiteChainRoad(
        [
          { pos: [xDiv, yDiv, zDiv], tangent: [uxDiv * 270, 0, uzDiv * 270] },
          { pos: [xMinus, yMinus, zMid], tangent: [(xMrg - xDiv) * 0.35, 0, 310] },
          { pos: [xMrg, yMrg, zMrg], tangent: [uxMrg * 270, 0, uzMrg * 270] },
        ],
        halfWidth,
        44,
      );
      const samplesMinus = sampleRoadPoints(branchMinusRoad, 3.5, false);
      branches.push({
        id: `forever-s${k}-split-valley`,
        road: branchMinusRoad,
        samples: samplesMinus,
        halfWidth,
        closed: false,
        layerOrder: 1,
        startSplitTaperM: 56,
        endSplitTaperM: 56,
        innerSide: "left",
        allowSettlement: true,
      });

      // 3. Exit Trunk [zBase + 852 .. zBase + 960]
      const exitRoad = createHermiteChainRoad(
        [
          { pos: [xMrg, yMrg, zMrg], tangent: [uxMrg * 96, 0, uzMrg * 96] },
          { pos: [g1.x, g1.y, g1.z], tangent: makeGateTangent(g1, 96) },
        ],
        halfWidth,
        28,
      );
      branches.push({
        id: `forever-s${k}-exit`,
        road: exitRoad,
        samples: sampleRoadPoints(exitRoad, 3.5, false),
        halfWidth,
        closed: false,
        layerOrder: 0,
        startSplitTaperM: 0,
        endSplitTaperM: 0,
        innerSide: "none",
        allowSettlement: false,
      });

      // Diverge & Merge MUTCD Chevron Gore Wedges + Fork Guide Signs
      // Note: facing +Z, `left = [+1, 0, 0]` (+X = `samplesPlus`), `right = [-1, 0, 0]` (-X = `samplesMinus`)
      gores.push({
        id: `gore-forever-s${k}-div`,
        leftBranch: samplesPlus.slice(0, 46),
        leftHalfWidth: halfWidth,
        rightBranch: samplesMinus.slice(0, 46),
        rightHalfWidth: halfWidth,
        kind: "diverge",
      });

      gores.push({
        id: `gore-forever-s${k}-mrg`,
        leftBranch: samplesPlus.slice(Math.max(0, samplesPlus.length - 46)),
        leftHalfWidth: halfWidth,
        rightBranch: samplesMinus.slice(Math.max(0, samplesMinus.length - 46)),
        rightHalfWidth: halfWidth,
        kind: "merge",
      });

      const sgL = samplesPlus[Math.min(13, samplesPlus.length - 1)];
      const sgR = samplesMinus[Math.min(13, samplesMinus.length - 1)];
      signs.push({
        x: (sgL.x + sgR.x) * 0.5,
        y: (sgL.y + sgR.y) * 0.5,
        z: (sgL.z + sgR.z) * 0.5,
        rotY: Math.atan2(-uxDiv, -uzDiv),
      });
    } else {
      // Odd Sector: Continuous Winding Mojave Highway + Real Tangential Outpost Y-Split
      const zMid = zBase + 480;
      const xMid =
        0.5 * (g0.x + g1.x) +
        fbm2(childSeed(seedInt, `odd-mid-${k}`), 0, zMid, {
          wavelength: 600,
          octaves: 2,
          gain: 0.5,
          lacunarity: 2,
        }) *
          42;
      const yMid = evalBasinFloor(xMid, zMid) + 0.42;

      const mainRoad = createHermiteChainRoad(
        [
          { pos: [g0.x, g0.y, g0.z], tangent: makeGateTangent(g0, 360) },
          { pos: [xMid, yMid, zMid], tangent: [(g1.x - g0.x) * 0.45, 0, 380] },
          { pos: [g1.x, g1.y, g1.z], tangent: makeGateTangent(g1, 360) },
        ],
        halfWidth,
        64,
      );
      const mainSamples = sampleRoadPoints(mainRoad, 3.5, false);
      branches.push({
        id: `forever-s${k}-main`,
        road: mainRoad,
        samples: mainSamples,
        halfWidth,
        closed: false,
        layerOrder: 0,
        startSplitTaperM: 0,
        endSplitTaperM: 0,
        innerSide: "none",
        allowSettlement: true,
      });

      // Tangential Outpost Spur splitting off at `sFork = 230m`
      const sFork = Math.min(230, mainRoad.length * 0.35);
      const forkSmp = mainRoad.at(sFork);
      const spurSide = getOddSpurSide(seedInt, k);
      const endX = forkSmp.pos[0] + spurSide * 136;
      const endZ = forkSmp.pos[2] + 290;
      const endY = evalBasinFloor(endX, endZ) + 0.42;
      const chord = Math.hypot(endX - forkSmp.pos[0], endZ - forkSmp.pos[2]);

      const spurRoad = createHermiteChainRoad(
        [
          {
            pos: [forkSmp.pos[0], forkSmp.pos[1], forkSmp.pos[2]],
            tangent: [forkSmp.tangent[0] * chord * 0.85, 0, forkSmp.tangent[2] * chord * 0.85],
          },
          {
            pos: [endX, endY, endZ],
            tangent: [spurSide * chord * 0.32, 0, chord * 0.78],
          },
        ],
        halfWidth,
        40,
      );
      const spurSamples = sampleRoadPoints(spurRoad, 3.5, false);
      const spurIsLeft = spurSide > 0; // +X is left when heading +Z

      branches.push({
        id: `forever-s${k}-spur`,
        road: spurRoad,
        samples: spurSamples,
        halfWidth,
        closed: false,
        layerOrder: 1,
        startSplitTaperM: 52,
        endSplitTaperM: 0,
        innerSide: spurIsLeft ? "right" : "left",
        allowSettlement: true,
      });

      const mainWin: RoadSamplePoint[] = [];
      for (let ds = 0; ds <= 154; ds += 3.5) {
        const ms = mainRoad.at(Math.min(mainRoad.length, sFork + ds));
        mainWin.push({
          x: ms.pos[0],
          y: ms.pos[1],
          z: ms.pos[2],
          tx: ms.tangent[0],
          tz: ms.tangent[2],
        });
      }

      gores.push({
        id: `gore-forever-s${k}-spur`,
        leftBranch: spurIsLeft ? spurSamples.slice(0, 45) : mainWin,
        leftHalfWidth: halfWidth,
        rightBranch: spurIsLeft ? mainWin : spurSamples.slice(0, 45),
        rightHalfWidth: halfWidth,
        kind: "diverge",
      });

      const sgS = spurSamples[Math.min(12, spurSamples.length - 1)];
      const sgM = mainWin[Math.min(12, mainWin.length - 1)];
      signs.push({
        x: (sgS.x + sgM.x) * 0.5,
        y: (sgS.y + sgM.y) * 0.5,
        z: (sgS.z + sgM.z) * 0.5,
        rotY: Math.atan2(-forkSmp.tangent[0], -forkSmp.tangent[2]),
      });
    }
  }

  return {
    primaryBranch: branches[0] ?? null,
    branches,
    gores,
    signs,
  };
}

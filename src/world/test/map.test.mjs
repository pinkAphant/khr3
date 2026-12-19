import test from "node:test";
import assert from "node:assert/strict";
import {
  CHUNK_SEGMENTS,
  CHUNK_SIZE,
  FlatSpatialGrid,
  ISLAND_CHUNK_SEGMENTS,
  ISLAND_CHUNK_SIZE,
  ISLAND_DIAMETER,
  buildForeverRoadNetwork,
  buildIslandRingNetwork,
  buildMultiRoadSpatialIndex,
  createHermiteChainRoad,
  createPeriodicSplineRoad,
  evaluateDesertBasinFloorFast,
  evaluateForeverCorridor,
  evaluateForeverSectorGate,
  evaluateIslandGeologyFast,
  evaluateWildLand,
  evaluateWildLandFast,
  generateDefaultRoadNodes,
  generateIslandRingNodes2D,
  getSeedBank,
  ISLAND_CAMERA_PRESETS,
} from "../dist/index.js";

const SEEDS = [42, 1337, 90901];
const DEG = Math.PI / 180;
const SLOPE_LOW = Math.tan(2.9 * DEG);
const SLOPE_MID = Math.tan(5.7 * DEG);

function slopeTable(seed, step, radius = 2400) {
  const bank = getSeedBank(seed);
  const out = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };
  const R = Math.floor(radius / step) * step;
  const N = Math.floor((2 * R) / step) + 1;
  const heights = new Float32Array(N * N);
  const desert = new Uint8Array(N * N);
  const land = new Uint8Array(N * N);
  let landCells = 0;
  let desertCells = 0;
  for (let j = 0; j < N; j++) {
    for (let i = 0; i < N; i++) {
      const x = -R + i * step;
      const z = -R + j * step;
      evaluateIslandGeologyFast(bank, x, z, out);
      const k = j * N + i;
      heights[k] = out.h;
      land[k] = out.h > 0 ? 1 : 0;
      desert[k] = out.desert > 0.5 ? 1 : 0;
      if (land[k]) {
        landCells++;
        if (desert[k]) desertCells++;
      }
    }
  }
  const slopes = [];
  let lowNonDesert = 0, lowDesert = 0, midNonDesert = 0, midDesert = 0;
  let nonDesertCells = 0, desertSlopeCells = 0;
  for (let j = 1; j < N - 1; j++) {
    for (let i = 1; i < N - 1; i++) {
      const k = j * N + i;
      if (!land[k]) continue;
      const dx = (heights[k + 1] - heights[k - 1]) / (2 * step);
      const dz = (heights[(j + 1) * N + i] - heights[(j - 1) * N + i]) / (2 * step);
      const slope = Math.hypot(dx, dz);
      slopes.push(slope);
      if (desert[k]) {
        desertSlopeCells++;
        if (slope < SLOPE_LOW) lowDesert++;
        if (slope < SLOPE_MID) midDesert++;
      } else {
        nonDesertCells++;
        if (slope < SLOPE_LOW) lowNonDesert++;
        if (slope < SLOPE_MID) midNonDesert++;
      }
    }
  }
  slopes.sort((a, b) => a - b);
  return {
    verts: N * N,
    areaKm2: (landCells * step * step) / 1e6,
    desertShare: desertCells / landCells,
    lowNonDesert: lowNonDesert / nonDesertCells,
    lowDesert: lowDesert / desertSlopeCells,
    lowAll: (lowNonDesert + lowDesert) / slopes.length,
    midNonDesert: midNonDesert / nonDesertCells,
    midDesert: midDesert / desertSlopeCells,
    median: slopes[slopes.length >> 1],
    p90: slopes[Math.floor(slopes.length * 0.9)],
  };
}

test("island geology three-seed slope table matches the measured acceptance bands", () => {
  for (const seed of SEEDS) {
    const t = slopeTable(seed, 5);
    assert.ok(t.areaKm2 > 15.2 && t.areaKm2 < 15.8, `seed ${seed} land area ${t.areaKm2.toFixed(2)} km²`);
    assert.ok(t.desertShare > 0.24 && t.desertShare < 0.29, `seed ${seed} desert share ${(t.desertShare * 100).toFixed(1)}%`);
    assert.ok(t.lowNonDesert > 0.06 && t.lowNonDesert < 0.11, `seed ${seed} <2.9° non-desert ${(t.lowNonDesert * 100).toFixed(1)}%`);
    assert.ok(t.lowDesert > 0.66 && t.lowDesert < 0.76, `seed ${seed} <2.9° desert ${(t.lowDesert * 100).toFixed(1)}%`);
    assert.ok(t.lowAll > 0.23 && t.lowAll < 0.28, `seed ${seed} <2.9° all ${(t.lowAll * 100).toFixed(1)}%`);
    assert.ok(t.midNonDesert > 0.33 && t.midNonDesert < 0.40, `seed ${seed} <5.7° non-desert ${(t.midNonDesert * 100).toFixed(1)}%`);
    assert.ok(t.midDesert > 0.78 && t.midDesert < 0.86, `seed ${seed} <5.7° desert ${(t.midDesert * 100).toFixed(1)}%`);
    assert.ok(t.median > 0.09 && t.median < 0.115, `seed ${seed} median slope ${t.median.toFixed(3)}`);
    assert.ok(t.p90 > 0.6 && t.p90 < 0.7, `seed ${seed} p90 slope ${t.p90.toFixed(3)}`);
  }
});

test("island slope distribution is grid-independent between 5 m chunks and 14.58 m island chunks", () => {
  const fine = slopeTable(42, 5);
  const coarse = slopeTable(42, ISLAND_CHUNK_SIZE / ISLAND_CHUNK_SEGMENTS);
  assert.ok(Math.abs(fine.median - coarse.median) < 0.01, `median ${fine.median} vs ${coarse.median}`);
  assert.ok(Math.abs(fine.p90 - coarse.p90) < 0.03, `p90 ${fine.p90} vs ${coarse.p90}`);
  assert.ok(fine.verts / coarse.verts > 8 && fine.verts / coarse.verts < 9);
});

test("island geology is deterministic per seed and distinct across seeds", () => {
  const a = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };
  const b = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };
  const c = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };
  const bank = getSeedBank(42);
  let differs = 0;
  for (let i = 0; i < 60; i++) {
    const x = -2200 + ((i * 731) % 4400);
    const z = -2200 + ((i * 1279) % 4400);
    evaluateIslandGeologyFast(bank, x, z, a);
    evaluateIslandGeologyFast(bank, x, z, b);
    evaluateIslandGeologyFast(getSeedBank(1337), x, z, c);
    assert.deepEqual(a, b);
    for (const key of ["h", "desert", "oasis", "lake", "snow"]) {
      assert.ok(Number.isFinite(a[key]), `non-finite ${key}`);
    }
    for (const key of ["desert", "oasis", "lake", "snow"]) {
      assert.ok(a[key] >= 0 && a[key] <= 1, `${key} out of [0,1]: ${a[key]}`);
    }
    if (Math.abs(a.h - c.h) > 1e-6) differs++;
  }
  assert.ok(differs > 0, "different seeds must produce different geology");
});

test("island ring road stays on the ring and builds deterministically", () => {
  const nodes = generateIslandRingNodes2D(42);
  assert.ok(nodes.length >= 18);
  for (const p of nodes) {
    const r = Math.hypot(p.x, p.z);
    assert.ok(r > 1350 && r < 1850, `ring node radius ${r.toFixed(0)}`);
  }
  const evalH = (x, z) => evaluateWildLand(42, "island", x, z);
  const net = buildIslandRingNetwork(nodes, evalH);
  assert.equal(net.primaryBranch?.closed, true);
  assert.equal(net.branches.length, 4);
  assert.ok(net.primaryBranch.samples.length > 1000);
  assert.ok(net.primaryBranch.road.length > 8000 && net.primaryBranch.road.length < 12000);
  for (const s of net.primaryBranch.samples) {
    const r = Math.hypot(s.x, s.z);
    assert.ok(r > 1350 && r < 1850, `ring sample radius ${r.toFixed(0)}`);
    assert.ok(s.y > 7, `ring sample must ride proud of sea level, got ${s.y}`);
  }
  const net2 = buildIslandRingNetwork(generateIslandRingNodes2D(42), evalH);
  assert.deepEqual(
    net2.branches.map((b) => [b.id, b.samples.length]),
    net.branches.map((b) => [b.id, b.samples.length]),
  );
  assert.equal(net2.primaryBranch.road.length, net.primaryBranch.road.length);
});

test("periodic spline road is closed, exact at its knots and deterministic", () => {
  const nodes = generateIslandRingNodes2D(77);
  const pts = nodes.map((p) => [p.x, 30, p.z]);
  const road = createPeriodicSplineRoad(pts, 3);
  assert.ok(road.length > 8000);
  for (const s of [0, 17.5, road.length * 0.25, road.length * 0.5, road.length - 0.001]) {
    const p0 = road.at(s).pos;
    const p1 = road.at(s + road.length).pos;
    for (let k = 0; k < 3; k++) assert.ok(Math.abs(p0[k] - p1[k]) < 1e-6);
  }
  const a = road.at(1234.5);
  const b = createPeriodicSplineRoad(pts, 3).at(1234.5);
  assert.deepEqual(a.pos, b.pos);
  assert.deepEqual(a.tangent, b.tangent);
  for (const key of ["pos", "tangent", "left"]) {
    for (const v of a[key]) assert.ok(Number.isFinite(v));
  }
});

test("terrain field constants, topology dispatch and Forever road evaluation", () => {
  assert.equal(ISLAND_DIAMETER, 4500);
  assert.equal(ISLAND_CHUNK_SIZE, 1400);
  assert.equal(ISLAND_CHUNK_SEGMENTS, 96);
  assert.equal(CHUNK_SIZE, 320);
  assert.equal(CHUNK_SEGMENTS, 64);
  assert.equal(CHUNK_SIZE / CHUNK_SEGMENTS, 5);
  assert.ok(ISLAND_CAMERA_PRESETS.overview);

  const bank = getSeedBank(42);
  const out = { h: 0, desert: 0, oasis: 0, lake: 0, snow: 0 };
  for (const [x, z] of [[0, 0], [900, 500], [-880, 360], [1600, -200], [-300, -700]]) {
    evaluateIslandGeologyFast(bank, x, z, out);
    assert.equal(evaluateWildLandFast(bank, "island", x, z), out.h);
  }
  for (const mode of ["island", "highway", "racetrack", "c12"]) {
    const h = evaluateWildLand(42, mode, 120, -80);
    assert.ok(Number.isFinite(h), `${mode} height must be finite`);
    assert.ok(evaluateWildLand(42, mode, 120, -80) === h, `${mode} deterministic`);
  }
  assert.ok(generateDefaultRoadNodes(42, "island").length >= 18);
  assert.equal(generateDefaultRoadNodes(42, "racetrack").length, 12);
  assert.equal(generateDefaultRoadNodes(42, "c12").length, 4);

  const gate0 = evaluateForeverSectorGate(42, 0, (x, z) => evaluateDesertBasinFloorFast(bank, x, z));
  assert.equal(gate0.x, 0);
  assert.equal(gate0.dxDz, 0);
  const corridor = evaluateForeverCorridor(42, 40, 480, (x, z) => evaluateDesertBasinFloorFast(bank, x, z));
  assert.ok(corridor.maxX > corridor.minX);
  const forever = buildForeverRoadNetwork(42, 0, 960, (x, z) => evaluateDesertBasinFloorFast(bank, x, z));
  assert.ok(forever.branches.length >= 4);
  assert.ok(forever.branches.every((b) => b.samples.length >= 2));
  const again = buildForeverRoadNetwork(42, 0, 960, (x, z) => evaluateDesertBasinFloorFast(bank, x, z));
  assert.deepEqual(
    again.branches.map((b) => [b.id, b.samples.length]),
    forever.branches.map((b) => [b.id, b.samples.length]),
  );
});

test("spatial hash grows beyond its initial capacity without losing cells", () => {
  const grid = new FlatSpatialGrid(10, 32, 1);
  for (let i = 0; i < 200; i++) grid.insertCell(i * 1000, -i * 1000, i);
  for (let i = 0; i < 200; i++) {
    const ptr = grid.getHead(i * 1000, -i * 1000);
    assert.notEqual(ptr, -1);
    assert.equal(grid.getItem(ptr), i);
  }
  assert.throws(() => new FlatSpatialGrid(0), RangeError);
});

test("multi-road spatial queries do not alias large road or sample identifiers", () => {
  const roads = Array.from({ length: 4097 }, (_, i) => ({
    closed: false,
    road: {
      halfWidth: 3,
      length: 10,
      at: (s) => ({ s, pos: [i * 20 + s, 0, 0], tangent: [1, 0, 0], left: [0, 0, -1] }),
    },
  }));
  const index = buildMultiRoadSpatialIndex(roads, 0);
  const hit = index.nearest(4096 * 20 + 5, 0, {});
  assert.ok(hit);
  assert.equal(hit.rawDist, 0);
  assert.equal(hit.sdf, -3);
});

test("public spline builders reject malformed input instead of returning NaN roads", () => {
  assert.throws(() => createPeriodicSplineRoad([], 3), RangeError);
  assert.throws(() => createPeriodicSplineRoad([[0, 0, 0]], 3), RangeError);
  assert.throws(() => createPeriodicSplineRoad([[0, 0, 0], [10, 0, 0]], 3), RangeError);
  assert.throws(() => createHermiteChainRoad([], 3), RangeError);
  assert.throws(() => createHermiteChainRoad([{ pos: [0, 0, 0], tangent: [1, 0, 0] }], 3), RangeError);
  assert.throws(() => createPeriodicSplineRoad([[0, 0, 0], [10, 0, 0], [0, 0, 10]], 0), RangeError);
  const road = createPeriodicSplineRoad([[0, 0, 0], [10, 0, 0], [0, 0, 10]], 3);
  assert.throws(() => road.at(Number.NaN), RangeError);
  assert.throws(() => evaluateWildLand(42, "planet", 0, 0), RangeError);
  assert.throws(() => evaluateWildLand(42, "island", Number.NaN, 0), RangeError);
  assert.throws(() => generateDefaultRoadNodes(42, "planet"), RangeError);
});

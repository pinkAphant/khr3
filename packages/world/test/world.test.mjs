import test from "node:test";
import assert from "node:assert/strict";
import {
  makeTerrain,
  terrainSurface,
  height,
  terrainNormal,
  terrainMesh,
  canPlaceOnTerrain,
  sampleRapierHeightfield,
  gradeTerrainAlongRoad,
  gradeTerrainUnderFootprint,
} from "../dist/index.js";
import { connectRoad } from "../../roads/dist/index.js";

test("1. makeTerrain triangle surface hit, diagonal interpolation, and unit upward normal", () => {
  const tile = makeTerrain(42, {
    originX: 100,
    originZ: -20,
    columns: 5,
    rows: 3,
    spacing: 2,
    amplitude: 0,
  });
  tile.heights[1 * tile.columns + 2] = 4;
  assert.equal(terrainSurface(tile, 104, -18).height, 4);
  assert.equal(height(tile, 103, -18), 2);
  const n = terrainNormal(tile, 103, -18);
  assert.ok(n[1] > 0 && Math.abs(Math.hypot(n[0], n[1], n[2]) - 1) < 1e-6);
});

test("2. canPlaceOnTerrain detects interior depression even when all four footprint corners are level", () => {
  const ground = makeTerrain(1, {
    originX: 0,
    originZ: 0,
    columns: 5,
    rows: 5,
    spacing: 1,
    amplitude: 0,
  });
  const footprint = [[0, 0], [4, 0], [4, 4], [0, 4]];
  const limits = { maxSlope: Math.PI / 12, maxElevationDifference: 0.25 };
  assert.equal(canPlaceOnTerrain(ground, footprint, limits), true);

  ground.heights[2 * ground.columns + 2] = -1;
  assert.equal(canPlaceOnTerrain(ground, footprint, limits), false);
});

test("3. terrainMesh buffers and Rapier column-major heightfield transpose", () => {
  const tile = makeTerrain(9, {
    originX: -4,
    originZ: 8,
    columns: 4,
    rows: 3,
    spacing: 2,
    amplitude: 5,
  });
  const mesh = terrainMesh(tile);
  assert.equal(mesh.positions.length, 4 * 3 * 3);
  assert.equal(mesh.indices.length, 6 * 3 * 2);
  assert.equal(mesh.faceNormals.length, mesh.indices.length);

  const rapierHeights = sampleRapierHeightfield(tile);
  for (let r = 0; r < tile.rows; r++) {
    for (let c = 0; c < tile.columns; c++) {
      assert.equal(rapierHeights[c * tile.rows + r], tile.heights[r * tile.columns + c]);
    }
  }
});

test("4. gradeTerrainAlongRoad seals terrain tightly beneath curved banked @khr3/roads pavement with zero diagonal poke-through", () => {
  const tile = makeTerrain(77, {
    originX: -40,
    originZ: -10,
    columns: 41,
    rows: 51,
    spacing: 2,
    amplitude: 12,
    wavelength: 32,
  });
  const road = connectRoad(
    [[-3.5, 4, 0], [3.5, 4, 0]],
    [[10.5, 6, 80], [17.5, 6.4, 80]],
    { maxGrade: 0.08 },
  );
  const touched = gradeTerrainAlongRoad(tile, road, {
    shoulderWidth: 6,
    clearance: 0.06,
    maxEmbankmentSlope: 0.5,
  });
  assert.ok(touched > 0);

  // Sample 150 points across the carriageway (left edge, centerline, right edge):
  // interpolated heightfield triangle elevation must never poke above the pavement surface
  for (let i = 1; i < 50; i++) {
    const s = (road.length * i) / 50;
    const sec = road.at(s);
    for (const frac of [-0.9, 0, 0.9]) {
      const lat = sec.halfWidth * frac;
      const px = sec.pos[0] + sec.left[0] * lat;
      const pz = sec.pos[2] + sec.left[2] * lat;
      const pavementY = sec.pos[1] + lat * Math.tan(sec.bank);
      const groundY = height(tile, px, pz);
      assert.ok(
        groundY <= pavementY + 1e-3,
        `Terrain poked through road at s=${s.toFixed(1)}, lat=${lat.toFixed(2)}: ground=${groundY.toFixed(4)} > pavement=${pavementY.toFixed(4)}`,
      );
    }
  }
});

test("5. gradeTerrainUnderFootprint levels a 30-degree rotated C12 pad across cell diagonals so canPlaceOnTerrain passes at zero slope", () => {
  const tile = makeTerrain(19, {
    originX: -32,
    originZ: -32,
    columns: 33,
    rows: 33,
    spacing: 2,
    amplitude: 14,
    wavelength: 28,
  });
  // 6 m x 9 m C12 footprint rotated by 30 degrees (yaw12 = 1)
  const theta = Math.PI / 6;
  const c = Math.cos(theta), s = Math.sin(theta);
  const localCorners = [[-3, -4.5], [3, -4.5], [3, 4.5], [-3, 4.5]];
  const rotatedFootprint = localCorners.map(([lx, lz]) => [lx * c + lz * s, -lx * s + lz * c]);

  // Before grading, hilly terrain fails placement
  assert.equal(
    canPlaceOnTerrain(tile, rotatedFootprint, { maxSlope: 1e-4, maxElevationDifference: 1e-4 }),
    false,
  );

  const touched = gradeTerrainUnderFootprint(tile, rotatedFootprint, 3.5, {
    shoulderWidth: 6,
    maxEmbankmentSlope: 0.5,
  });
  assert.ok(touched > 0);

  // After grading with cell-diagonal apron + C^2 angle-of-repose embankment, EVERY clipped triangle is strictly flat at y = 3.5
  assert.equal(
    canPlaceOnTerrain(tile, rotatedFootprint, { maxSlope: 1e-6, maxElevationDifference: 1e-5 }),
    true,
  );
  assert.ok(Math.abs(height(tile, 0, 0) - 3.5) < 1e-6);
});

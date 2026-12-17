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
} from "../dist/index.js";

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

import test from "node:test";
import assert from "node:assert/strict";
import {
  connectRoad,
  connectBranch,
  connectCrossing,
  buildRoadNetwork,
  roadFromPoints,
  growRoad,
  maxGrade,
} from "../dist/index.js";

test("1. connectRoad enforces terminal seam geometry, grade limits, and signed edge distances", () => {
  const road = connectRoad(
    [[-3, 0, 0], [3, 0, 0]],
    [[-3, 2, 100], [3, 2, 100]],
    { maxGrade: 0.08, step: 0.5 },
  );
  assert.ok(Math.abs(road.length - 100) < 1e-6);
  assert.ok(Math.abs(road.closestPoint(9, 50).s - 50) < 1e-3);
  assert.ok(Math.abs(road.distanceToEdge(9, 50) - 6) < 1e-3);
  assert.equal(road.contains(0, 50), true);
  assert.ok(road.distanceToEdge(0, 50) < 0);
});

test("2. connectBranch T-junction, at-grade 4-way crossing, and grade-separated overpass", () => {
  const host = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
  const link = connectBranch(host, "left", 47, 53, [[60, 0, 53], [60, 0, 47]]);
  const tNet = buildRoadNetwork([host, link.branch], [link]);
  assert.equal(tNet.reachable(host).has(link.branch), true);
  assert.ok(tNet.positions.length > 0 && tNet.indices.length > 0);

  const eastAtGrade = connectRoad([[-50, 0, 53], [-50, 0, 47]], [[50, 0, 53], [50, 0, 47]]);
  const crossing = connectCrossing(host, eastAtGrade);
  const crossNet = buildRoadNetwork([host, eastAtGrade], [crossing]);
  assert.deepEqual(crossNet.heightsAt(0, 50).map(h => Math.round(h)), [0]);

  const bridge = connectRoad([[-50, 6, 53], [-50, 6, 47]], [[50, 6, 53], [50, 6, 47]]);
  const overpass = buildRoadNetwork([host, bridge]);
  assert.deepEqual(overpass.heightsAt(0, 50).map(h => Math.round(h)), [0, 6]);
  assert.equal(overpass.reachable(host).has(bridge), false);
});

test("3. roadFromPoints closed loop and growRoad maxGrade bound", () => {
  const loop = roadFromPoints(
    [[0, 0, 0], [20, 0, 20], [0, 0, 40], [-20, 0, 20], [0, 0, 0]],
    3,
    1,
  );
  assert.equal(loop.closed, true);
  assert.deepEqual(loop.at(0).tangent, loop.at(loop.length).tangent);

  const grown = growRoad(7, {
    length: 120,
    halfWidth: 3,
    controlSpacing: 20,
    maxTurn: 0.3,
    maxGrade: 0.08,
    hilliness: 15,
  });
  assert.ok(maxGrade(grown) <= 0.08 + 1e-6);
});

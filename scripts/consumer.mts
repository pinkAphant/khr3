import assert from 'node:assert/strict';
import { packJsonToGlb, parseGlbJson } from '@khr3/core';
import { KhrAssembly, useKhrGlb } from '@khr3/core/react';
import { fromInt, toFloat, applyBlueprint, createPlacementIndex, latticePose, previewPlacement, removePiece, worldSockets,
  placePiece, poseToJSON, poseFromJSON, poseEq, type PieceKind } from '@khr3/core/c12';
import { connectRoad, buildRoadNetwork, connectCrossing } from '@khr3/core/roads';
import { makeTerrain, sampleRapierHeightfield, terrainSurface, terrainMesh, canPlaceOnTerrain } from '@khr3/core/world';
import RAPIER from '@dimforge/rapier3d-compat';

const scene = { asset: { version: '2.0' }, scenes: [{ nodes: [0] }], nodes: [{ name: 'root' }] };
assert.deepEqual(parseGlbJson(packJsonToGlb(scene)), scene);
assert.equal(typeof KhrAssembly, 'function');
assert.equal(typeof useKhrGlb, 'function');
assert.equal(toFloat(fromInt(-3)), -3);
const base = { id: 'base', kind: 'FoundationSquare', pose: latticePose(0, 0) } as const;
const layout = createPlacementIndex();
assert.ok(applyBlueprint(layout, [base]).ok);
const wall = previewPlacement(layout, 'Wall', worldSockets(base.kind, base.pose)[0]);
assert.ok(wall.ok);
const panel = { id: 'panel', kind: 'Wall', pose: wall.pose } as const;
assert.equal(applyBlueprint(layout, [panel, { ...panel, id: 'overlap' }]).ok, false);
assert.ok(applyBlueprint(layout, [panel]).ok);
const removal = removePiece(layout, base.id);
assert.ok(removal.ok);
assert.deepEqual(removal.unsupported.map(piece => piece.id), ['panel']);
// Three storeys at every C12 orientation, round-trip poses and remove support.
for (let yaw = 0; yaw < 12; yaw++) {
  const tower = createPlacementIndex();
  let slab = { id: 'pad', kind: 'FoundationSquare' as PieceKind, pose: latticePose(0, 0, yaw) };
  assert.ok(placePiece(tower, slab).ok);
  for (let storey = 0; storey < 3; storey++) {
    const edge = worldSockets(slab.kind, slab.pose).find(s => s.kind === 'edge')!;
    const wall = previewPlacement(tower, 'Wall', edge);
    assert.ok(wall.ok);
    assert.ok(placePiece(tower, { id: 'wall' + storey, kind: 'Wall', pose: wall.pose }).ok);
    const top = worldSockets(slab.kind, slab.pose).find(s => s.kind === 'top')!;
    const floor = previewPlacement(tower, 'Floor', top);
    assert.ok(floor.ok);
    assert.ok(poseEq(floor.pose, poseFromJSON(JSON.parse(JSON.stringify(poseToJSON(floor.pose))))));
    slab = { id: 'floor' + storey, kind: 'Floor', pose: floor.pose };
    assert.ok(placePiece(tower, slab).ok);
  }
  const before = tower.pieces.length;
  assert.equal(applyBlueprint(tower, [{ ...slab, id: 'duplicate-position' }]).ok, false);
  assert.equal(tower.pieces.length, before, 'failed blueprint mutated the structure');
  const collapse = removePiece(tower, 'pad');
  assert.ok(collapse.ok);
  assert.equal(collapse.unsupported.length, 6);
  assert.equal(tower.pieces.length, 0);
}
const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 100], [3, 2, 100]]);
assert.equal(road.distanceToEdge(9, 50), 6);
const banked = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]],
  { bank: t => Math.sin(Math.PI * t) * 0.1 });
assert.ok(Math.abs(banked.at(50).bank - 0.1) < 0.001);
const crossing = connectRoad([[-50, 2, 53], [-50, 2, 47]], [[50, 2, 53], [50, 2, 47]]);
const streets = buildRoadNetwork([road, crossing], [connectCrossing(road, crossing)]);
assert.deepEqual(streets.heightsAt(0, 50), [2]);
assert.ok(streets.reachable(road).has(crossing));
const crossing2 = connectRoad([[-50, 2, 83], [-50, 2, 77]], [[50, 2, 83], [50, 2, 77]]);
const network = buildRoadNetwork([road, crossing, crossing2], [connectCrossing(road, crossing), connectCrossing(road, crossing2)]);
assert.equal(network.reachable(crossing).size, 3);
assert.deepEqual(network.heightsAt(0, 80), [2]);
assert.throws(() => buildRoadNetwork([road, crossing], [connectCrossing(road, crossing), connectCrossing(road, crossing)]));
const bridge = connectRoad([[-3, 8, 0], [3, 8, 0]], [[-3, 8, 100], [3, 8, 100]]);
assert.deepEqual(buildRoadNetwork([road, bridge]).heightsAt(0, 50), [2, 8]);
const terrain = makeTerrain(1, { columns: 3, rows: 2, originX: 0, originZ: 0, spacing: 1 });
assert.equal(terrain.heights.length, 6);
assert.ok(terrain.heights.every(Number.isFinite));
await RAPIER.init();
const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
try {
  terrain.heights.set([0, 1, 3, 2, 5, 1]);
  world.createCollider(RAPIER.ColliderDesc.heightfield(1, 2, sampleRapierHeightfield(terrain),
    { x: 2, y: 1, z: 1 }).setTranslation(1, 0, 0.5));
  world.step();
  for (const x of [0.2, 0.8, 1.2, 1.8]) {
    for (const z of [0.1, 0.5, 0.9]) {
      const ray = new RAPIER.Ray({ x, y: 10, z }, { x: 0, y: -1, z: 0 });
      const hit = world.castRay(ray, 20, false);
      assert.ok(hit);
      assert.ok(Math.abs(10 - hit.timeOfImpact - terrainSurface(terrain, x, z).height) < 1e-5);
    }
  }
  // Generated road collision triangles agree with the public height query at junctions.
  world.createCollider(RAPIER.ColliderDesc.trimesh(network.positions, network.indices));
  world.step();
  for (const [x, z] of [[0, 50], [0, 80], [2, 20], [30, 50], [-30, 80]]) {
    const hit = world.castRay(new RAPIER.Ray({ x, y: 10, z }, { x: 0, y: -1, z: 0 }), 20, false);
    assert.ok(hit);
    assert.ok(Math.abs(10 - hit.timeOfImpact - network.heightsAt(x, z)[0]) < 1e-5);
  }
  const flat = makeTerrain(4, { columns: 17, rows: 13, originX: -8, originZ: -6, spacing: 1, amplitude: 0 });
  const footprint = [[-3, -3], [3, -3], [3, 3], [-3, 3]] as const;
  assert.ok(canPlaceOnTerrain(flat, footprint, { maxSlope: 0.1, maxElevationDifference: 0.2 }));
  flat.heights[6 * 17 + 8] = 2;
  assert.equal(canPlaceOnTerrain(flat, footprint, { maxSlope: 0.1, maxElevationDifference: 0.2 }), false);
  const terrainGeometry = terrainMesh(flat);
  assert.equal(terrainGeometry.indices.length, 16 * 12 * 6);
  assert.ok(terrainGeometry.faceNormals.every(Number.isFinite));
} finally {
  world.free();
}
console.log('Installed KHR3 consumer passed for core, core/react, c12, roads and world.');

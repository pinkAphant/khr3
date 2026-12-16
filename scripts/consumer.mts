import assert from 'node:assert/strict';
import { packJsonToGlb, parseGlbJson } from '@khr3/core';
import { KhrAssembly, useKhrGlb } from '@khr3/core/react';
import { fromInt, toFloat, applyBlueprint, createPlacementIndex, latticePose, previewPlacement, removePiece, worldSockets } from '@khr3/c12';
import { connectRoad, buildRoadNetwork, connectCrossing } from '@khr3/roads';
import { makeTerrain, sampleRapierHeightfield, terrainSurface } from '@khr3/world';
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
const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 100], [3, 2, 100]]);
assert.equal(road.distanceToEdge(9, 50), 6);
const banked = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]],
  { bank: t => Math.sin(Math.PI * t) * 0.1 });
assert.ok(Math.abs(banked.at(50).bank - 0.1) < 0.001);
const crossing = connectRoad([[-50, 2, 53], [-50, 2, 47]], [[50, 2, 53], [50, 2, 47]]);
const streets = buildRoadNetwork([road, crossing], [connectCrossing(road, crossing)]);
assert.deepEqual(streets.heightsAt(0, 50), [2]);
assert.ok(streets.reachable(road).has(crossing));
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
} finally {
  world.free();
}
console.log('Installed KHR3 consumer passed for core, core/react, c12, roads and world.');

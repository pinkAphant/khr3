import test from 'node:test';
import assert from 'node:assert/strict';
import { latticePose, poseEq, poseFromJSON, poseToJSON } from '@khr3/c12';
import { connectRoad } from '@khr3/roads';
import { makeTerrain, height, sampleRapierHeightfield } from '@khr3/world';

test('C12 exact poses survive JSON serialization', () => {
  const pose = latticePose(2, -3, 1);
  const data = JSON.parse(JSON.stringify(poseToJSON(pose)));
  assert.ok(poseEq(poseFromJSON(data), pose));
});

test('straight road clearance follows the documented six metre span', () => {
  const road = connectRoad([[-3,2,0],[3,2,0]], [[-3,2,100],[3,2,100]]);
  assert.ok(Math.abs(road.distanceToEdge(9,50) - 6) < 1e-6);
});

test('terrain edits interpolate in world space and export in column order', () => {
  const tile = makeTerrain(42, {columns:3,rows:2,originX:-2,originZ:4,spacing:2});
  tile.heights.set([0,2,4,6,8,10]);
  assert.equal(height(tile,-1,5),4);
  assert.equal(height(tile,2,6),10);
  assert.throws(() => height(tile,3,6),RangeError);
  assert.deepEqual([...sampleRapierHeightfield(tile)], [0,6,2,8,4,10]);
});

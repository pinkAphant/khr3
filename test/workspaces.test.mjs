import test from 'node:test';
import assert from 'node:assert/strict';
import { latticePose, poseEq, poseFromJSON, poseToJSON,
  createPlacementIndex, placePiece, previewPlacement, worldSockets, edgeSpan,
  vEq, vToFloat, yawForward, vAdd, vScale, fromInt, removePiece } from '@khr3/c12';
import { connectRoad, growRoad } from '@khr3/roads';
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

test('Street pads snap exactly and meet spline terminals at all twelve yaws', () => {
  for (let yaw=0; yaw<12; yaw++) {
    const index = createPlacementIndex();
    const pose = latticePose(3,-5,yaw,8);
    assert.ok(placePiece(index,{id:'a',kind:'Street',pose}).ok);
    assert.equal(placePiece(index,{id:'duplicate',kind:'Street',pose}).ok,false);
    const edges = worldSockets('Street',pose);
    assert.equal(edges.length,4);
    const next = previewPlacement(index,'Street',edges[0],2);
    assert.ok(next.ok);
    assert.ok(placePiece(index,{id:'b',kind:'Street',pose:next.pose}).ok);
    const [out,,shared] = worldSockets('Street',next.pose);
    assert.ok(vEq(shared.mid,edges[0].mid));
    assert.deepEqual(edgeSpan(shared,true),edgeSpan(edges[0]));
    const direction = yawForward(yaw);
    const far = {pos:vAdd(next.pose.pos,vScale(direction,fromInt(33))),yaw};
    const incoming = worldSockets('Street',far)[2];
    const start = edgeSpan(out), end = edgeSpan(incoming,true);
    const road = connectRoad(start,end);
    assert.deepEqual(road.at(0).edges,start);
    assert.deepEqual(road.at(road.length).edges,end);
    assert.ok(Math.abs(road.length-30)<1e-9);
    assert.ok(Math.abs(road.at(0).halfWidth-1.5)<1e-10);
    assert.equal(road.at(0).pos[1],2);
    const forward = vToFloat(direction);
    for (const s of [0,road.length])
      road.at(s).tangent.forEach((v,i)=>assert.ok(Math.abs(v-forward[i])<1e-10));
    assert.deepEqual(removePiece(index,'a').unsupported,[]);
    assert.equal(index.pieces[0].id,'b');
  }
});

test('straight growth respects short and fractional final control spans', () => {
  for (const length of [5, 41.25, 80]) {
    const road = growRoad(1,{ length, controlSpacing:40, halfWidth:2, maxTurn:0, maxGrade:0, hilliness:0 });
    assert.ok(Math.abs(road.length-length)<1e-8);
  }
});

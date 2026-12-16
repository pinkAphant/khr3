import test from 'node:test';
import assert from 'node:assert/strict';
import {
  applyBlueprint, buildFootprint, canPlace, canPlaceWithIndex, compose, createPlacementIndex,
  edgeSpan, instanceBatches, latticePose, localSockets, placement, placePiece, poseEq, poseFromJSON,
  poseToJSON, previewPlacement, removePiece, resolveSupport, snapPose, tEq, validateBlueprint,
  worldSockets, yawTransform, Ex, writePieceMatrix, poseToFloat,
} from '@khr3/c12';

test('six triangle snaps and twelve transform rotations close exactly', () => {
  const kind = 'FoundationTriangle';
  const own = localSockets(kind).findIndex(s => s.kind === 'edge' && s.yaw === 10);
  const first = latticePose(8,4,1);
  let pose = first;
  const index = createPlacementIndex();
  for (let i=0; i<6; i++) {
    assert.ok(placePiece(index,{id:String(i),kind,pose}).ok);
    const edge = worldSockets(kind,pose).find(s => s.kind==='edge' && s.yaw===(pose.yaw+2)%12);
    pose = snapPose(kind,edge,own);
    assert.ok(poseEq(poseFromJSON(JSON.parse(JSON.stringify(poseToJSON(pose)))),pose));
  }
  assert.ok(poseEq(first,pose));
  assert.equal(canPlaceWithIndex(index,kind,pose).ok,false);
  const start = placement(index.pieces[2].pose.pos,1);
  let rotated = start;
  for (let i=0; i<12; i++) rotated = compose(yawTransform(1),rotated);
  assert.ok(tEq(start,rotated));
});

test('unsupported or occupied proposals are atomic and removing support cascades', () => {
  const index = createPlacementIndex();
  const base = {id:'base',kind:'FoundationSquare',pose:latticePose(0,0,1)};
  const [edge] = worldSockets(base.kind,base.pose);
  const top = worldSockets(base.kind,base.pose).find(s=>s.kind==='top');
  assert.throws(()=>edgeSpan(top),RangeError);
  assert.equal(previewPlacement(index,'Street',top).ok,false);
  const frame = {id:'frame',kind:'Doorway',pose:snapPose('Doorway',edge)};
  const leaf = {...frame,id:'leaf',kind:'DoorLeaf'};
  assert.equal(canPlace([],frame.kind,frame.pose).ok,false);
  assert.deepEqual(resolveSupport([leaf,frame]).unsupported,[leaf,frame]);
  const valid = [base,frame,leaf];
  const invalid = [...valid,{...base,id:'other',kind:'Street'}];
  assert.equal(validateBlueprint(index,invalid).step,3);
  assert.equal(applyBlueprint(index,invalid).step,3);
  assert.deepEqual(index,createPlacementIndex());
  assert.ok(applyBlueprint(index,valid).ok);
  assert.deepEqual(removePiece(index,'base').unsupported.map(p=>p.id),['frame','leaf']);
  assert.equal(index.pieces.length,0);
});

test('individual footprints place and batch each piece once', () => {
  const {pieces} = buildFootprint('hall',latticePose(1,2,5),2,3,2);
  assert.ok(applyBlueprint(createPlacementIndex(),pieces).ok);
  const batches = instanceBatches(pieces);
  assert.equal(batches.reduce((n,b)=>n+b.count,0),pieces.length);
  for (const batch of batches) assert.equal(batch.matrices.length,16*batch.count);
});

test('exact coordinates and socket choices cannot silently round', () => {
  assert.throws(() => latticePose(1.5,0), RangeError);
  assert.throws(() => latticePose(0,0,2**53), RangeError);
  assert.throws(() => snapPose('Street',localSockets('Street')[0],0.5), RangeError);
});

test('exact JSON rejects coercion and products cannot round the denominator exponent', () => {
  for (const a of ['', ' ', '0x10', 2 ** 53, true])
    assert.throws(() => Ex.fromJSON([a, '0', 0]), TypeError);
  const large = ['9007199254740993', '-5', 2];
  assert.deepEqual(Ex.toJSON(Ex.fromJSON(large)), large);
  assert.throws(() => Ex.mul(Ex.exact(1, 0, Number.MAX_SAFE_INTEGER), Ex.HALF), RangeError);
});

test('instance matrices transform the forward axis at all yaws and reject partial writes', () => {
  const data = new Float32Array(18).fill(-10);
  for (let yaw = 0; yaw < 12; yaw++) {
    const pose = latticePose(3, -7, yaw, 5);
    const piece = {id:'pad', kind:'Street', pose};
    for (const offset of [-1, 0.5, 3])
      assert.throws(() => writePieceMatrix(piece, data, offset), RangeError);
    writePieceMatrix(piece, data, 1);
    const expected = poseToFloat(pose);
    assert.deepEqual([...data.slice(13, 16)], expected.position);
    assert.ok(Math.abs(data[9] - Math.sin(expected.yaw)) < 1e-6);
    assert.ok(Math.abs(data[11] - Math.cos(expected.yaw)) < 1e-6);
    assert.deepEqual([data[0], data[17]], [-10, -10]);
  }
});

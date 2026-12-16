import assert from 'node:assert/strict';
import {
  applyBlueprint, createBuildingTool, createPlacementIndex, latticePose, poseToJSON,
  type PlacedPiece,
} from '@khr3/core/building';

const world = createPlacementIndex();
const check = createBuildingTool(() => world);
const base: PlacedPiece = { id: 'base', kind: 'FoundationSquare', pose: latticePose(0, 0) };
const proposal = { pieces: [{ ...base, pose: poseToJSON(base.pose) }] };

assert.deepEqual(check.call(proposal).structuredContent, { ok: true });
assert.equal(world.pieces.length, 0);
assert.deepEqual(applyBlueprint(world, [base]), { ok: true });
assert.equal(world.pieces.length, 1);
assert.deepEqual(check.call(proposal).structuredContent, {
  ok: false, step: 0, id: 'base', reason: 'Duplicate piece id',
});

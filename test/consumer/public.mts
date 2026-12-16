import assert from 'node:assert/strict';
import { packJsonToGlb, validateKhrGlb } from '@khr3/core';
import { applyBlueprint, createPlacementIndex, edgeSpan, latticePose, worldSockets, type PlacedPiece } from '@khr3/c12';
import { connectRoad, type Span } from '@khr3/roads';
import { makeTerrain, height } from '@khr3/world';

assert.ok(validateKhrGlb(packJsonToGlb({ asset:{version:'2.0'} })).valid);
const ground = makeTerrain(42, { columns:2, rows:2, originX:0, originZ:0, spacing:1, amplitude:0 });
const street: PlacedPiece = { id:'pad', kind:'Street', pose:latticePose(0,0) };
const index = createPlacementIndex();
assert.ok(applyBlueprint(index,[street]).ok);
assert.equal(applyBlueprint(index,[street]).ok,false);
const start: Span = edgeSpan(worldSockets(street.kind,street.pose)[0]);
const y = height(ground,0,0);
const road = connectRoad(start,[[-1.5,y,31.5],[1.5,y,31.5]]);
assert.deepEqual(road.at(0).edges,start);
assert.equal(road.length,30);

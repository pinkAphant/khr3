import assert from 'node:assert/strict';
import { packJsonToGlb, parseGlbJson } from '@khr3/core';
import { KhrAssembly, useKhrGlb } from '@khr3/core/react';
import { fromInt, toFloat } from '@khr3/c12';
import { connectRoad } from '@khr3/roads';
import { makeTerrain } from '@khr3/world';

const scene = { asset: { version: '2.0' }, scenes: [{ nodes: [0] }], nodes: [{ name: 'root' }] };
assert.deepEqual(parseGlbJson(packJsonToGlb(scene)), scene);
assert.equal(typeof KhrAssembly, 'function');
assert.equal(typeof useKhrGlb, 'function');
assert.equal(toFloat(fromInt(-3)), -3);
const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 100], [3, 2, 100]]);
assert.equal(road.distanceToEdge(9, 50), 6);
const terrain = makeTerrain(1, { columns: 3, rows: 2, originX: 0, originZ: 0, spacing: 1 });
assert.equal(terrain.heights.length, 6);
assert.ok(terrain.heights.every(Number.isFinite));
console.log('Installed KHR3 consumer passed for core, core/react, c12, roads and world.');

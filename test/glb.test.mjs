import test from 'node:test';
import assert from 'node:assert/strict';
import { Scene, Group } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle, packJsonToGlb, parseGlbJson,
  patchGlbJsonChunk, validateKhrGlb, KhrValidationError, GLB_JSON_CHUNK, GLB_BIN_CHUNK } from '@khr3/core';

const base = packJsonToGlb({asset:{version:'2.0'}});
function append(buffer, type, size = 4) {
  const bytes = new Uint8Array(buffer.byteLength + 12);
  bytes.set(new Uint8Array(buffer));
  const view = new DataView(bytes.buffer);
  view.setUint32(8, bytes.length, true);
  view.setUint32(bytes.length - 12, size, true);
  view.setUint32(bytes.length - 8, type, true);
  bytes.set([1,2,3,4], bytes.length - 4);
  return bytes.buffer;
}

for (const [name, bytes] of [
  ['truncated payload', append(base, 123, 8)],
  ['unaligned chunk', append(base, 123, 3)],
  ['duplicate JSON', append(base, GLB_JSON_CHUNK)],
  ['duplicate BIN', append(append(base, GLB_BIN_CHUNK), GLB_BIN_CHUNK)],
  ['misplaced BIN', append(append(base, 123), GLB_BIN_CHUNK)],
  ['array root', packJsonToGlb([])],
]) test('rejects ' + name + ' before calling the mutator', () => {
  let calls = 0;
  assert.throws(() => patchGlbJsonChunk(bytes, () => calls++), KhrValidationError);
  assert.equal(calls, 0);
});

test('patching an offset view retains unknown chunks byte for byte', () => {
  const bytes = new Uint8Array(append(base, 123));
  const padded = new Uint8Array(bytes.length + 10);
  padded.set(bytes, 3);
  const result = patchGlbJsonChunk(padded.subarray(3,-7), json => json.extras = {note:'✓'});
  assert.deepEqual(new Uint8Array(result).slice(-12), bytes.slice(-12));
  assert.equal(parseGlbJson(result).extras.note, '✓');
});

test('authored motion and shape survive GLB export and loading', async () => {
  const scene = new Scene();
  const group = new Group();
  group.name = 'crate';
  scene.add(group);
  const shape = {type:'box',size:[1,2,3]};
  const bytes = await exportKhrGlb(scene, [{nodeName:'crate',motion:{mass:7,inertiaDiagonal:[2,3,4]},collider:{shape}}]);
  const report = validateKhrGlb(bytes);
  assert.ok(report.valid, report.issues.join('\n'));
  const bundle = await loadKhrGlb(bytes);
  try {
    const [body] = bundle.bodies;
    assert.equal(body.mass,7);
    assert.deepEqual(body.inertiaDiagonal,[2,3,4]);
    assert.deepEqual(body.colliders[0].shape,shape);
  } finally { disposeKhrBundle(bundle); }
});

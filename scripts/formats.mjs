import assert from 'node:assert/strict';
import { BoxGeometry, Mesh, Scene } from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { createKhrGltfPlugin, disposeKhrBundle, KHR_BUNDLE_USERDATA_KEY,
  exportKhrGlb, loadKhrGlb, packJsonToGlb, patchGlbJsonChunk, validateKhrGlb } from '@khr3/core';

function fixture(version, minVersion) {
  return packJsonToGlb({ asset: { version, ...(minVersion && { minVersion }) },
    scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: 'legacy' }] });
}
const loader = new GLTFLoader();
loader.register(createKhrGltfPlugin());
for (const version of ['2.1', '3.0']) {
  const bytes = fixture(version);
  assert.equal(validateKhrGlb(bytes).valid, false);
  await assert.rejects(() => loadKhrGlb(bytes), /asset.version/);
  await assert.rejects(() => loader.parseAsync(bytes, ''), /asset.version/);
}
for (const minVersion of ['2.1', '3.0', 'nonsense']) {
  const bytes = fixture('2.0', minVersion);
  assert.equal(validateKhrGlb(bytes).valid, false);
  await assert.rejects(() => loadKhrGlb(bytes), /minVersion/);
  await assert.rejects(() => loader.parseAsync(bytes, ''), /minVersion/);
}
for (const minVersion of [undefined, '2.0']) {
  const bytes = fixture('2.0', minVersion);
  assert.equal(validateKhrGlb(bytes).valid, true);
  const bundle = await loadKhrGlb(bytes);
  assert.equal(bundle.scene.children[0].name, 'legacy');
  disposeKhrBundle(bundle);
  const gltf = await loader.parseAsync(bytes, '');
  disposeKhrBundle(gltf.userData[KHR_BUNDLE_USERDATA_KEY]);
}
console.log('Legacy glTF preserved; unsupported versions rejected consistently by validator, byte loader and production plugin.');

// Direct body links must keep both attachment frames when the collider changes source.
const scene = new Scene();
const first = new Mesh(new BoxGeometry());
first.name = 'First';
const second = first.clone();
second.name = 'Second';
second.position.x = 3;
second.rotation.y = 0.5;
scene.add(first, second);
const bytes = await exportKhrGlb(scene, [
  { nodeName: first.name, motion: {}, collider: { shape: { type: 'box', size: [1, 1, 1] } } },
  { nodeName: second.name, motion: {}, joint: { kind: 'fixed', connectedNodeName: first.name } },
]);
first.geometry.dispose();
first.material.dispose();
async function directLink(useNode) {
  const patched = patchGlbJsonChunk(bytes, ({ nodes }) => {
    const a = nodes.findIndex(n => n.name === first.name);
    const b = nodes.findIndex(n => n.name === second.name);
    const physics = nodes[a].extensions.KHR_physics_rigid_bodies;
    const attachment = nodes[nodes[a].children[0]].extensions.KHR_physics_rigid_bodies;
    physics.joint = { ...attachment.joint, connectedNode: b };
    delete attachment.joint;
    if (useNode) physics.collider.geometry = { node: a, convexHull: true };
  });
  const bundle = await loadKhrGlb(patched);
  try {
    assert.equal(bundle.joints.length, 1);
    const { connectedNodeName, nodeName, anchor1, frame1, anchor2, frame2 } = bundle.joints[0];
    return { connectedNodeName, nodeName, anchor1, frame1, anchor2, frame2 };
  } finally {
    disposeKhrBundle(bundle);
  }
}
const shapeLink = await directLink(false);
assert.deepEqual([shapeLink.connectedNodeName, shapeLink.nodeName], ['First', 'Second']);
assert.deepEqual(await directLink(true), shapeLink);

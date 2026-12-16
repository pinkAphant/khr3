import assert from 'node:assert/strict';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { createKhrGltfPlugin, disposeKhrBundle, KHR_BUNDLE_USERDATA_KEY,
  loadKhrGlb, packJsonToGlb, validateKhrGlb } from '@khr3/core';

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

// Run with the ShapeTypes.glb used by cx20's Three.js Rapier example.
import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier } from '@react-three/rapier';
import { loadKhrGlb, disposeKhrBundle } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const bundle = await loadKhrGlb(await readFile(process.argv[2]));
const ref = createRef();
let host;
function Capture() { host = useRapier(); return null; }
const tree = show => h(Suspense, { fallback: null }, h(Physics, { paused: true },
  h(Capture), show && h(KhrAssembly, { ref, bundle })));
const renderer = await create(tree(true));
try {
  for (let i = 0; i < 100 && !ref.current?.getBody('StaticMesh'); i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  const { world } = host;
  assert.equal(world.bodies.len(), 10);
  assert.equal(world.colliders.len(), 16);
  const sensors = world.colliders.getAll().filter(c => c.isSensor());
  assert.equal(sensors.length, 2);
  assert.ok(sensors.every(c => c.parent() === ref.current.getBody("DynamicCompound") && c.density() === 0));
  const floor = ref.current.getBody('StaticMesh');
  assert.ok(floor.isFixed());
  assert.equal(ref.current.getBody('DynamicCompound').numColliders(), 7);
  const moving = bundle.bodies.filter(b => b.hasExplicitMotion);
  assert.equal(moving.length, 9);
  const touched = new Set();
  for (let i = 0; i < 360; i++) {
    host.step(1/60);
    world.contactPairsWith(floor.collider(0), other => {
      world.contactPair(floor.collider(0), other, m => {
        if (m.numContacts()) touched.add(other.parent().handle);
      });
    });
  }
  for (const spec of moving) {
    const rb = ref.current.getBody(spec.nodeName);
    assert.ok(rb.isDynamic());
    const { x, y, z } = rb.translation();
    assert.ok([x, y, z].every(Number.isFinite), spec.nodeName);
    assert.ok(y < spec.localPosition[1], spec.nodeName + ' never fell');
  }
  assert.ok(touched.has(ref.current.getBody('DynamicBox').handle));
  assert.ok(touched.has(ref.current.getBody('DynamicSphere').handle));
  console.log('ShapeTypes.glb: 10 bodies, 14 solid colliders, 2 sensors, 360 steps, ' + touched.size + ' bodies contacted StaticMesh');
  await renderer.update(tree(false));
  assert.equal(world.bodies.len(), 0);
  assert.equal(world.colliders.len(), 0);
} finally {
  await renderer.unmount();
  disposeKhrBundle(bundle);
}

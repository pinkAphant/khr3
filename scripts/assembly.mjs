import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier } from '@react-three/rapier';
import { Scene, Mesh, BoxGeometry, MeshStandardMaterial } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const scene = new Scene();
const mesh = new Mesh(new BoxGeometry(), new MeshStandardMaterial());
mesh.name = 'Box';
scene.add(mesh);
const bytes = await exportKhrGlb(scene, [{
  nodeName: 'Box',
  motion: { mass: 2, centerOfMass: [0.25, 0, 0], inertiaDiagonal: [2, 3, 4],
    inertiaOrientation: [0, 0, Math.sin(0.25), Math.cos(0.25)] },
  collider: { shape: { type: 'box', size: [1, 1, 1] } },
}]);
mesh.geometry.dispose();
mesh.material.dispose();
const names = ['wood', 'metal', 'wood'];
const refs = names.map(() => createRef());
const bundles = await Promise.all(names.map(async name => {
  const bundle = await loadKhrGlb(bytes);
  bundle.collisionFilters = [{ collisionSystems: [name], collideWithSystems: [name] }];
  bundle.bodies[0].colliders[0].collisionFilter = 0;
  return bundle;
}));
let simulation;
function Boxes({ lock, density }) {
  simulation = useRapier();
  return bundles.map((bundle, i) => h(KhrAssembly, {
    key: i, ref: refs[i], bundle, fixedRoot: i === 2 && lock,
    position: [i === 0 ? 0 : 0.8, 0, 0],
    rigidBodyProps: i === 1 ? { density } : undefined,
  }));
}
const tree = (lock, density = 5) => h(Suspense, { fallback: null }, h(Physics, { paused: true }, h(Boxes, { lock, density })));
const renderer = await create(tree(true));
try {
  for (let i = 0; i < 100 && !refs[0].current; i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  const [dynamic, other, fixed] = refs.map(ref => ref.current.getBody('Box'));
  simulation.world.step();
  assert.ok(fixed.isFixed());
  assert.ok(dynamic.isDynamic());
  assert.equal(bundles[0].bodies[0].mass, 2);
  assert.equal(bundles[0].bodies[0].centerOfMass[0], 0.25);
  assert.equal(dynamic.collider(0).density(), 1);
  assert.ok(Math.abs(dynamic.mass() - 1) < 1e-5);
  assert.ok(Math.abs(dynamic.localCom().x) < 1e-5);
  const inertia = dynamic.principalInertia();
  assert.ok([inertia.x, inertia.y, inertia.z].every(v => Math.abs(v - 1 / 6) < 1e-5));
  assert.ok(Math.abs(other.mass() - 5) < 1e-5);
  const contacts = [];
  simulation.world.contactPairsWith(dynamic.collider(0), c => {
    simulation.world.contactPair(dynamic.collider(0), c, manifold => {
      if (manifold.numContacts()) contacts.push(c.handle);
    });
  });
  assert.deepEqual(contacts, [fixed.collider(0).handle]);
  await renderer.update(tree(false));
  simulation.world.step();
  const released = refs[2].current.getBody('Box');
  assert.ok(released.isDynamic());
  assert.ok(Math.abs(released.mass() - 1) < 1e-5);
  await renderer.update(tree(false, 7));
  simulation.world.step();
  const changed = refs[1].current.getBody('Box');
  assert.equal(changed.collider(0).density(), 7);
  assert.ok(Math.abs(changed.mass() - 7) < 1e-5);
  assert.ok(Math.abs(changed.principalInertia().x - 7 / 6) < 1e-5);
  await renderer.update(tree(true));
  assert.ok(refs[2].current.getBody('Box').isFixed());
  console.log('Mounted Rapier assembly passed.');
} finally {
  await renderer.unmount();
  bundles.forEach(bundle => disposeKhrBundle(bundle));
}

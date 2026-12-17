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
function Boxes({ lock, density, showMetal }) {
  simulation = useRapier();
  return bundles.map((bundle, i) => i === 1 && !showMetal ? null : h(KhrAssembly, {
    key: i, ref: refs[i], bundle, fixedRoot: i === 2 && lock,
    position: [i === 0 ? 0 : 0.8, 0, 0],
    rigidBodyProps: i === 1 ? { density } : undefined,
  }));
}
const tree = (lock, density = 5, showMetal = true) => h(Suspense, { fallback: null },
  h(Physics, { paused: true }, h(Boxes, { lock, density, showMetal })));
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

  // Remove only the metal box. Its siblings and the host Physics must stay alive.
  const { world } = simulation;
  const sibling = refs[0].current.getBody('Box');
  const metal = refs[1].current;
  const body = metal.getBody('Box');
  const collider = body.collider(0);
  const visual = bundles[1].scene;
  const host = visual.parent;
  assert.ok(host);
  await renderer.update(tree(true, 5, false));
  assert.equal(simulation.world, world);
  assert.equal(world.bodies.len(), 2);
  assert.equal(world.colliders.len(), 2);
  assert.equal(body.isValid(), false);
  assert.equal(collider.isValid(), false);
  assert.equal(refs[1].current, null);
  assert.equal(metal.getBody('Box'), null);
  assert.equal(visual.parent, null);
  assert.ok(!host.children.includes(visual));

  await renderer.update(tree(true));
  assert.equal(simulation.world, world);
  assert.equal(refs[0].current.getBody('Box'), sibling);
  assert.equal(world.bodies.len(), 3);
  assert.equal(world.colliders.len(), 3);
  const remounted = refs[1].current.getBody('Box');
  assert.notEqual(remounted, body);
  assert.ok(remounted.isValid() && remounted.collider(0).isValid());
  assert.equal(remounted.collider(0).density(), 5);
  assert.ok(visual.parent && visual.parent !== host);
  console.log('Mounted Rapier assembly passed.');
} finally {
  await renderer.unmount();
  bundles.forEach(bundle => disposeKhrBundle(bundle));
}

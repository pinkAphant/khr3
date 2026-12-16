import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier } from '@react-three/rapier';
import { loadKhrGlb, disposeKhrBundle, packJsonToGlb } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const cases = [
  ['same system', { collisionSystems: ['vehicle'], collideWithSystems: ['vehicle'] }, { collisionSystems: ['vehicle'], collideWithSystems: ['vehicle'] }, true],
  ['different asset systems', { collisionSystems: ['vehicle'], collideWithSystems: ['road'] }, { collisionSystems: ['road'], collideWithSystems: ['vehicle'] }, true],
  ['unilateral opt out', { collisionSystems: ['vehicle'] }, { collisionSystems: ['road'], notCollideWithSystems: ['vehicle'] }, false],
  ['complement accepts', { collisionSystems: ['vehicle'] }, { collisionSystems: ['road'], notCollideWithSystems: ['pedestrian'] }, true],
  ['unilateral allow list', { collisionSystems: ['vehicle'], collideWithSystems: ['road'] }, { collisionSystems: ['road'], collideWithSystems: ['pedestrian'] }, false],
  ['unfiltered terrain', { collisionSystems: ['vehicle'] }, undefined, true],
];
for (const [name, a, b, expected] of cases) {
  const bundles = await Promise.all([a, b].map(filter => loadKhrGlb(packJsonToGlb({
    asset: { version: '2.0' }, scene: 0, scenes: [{ nodes: [0] }],
    nodes: [{ name: 'Box', extensions: { KHR_physics_rigid_bodies: {
      motion: {}, collider: { geometry: { shape: 0 }, ...(filter && { collisionFilter: 0 }) },
    } } }],
    extensions: {
      KHR_implicit_shapes: { shapes: [{ type: 'box' }] },
      KHR_physics_rigid_bodies: { collisionFilters: filter ? [filter] : [] },
    },
  }))));
  const refs = [createRef(), createRef()];
  let simulation;
  function Bodies() {
    simulation = useRapier();
    return bundles.map((bundle, i) => h(KhrAssembly, { key: i, bundle, ref: refs[i], fixedRoot: i === 1, position: [i * 0.8, 0, 0] }));
  }
  const renderer = await create(h(Suspense, { fallback: null }, h(Physics, { paused: true, gravity: [0, 0, 0] }, h(Bodies))));
  try {
    for (let i = 0; i < 100 && !refs[0].current?.getBody('Box'); i++)
      await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
    simulation.step(1 / 60);
    const moving = refs[0].current.getBody('Box'), fixed = refs[1].current.getBody('Box');
    let contact = false;
    simulation.world.contactPair(moving.collider(0), fixed.collider(0), m => { contact ||= m.numContacts() > 0; });
    assert.equal(contact, expected, name);
    for (let i = 0; i < 30; i++) simulation.step(1 / 60);
    assert.equal(moving.translation().x < -0.05, expected, name + ' contact response');
  } finally {
    await renderer.unmount(); bundles.forEach(disposeKhrBundle);
  }
}
console.log('Collision allow lists, exclusions, symmetric vetoes and unfiltered terrain passed across mounted assets.');

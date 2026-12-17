import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier } from '@react-three/rapier';
import { Object3D, Scene } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const scene = new Scene();
const specs = [];
function link(name, x, joint) {
  const node = new Object3D();
  node.name = name;
  node.position.x = x;
  scene.add(node);
  specs.push({ nodeName: name, motion: {}, joint, collider: { shape: { type: 'box', size: [0.4, 0.4, 0.4] } } });
}
link('Base', 0);
link('Slide', 1, { connectedNodeName: 'Base', kind: 'prismatic', axis: [1, 0, 0],
  limits: [-0.25, 0.25], drive: { mode: 'acceleration', positionTarget: 0.5, stiffness: 80, damping: 14 } });
link('Ball', 2, { connectedNodeName: 'Slide', kind: 'spherical', enableCollision: true });
const bundle = await loadKhrGlb(await exportKhrGlb(scene, specs));
assert.equal(bundle.joints.find(j => j.nodeName === 'Ball').kind, 'spherical');

const ref = createRef();
let host;
function Capture() { host = useRapier(); return null; }
const tree = (asset, fixedRoot = true) => h(Suspense, { fallback: null },
  h(Physics, { gravity: [0, 0, 0], paused: true }, h(Capture),
    asset && h(KhrAssembly, { ref, bundle: asset, fixedRoot })));
const renderer = await create(tree(bundle));
try {
  for (let i = 0; i < 100 && !ref.current?.getJoint('Ball'); i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  const world = host.world;
  const slide = ref.current.getJoint('Slide');
  const ball = ref.current.getJoint('Ball');
  assert.equal(world.impulseJoints.len(), 2);
  ball.body2().setAngvel({ x: 0, y: 2, z: 0 }, true);
  assert.equal(ball.body1(), ref.current.getBody('Slide'));
  assert.equal(ball.body2(), ref.current.getBody('Ball'));
  assert.equal(ball.contactsEnabled(), true);
  assert.equal(slide.contactsEnabled(), false);
  for (let i = 0; i < 180; i++) host.step(1/60);
  const position = ref.current.getBody('Slide').translation().x;
  assert.ok(Math.abs(ball.body2().angvel().y) > 1, "spherical pivot must allow spin");
  assert.ok(Math.abs(ball.body2().translation().x - position - 1) < 0.01, "spherical pivot drifted");
  assert.ok(Math.abs(position - 1.25) < 0.01, 'drive must move the slider up to its hard stop: ' + position);
  await renderer.update(tree(bundle));
  assert.equal(ref.current.getJoint('Slide'), slide, 'ordinary render recreated the joint');
  // Reuse the Three scene and body handles, but replace immutable joint data.
  const edited = { ...bundle, joints: bundle.joints.map(j => j.nodeName === 'Slide'
    ? { ...j, limits: null, drives: [], anchor1: [1.4, 0, 0] } : j) };
  const base = ref.current.getBody('Base');
  await renderer.update(tree(edited));
  const updated = ref.current.getJoint('Slide');
  assert.equal(ref.current.getBody('Base'), base);
  assert.equal(ref.current.getJoint('Ball'), ball);
  assert.notEqual(updated, slide);
  assert.equal(slide.isValid(), false);
  assert.equal(updated.limitsEnabled(), false);
  assert.ok(Math.abs(updated.anchor1().x - 1.4) < 1e-5);
  assert.equal(world.impulseJoints.len(), 2);
  await renderer.update(tree(bundle, false));
  assert.equal(world.impulseJoints.len(), 2);
  assert.equal(ref.current.getJoint('Slide').body1(), ref.current.getBody('Base'));
  assert.ok(ref.current.getJoint('Slide').isValid());
  const prior = ref.current;
  await renderer.update(tree(null));
  assert.equal(host.world, world);
  assert.equal(world.bodies.len(), 0);
  assert.equal(world.colliders.len(), 0);
  assert.equal(world.impulseJoints.len(), 0);
  assert.deepEqual(prior.jointNames, []);
  assert.equal(prior.getJoint('Slide'), null);
  await renderer.update(tree(bundle));
  assert.equal(world.impulseJoints.len(), 2);
  assert.ok(ref.current.getJoint('Ball').isValid());
  console.log('R3F joint drive, hard stop, spherical pivot, live descriptor update, teardown and remount passed.');
} finally {
  await renderer.unmount();
  disposeKhrBundle(bundle);
}

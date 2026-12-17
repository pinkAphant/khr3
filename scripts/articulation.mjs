import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier, RigidBody, TrimeshCollider } from '@react-three/rapier';
import { Scene, Object3D } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle, packJsonToGlb } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';
import RAPIER from '@dimforge/rapier3d-compat';
import { connectRoad, buildRoadNetwork } from '@khr3/core/roads';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const scene = new Scene();
const specs = [];
function body(name, position, size, joint) {
  const object = new Object3D();
  object.name = name; object.position.set(...position); scene.add(object);
  specs.push({ nodeName: name, motion: {},
    collider: { shape: { type: 'box', size }, friction: 0.8 }, ...(joint && { joint }) });
}
body('Cabinet', [0, 0, 0], [2, 2, 1]);
body('Door', [0, -0.3, 0.56], [1.9, 1.2, 0.1], {
  kind: 'revolute', connectedNodeName: 'Cabinet', axis: [0, 1, 0],
  frame: { translation: [-0.95, 0, 0] }, limits: [-0.6, 0.6],
});
body('Handle', [0.76, -0.3, 0.71], [0.1, 0.1, 0.2], { kind: 'fixed', connectedNodeName: 'Door' });
body('Drawer', [0, 0.65, 0.57], [1.85, 0.46, 0.12], {
  kind: 'prismatic', connectedNodeName: 'Cabinet', axis: [0, 0, 1], limits: [-0.1, 0.1],
});
body('Latch', [0, 0.65, 0.72], [0.24, 0.07, 0.14], {
  kind: 'revolute', connectedNodeName: 'Drawer', axis: [0, 0, 1],
});
const trigger = new Object3D(); trigger.name = 'Detector'; scene.add(trigger);
specs.push({ nodeName: 'Detector', trigger: { shape: { type: 'box', size: [4, 4, 8] } } });
const bytes = await exportKhrGlb(scene, specs);
const bundle = await loadKhrGlb(bytes);
const ref = createRef();
const road = connectRoad([[-3, 0, -50], [3, 0, -50]], [[-3, 0, 50], [3, 0, 50]]);
const pavement = buildRoadNetwork([road]);
let simulation, collisions = 0, enters = 0, exits = 0;
function Capture() { simulation = useRapier(); return null; }
const tree = h(Suspense, { fallback: null }, h(Physics, { paused: true },
  h(Capture),
  h(RigidBody, { type: 'fixed', colliders: false }, h(TrimeshCollider, { args: [pavement.positions, pavement.indices, RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES] })),
  h(KhrAssembly, { bundle, ref, position: [0, 3, 0],
    rigidBodyProps: { density: 5, onCollisionEnter: () => collisions++ },
    partRigidBodyProps: { density: 5 },
    onTriggerEnter: () => enters++, onTriggerExit: () => exits++,
  })));
const renderer = await create(tree);
try {
  for (let i = 0; i < 100 && ref.current?.jointNames.length !== 4; i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  assert.equal(ref.current.jointNames.length, 4);
  const cabinet = ref.current.getBody('Cabinet');
  assert.ok(cabinet);
  simulation.step(1 / 60);
  assert.ok(Math.abs(cabinet.mass() - 20) < 1e-4);
  for (const name of ['Door', 'Handle', 'Drawer', 'Latch'])
    assert.equal(ref.current.getJoint(name).contactsEnabled(), false);
  assert.ok(Math.abs(cabinet.collider(0).friction() - 0.8) < 1e-6);
  assert.equal(ref.current.getJoint('Door').limitsEnabled(), true);
  assert.ok(Math.abs(ref.current.getJoint('Door').limitsMax() - 0.6) < 1e-6);
  assert.equal(ref.current.getJoint('Drawer').limitsEnabled(), true);
  for (let i = 0; i < 360; i++) simulation.step(1 / 60);
  assert.ok(cabinet.translation().y > 0.15, 'cabinet fell through ground');
  assert.ok(cabinet.translation().y < 1.5, 'cabinet never reached ground');
  assert.ok(collisions > 0, 'no cabinet ground collision event');
  assert.ok(enters > 0, 'no trigger overlap event');
  for (const name of ['Door', 'Handle', 'Drawer', 'Latch']) {
    const joint = ref.current.getJoint(name);
    const a = joint.body1().translation(), b = joint.body2().translation();
    assert.ok(Math.hypot(a.x - b.x, a.y - b.y, a.z - b.z) < 3, 'articulated part escaped: ' + name);
  }
  const detector = [...simulation.world.colliders.getAll()].find(c => c.isSensor());
  assert.ok(detector);
  assert.equal(detector.density(), 0);
  detector.parent().setTranslation({ x: 100, y: 100, z: 100 }, true);
  simulation.step(1 / 60);
  assert.ok(exits > 0, 'no trigger exit event');
  console.log('Articulated cabinet grounded with contacts, nested joints, limits, friction and trigger enter/exit.');
} finally {
  await renderer.unmount();
  disposeKhrBundle(bundle);
}

// A triangle has three physical joints even though its scene tree only needs two edges.
// B is both a body key and the attachment closing the loop.
const closed = await loadKhrGlb(packJsonToGlb({
  asset: { version: '2.0' }, scene: 0, scenes: [{ nodes: [0, 1, 2] }],
  nodes: ['A', 'B', 'C'].map((name, i) => ({ name, extensions: {
    KHR_physics_rigid_bodies: {
      motion: i === 1 ? { linearVelocity: [0, 2, 0], angularVelocity: [0, 0, 2] } : {},
      collider: { geometry: { shape: 0 } },
      joint: { joint: i, connectedNode: (i + 1) % 3 },
    },
  } })),
  extensions: {
    KHR_implicit_shapes: { shapes: [{ type: 'box' }] },
    KHR_physics_rigid_bodies: { physicsJoints: [
      { limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }] },
      { limits: [
        { linearAxes: [0], min: -0.5, max: 0.25 },
        { linearAxes: [1], min: 0, max: 0, stiffness: 1, damping: 1 },
      ] },
      { limits: [
        { angularAxes: [0, 1, 2], min: 0, max: 0 },
        { linearAxes: [1, 2], min: 0, max: 0 },
        { linearAxes: [0], min: -0.2, max: 0.3 },
      ], drives: [{ type: 'linear', axis: 0, mode: 'force', maxForce: 0, velocityTarget: 2, damping: 10 }] },
    ] },
  },
}));
const loop = show => h(Suspense, { fallback: null }, h(Physics, { paused: true, gravity: [0, 0, 0] },
  h(Capture), show ? h(KhrAssembly, { bundle: closed, ref }) : null));
const mounted = await create(loop(true));
try {
  for (let i = 0; i < 100 && ref.current?.jointNames.length !== 3; i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  const assembly = ref.current;
  const { world } = simulation;
  assert.deepEqual([...assembly.jointNames].sort(), ['B', 'B#2', 'C']);
  // Rapier 0.19 reports a spherical joint as Generic after insertion. Check the
  // actual degrees of freedom below with an initial linear and angular velocity.
  assert.equal(closed.joints[0].kind, 'spherical');
  const a = assembly.getBody('A'), b = assembly.getBody('B');
  assert.equal(assembly.getJoint('B').body1(), a);
  assert.equal(assembly.getJoint('B').body2(), b);
  const extra = assembly.getJoint('B#2');
  assert.equal(extra.type(), RAPIER.JointType.Generic);
  assert.equal(extra.body1(), assembly.getBody('B'));
  assert.equal(extra.body2(), assembly.getBody('C'));
  const raw = world.impulseJoints.raw;
  assert.equal(raw.jointLimitsMin(extra.handle, 0), -0.5);
  assert.equal(raw.jointLimitsMax(extra.handle, 0), 0.25);
  for (const axis of [1, 2]) assert.equal(raw.jointLimitsEnabled(extra.handle, axis), false);
  assert.ok(closed.diagnostics.some(d => d.includes('soft limits')));
  assert.ok(closed.diagnostics.some(d => d.includes('maxForce')));
  assert.ok(assembly.getJoint('C').limitsEnabled());
  for (let i = 0; i < 30; i++) simulation.step(1 / 60);
  assert.ok(Math.abs(b.translation().y - a.translation().y) < 1e-4, 'ball joint anchors separated');
  assert.ok(Math.abs(b.rotation().z - a.rotation().z) > 0.1, 'ball joint locked rotation');
  assert.ok(Math.abs(assembly.getBody('C').translation().x) < 1e-5);
  await mounted.update(loop(false));
  assert.equal(world.impulseJoints.len(), 0);
  assert.equal(world.bodies.len(), 0);
  assert.deepEqual(assembly.jointNames, []);
  await mounted.update(loop(true));
  assert.equal(simulation.world, world);
  assert.equal(world.impulseJoints.len(), 3);
  assert.equal(ref.current.jointNames.length, 3);
  console.log('R3F closed loop, generic limits, spherical joint and remount passed.');
} finally {
  await mounted.unmount();
  disposeKhrBundle(closed);
}

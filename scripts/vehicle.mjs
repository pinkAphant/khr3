import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, useRapier, RigidBody, TrimeshCollider } from '@react-three/rapier';
import { Scene, Object3D } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle } from '@khr3/core';
import { KhrAssembly } from '@khr3/core/react';
import RAPIER from '@dimforge/rapier3d-compat';
import { connectRoad, buildRoadNetwork } from '@khr3/roads';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const scene = new Scene();
const specs = [];
function body(name, position, size, joint) {
  const object = new Object3D();
  object.name = name; object.position.set(...position); scene.add(object);
  specs.push({ nodeName: name, motion: { mass: 100 },
    collider: { shape: { type: 'box', size }, friction: 0.8 }, ...(joint && { joint }) });
}
body('Chassis', [0, 0, 0], [2, 0.5, 4]);
body('Door', [1, 0.4, 0], [0.1, 0.6, 1], {
  kind: 'revolute', connectedNodeName: 'Chassis', axis: [0, 1, 0],
  frame: { translation: [0, 0, -0.5] }, limits: [-0.6, 0.6],
});
body('Handle', [1.1, 0.4, 0.25], [0.1, 0.1, 0.2], { kind: 'fixed', connectedNodeName: 'Door' });
body('Suspension', [0, -0.5, -1], [1.5, 0.2, 0.2], {
  kind: 'prismatic', connectedNodeName: 'Chassis', axis: [0, 1, 0], limits: [-0.1, 0.1],
});
body('Wheel', [0.8, -0.5, -1], [0.3, 0.6, 0.6], {
  kind: 'revolute', connectedNodeName: 'Suspension', axis: [1, 0, 0],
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
  const chassis = ref.current.getBody('Chassis');
  assert.ok(chassis);
  simulation.step(1 / 60);
  assert.ok(Math.abs(chassis.mass() - 20) < 1e-4);
  for (const name of ['Door', 'Handle', 'Suspension', 'Wheel'])
    assert.equal(ref.current.getJoint(name).contactsEnabled(), false);
  assert.ok(Math.abs(chassis.collider(0).friction() - 0.8) < 1e-6);
  assert.equal(ref.current.getJoint('Door').limitsEnabled(), true);
  assert.ok(Math.abs(ref.current.getJoint('Door').limitsMax() - 0.6) < 1e-6);
  assert.equal(ref.current.getJoint('Suspension').limitsEnabled(), true);
  for (let i = 0; i < 360; i++) simulation.step(1 / 60);
  assert.ok(chassis.translation().y > 0.15, 'vehicle fell through ground');
  assert.ok(chassis.translation().y < 1.5, 'vehicle never reached ground');
  assert.ok(collisions > 0, 'no vehicle ground collision event');
  assert.ok(enters > 0, 'no trigger overlap event');
  for (const name of ['Door', 'Handle', 'Suspension', 'Wheel']) {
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
  console.log('Articulated vehicle grounded with contacts, nested joints, limits, friction and trigger enter/exit.');
} finally {
  await renderer.unmount();
  disposeKhrBundle(bundle);
}

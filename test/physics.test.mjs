import test from 'node:test';
import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, RigidBody, useRapier } from '@react-three/rapier';
import { KhrCollider } from '@khr3/core/react';

globalThis.IS_REACT_ACT_ENVIRONMENT = true;
const box = {type:'box', size:[1,1,1]};
function collider(shape, props = {}, x = 0) {
  return h(KhrCollider, {c:{shape,localPosition:[x,0,0],localQuaternion:[0,0,0,1]}, ...props});
}

async function mount(t, children) {
  let api;
  function Probe() { api = useRapier(); return null; }
  const scene = nodes => h(Suspense, {fallback:null},
    h(Physics, {paused:true, interpolate:false}, h(Probe), nodes));
  const renderer = await create(scene(children));
  t.after(() => renderer.unmount());
  for (let i = 0; !api && i < 100; i++)
    await act(async () => new Promise(resolve => setTimeout(resolve, 20)));
  assert.ok(api, 'Rapier initialized');
  return {
    world: api.world,
    step(n = 1) { for (let i = 0; i < n; i++) api.step(1/60); },
    update: nodes => renderer.update(scene(nodes)),
  };
}

test('compound mass, center and inertia follow density changes and reset', async t => {
  const ref = createRef();
  const render = density => h(RigidBody, {ref,colliders:false},
    collider(box,{density},-1), collider(box,{density},1));
  const sim = await mount(t, render(undefined));
  for (const density of [undefined,3,0,2,undefined]) {
    await sim.update(render(density));
    sim.step();
    const mass = 2 * (density ?? 1);
    assert.equal(ref.current.mass(), mass);
    assert.equal(ref.current.localCom().x, 0);
    assert.ok(Math.abs(ref.current.principalInertia().y - mass*7/6) < 1e-5);
    assert.equal(sim.world.colliders.len(),2);
  }
  await sim.update(null);
  assert.equal(sim.world.colliders.len(),0);
  assert.equal(sim.world.bodies.len(),0);
});

test('sensor reports enter and exit without contributing mass', async t => {
  const ref = createRef();
  const events = [];
  const sim = await mount(t, h('group',null,
    h(RigidBody,{ref,colliders:false},collider(box,{sensor:true,density:9,
      onIntersectionEnter:()=>events.push('enter'), onIntersectionExit:()=>events.push('exit')})),
    h(RigidBody,{type:'fixed',colliders:false},collider(box))));
  sim.step(2);
  assert.equal(ref.current.mass(),0);
  ref.current.setTranslation({x:5,y:0,z:0},true);
  sim.step(2);
  assert.deepEqual(events,['enter','exit']);
});

for (const [size,doubleSided] of [[0,false],[4,false],[4,true]]) {
  test('plane contact and cleanup size=' + size + ' doubleSided=' + doubleSided, async t => {
    const ref = createRef();
    const plane = {type:'plane',sizeX:size,sizeZ:size,doubleSided};
    const sim = await mount(t, h('group',null,
      h(RigidBody,{type:'fixed',colliders:false},collider(plane,{position:[0,1,0]})),
      h(RigidBody,{ref,colliders:false,position:[0,3,0]},collider({type:'sphere',radius:0.5}))));
    sim.step(120);
    assert.ok(Math.abs(ref.current.translation().y - 1.5) < 0.01);
    assert.equal(sim.world.colliders.len(),2);
    await sim.update(null);
    assert.equal(sim.world.colliders.len(),0);
    assert.equal(sim.world.bodies.len(),0);
  });
}

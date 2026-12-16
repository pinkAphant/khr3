import test from 'node:test';
import assert from 'node:assert/strict';
import { createElement as h, createRef, Suspense } from 'react';
import { create, act } from '@react-three/test-renderer';
import { Physics, RigidBody, useRapier } from '@react-three/rapier';
import { Scene, Group, Vector3, Quaternion } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle, validateKhrGlb, packJsonToGlb } from '@khr3/core';
import { KhrAssembly, KhrCollider } from '@khr3/core/react';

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

test('joint links can connect sibling nodes in the GLB scene', async t => {
  const scene = new Scene();
  for (const [name,x] of [['frame',2],['car',4],['door',5]]) {
    const node = new Group();
    node.name = name;
    node.position.x = x;
    scene.add(node);
  }
  const bytes = await exportKhrGlb(scene, [
    {nodeName:'frame',motion:{isKinematic:true}},
    {nodeName:'car',motion:{gravityFactor:0},collider:{shape:box},
      joint:{connectedNodeName:'frame',kind:'prismatic',axis:[0,1,0],limits:[0,3],
        drive:{mode:'acceleration',positionTarget:1,stiffness:100,damping:20}}},
    {nodeName:'door',motion:{gravityFactor:0},collider:{shape:box},
      joint:{connectedNodeName:'car',kind:'fixed'}},
  ]);
  const bundle = await loadKhrGlb(bytes);
  const names = () => bundle.scene.children.map(node => node.name);
  const before = names();
  const ref = createRef();
  const sim = await mount(t,h(KhrAssembly,{bundle,ref,fixedRoot:true}));
  sim.step(180);
  const car = ref.current.getBody('car');
  const exported = await exportKhrGlb(bundle.scene, [
    {nodeName:"frame", motion:{isKinematic:true}},
    {nodeName:"car", motion:{}, joint:{kind:"fixed", connectedNodeName:"frame"}},
  ]);
  assert.deepEqual(validateKhrGlb(exported).issues, []);
  assert.equal(ref.current.getBody("car"), car);
  const door = ref.current.getBody('door');
  assert.equal(ref.current.getJoint('door').body1().handle,car.handle);
  assert.ok(Math.abs(car.translation().y - 1) < 1e-3);
  assert.ok(Math.abs(door.translation().y - car.translation().y) < 1e-3);
  assert.ok(Math.abs(door.translation().x - car.translation().x - 1) < 1e-3);
  await sim.update(null);
  assert.deepEqual(names(),before);
  disposeKhrBundle(bundle);
});

test('authored mass metadata survives while Rapier computes compound mass from density', async t => {
  const scene = new Scene(), root = new Group(), offset = new Group();
  root.name='root'; offset.name='offset'; offset.position.x=2;
  scene.add(root); root.add(offset);
  const bundle = await loadKhrGlb(await exportKhrGlb(scene,[
    {nodeName:'root',motion:{mass:77,inertiaDiagonal:[2,3,4],centerOfMass:[9,0,0]},collider:{shape:box}},
    {nodeName:'offset',collider:{shape:box},trigger:{shape:box}},
  ]));
  assert.equal(bundle.bodies[0].mass,77);
  bundle.bodies[0].colliders[1].density=3;
  const ref=createRef();
  const sim=await mount(t,h(KhrAssembly,{ref,bundle}));
  sim.step();
  const body=ref.current.getBody('root');
  assert.equal(body.mass(),4);
  assert.equal(body.localCom().x,1.5);
  assert.ok(Math.abs(body.principalInertia().y-11/3)<1e-5);
  await sim.update(null);
  disposeKhrBundle(bundle);
});

for (const kind of ['revolute','prismatic','fixed']) {
  test(kind+' uses both rotated offset frames and preserves the authored limits',async t=>{
    const scene=new Scene(), base=new Group(), arm=new Group();
    base.name='base'; arm.name='arm'; scene.add(base,arm);
    base.rotation.y=0.55; base.position.x=-2; arm.position.x=1; arm.rotation.z=Math.PI/2;
    const axis=kind==='prismatic' ? [-1,1,0] : [0,0,-1];
    const frame={translation:[0,1,0],rotation:new Quaternion().setFromAxisAngle(new Vector3(0,0,1),-Math.PI/2).toArray()};
    const joint={kind,connectedNodeName:'base',axis,frame};
    if(kind!=='fixed') Object.assign(joint,{limits:[-0.2,0.7],drive:{
      mode:'acceleration',positionTarget:0.4,stiffness:150,damping:25}});
    const bytes=await exportKhrGlb(scene,[
      {nodeName:'base',motion:{isKinematic:true}},
      {nodeName:'arm',motion:{gravityFactor:0},collider:{shape:box},joint},
    ]);
    const {gltf,issues}=validateKhrGlb(bytes);
    assert.deepEqual(issues,[]);
    assert.equal(JSON.stringify(gltf).includes('jointAxis'),false);
    assert.equal(gltf.nodes.length,4);
    const bundle=await loadKhrGlb(bytes);
    const link=bundle.joints[0];
    assert.ok(Math.abs(Math.hypot(...link.anchor1)-2)<1e-6);
    assert.deepEqual(link.anchor2,[0,1,0]);
    const ref=createRef();
    const sim=await mount(t,h(KhrAssembly,{bundle,ref,fixedRoot:true,position:[3,0,0]}));
    const rb=ref.current.getBody('arm'), native=ref.current.getJoint('arm');
    assert.ok(Math.abs(new Vector3().copy(native.anchor2()).length()-1)<1e-6);
    rb.applyImpulse({x:0.05,y:0,z:0.01},true);
    sim.step(240);
    const origin=new Vector3(3,0,0), dir=new Vector3(...axis).normalize();
    const expected = d => {
      const v=new Vector3(1,0,0);
      if(kind==='prismatic') v.addScaledVector(dir,d);
      if(kind==='revolute') v.applyAxisAngle(dir,d);
      return v.add(origin);
    };
    const verify=d=>{
      const pos=rb.translation();
      assert.ok(expected(d).distanceTo(pos)<0.004,JSON.stringify({kind,pos,expected:expected(d)}));
      const mesh=bundle.bodies.find(b=>b.nodeName==='arm').object;
      assert.ok(mesh.getWorldPosition(new Vector3()).distanceTo(pos)<0.001);
    };
    verify(0.4);
    if(kind!=='fixed'){
      assert.ok(Math.abs(native.limitsMax()-0.7)<1e-6);
      native.configureMotorPosition(1.5,100,20); rb.wakeUp(); sim.step(180); verify(0.7);
    }
    await sim.update(null);
    assert.equal(sim.world.impulseJoints.len(),0);
    disposeKhrBundle(bundle);
  });
}

test('an unparented reference constrains a motion through its nested marker',async t=>{
  const ext='KHR_physics_rigid_bodies';
  const bytes=packJsonToGlb({asset:{version:'2.0'},scene:0,scenes:[{nodes:[0,1]}],
    extensionsUsed:[ext,'KHR_implicit_shapes'],
    extensions:{[ext]:{physicsJoints:[{limits:[{linearAxes:[0,2],min:0,max:0},{angularAxes:[0,1,2],min:0,max:0}],
      drives:[{axis:1,type:'linear',mode:'acceleration',stiffness:100,damping:20,positionTarget:1}]}]},
      KHR_implicit_shapes:{shapes:[{type:'box'}]}},
    nodes:[{name:'reference',translation:[0,2,0]},
      {name:'slide',children:[2],extensions:{[ext]:{motion:{gravityFactor:0},collider:{geometry:{shape:0}}}}},
      {translation:[0,2,0],extensions:{[ext]:{joint:{joint:0,connectedNode:0}}}}]});
  const bundle=await loadKhrGlb(bytes),ref=createRef();
  const sim=await mount(t,h(KhrAssembly,{bundle,ref}));
  sim.step(180);
  assert.ok(Math.abs(ref.current.getBody('slide').translation().y+1)<1e-3);
  await sim.update(null); disposeKhrBundle(bundle);
});

test('assembly forwards named sensor enter and exit events from the host world', async t => {
  const scene = new Scene();
  const node = new Group();
  node.name = 'landing';
  scene.add(node);
  const bundle = await loadKhrGlb(await exportKhrGlb(scene, [
    {nodeName:'landing', trigger:{shape:box}},
  ]));
  const rider = createRef(), events = [];
  const sim = await mount(t, h('group',null,
    h(KhrAssembly,{bundle,position:[5,0,0],
      onTriggerEnter:(name,payload)=>events.push(['enter',name,payload.other.rigidBody.handle]),
      onTriggerExit:(name,payload)=>events.push(['exit',name,payload.other.rigidBody.handle])}),
    h(RigidBody,{ref:rider,colliders:false,position:[5,0,0]},collider(box))));
  sim.step(2);
  rider.current.setTranslation({x:8,y:0,z:0},true);
  sim.step(2);
  const id = rider.current.handle;
  assert.deepEqual(events,[['enter','landing',id],['exit','landing',id]]);
  await sim.update(null);
  assert.equal(sim.world.colliders.len(),0);
  disposeKhrBundle(bundle);
});

test('collision membership leaves the native solver mask independent', async t => {
  const ref = createRef();
  const sim = await mount(t, h(RigidBody, {colliders:false},
    collider(box,{ref,collisionGroups:0x00010001})));
  sim.step();
  assert.equal(ref.current.collisionGroups(),0x00010001);
  assert.equal(ref.current.solverGroups() >>> 0,0xffffffff);
});

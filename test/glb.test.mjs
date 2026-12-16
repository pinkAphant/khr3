import test from 'node:test';
import assert from 'node:assert/strict';
import { Scene, Group, Mesh, BoxGeometry } from 'three';
import { exportKhrGlb, loadKhrGlb, disposeKhrBundle, packJsonToGlb, parseGlbJson,
  patchGlbJsonChunk, validateKhrGlb, KhrValidationError, GLB_JSON_CHUNK, GLB_BIN_CHUNK } from '@khr3/core';

const base = packJsonToGlb({asset:{version:'2.0'}});

test('invalid scene roots fail validation and never reach Three', async () => {
  for (const roots of [[0,0],[0,1]]) {
    const bytes=packJsonToGlb({asset:{version:'2.0'},scenes:[{nodes:roots}],nodes:[{children:[1]},{}]});
    const {valid,issues}=validateKhrGlb(bytes);
    assert.equal(valid,false);
    assert.match(issues[0],/root node/);
    await assert.rejects(loadKhrGlb(bytes,{loader:{parse:assert.fail}}),{name:'KhrValidationError',message:issues[0]});
  }
});

test('a mesh reference excludes other meshes attached as child nodes', async () => {
  const scene = new Scene();
  const box = new Mesh(new BoxGeometry());
  box.name = 'box';
  const child = new Mesh(new BoxGeometry());
  child.position.x = 10;
  box.add(child);
  scene.add(box);
  const bytes = await exportKhrGlb(scene, [{nodeName:'box', collider:{meshNodeName:'box',convexHull:false}}]);
  const asset = await loadKhrGlb(bytes);
  try {
    const shape = asset.bodies[0].colliders[0].shape;
    assert.equal(shape.indices.length,36);
    assert.ok(shape.vertices.every(v => Math.abs(v) <= 0.5));
  } finally { disposeKhrBundle(asset); }
});

test('null motion cannot become an implicit dynamic body on load', async () => {
  const ext='KHR_physics_rigid_bodies';
  const bytes=packJsonToGlb({asset:{version:'2.0'},scene:0,scenes:[{nodes:[0]}],
    extensionsUsed:[ext],nodes:[{name:'bad',extensions:{[ext]:{motion:null}}}]});
  assert.equal(validateKhrGlb(bytes).valid,false);
  await assert.rejects(loadKhrGlb(bytes), /invalid motion/);
});

test('implicit geometry accepts a redundant boolean hull flag but rejects mixed references', async () => {
  const ext='KHR_physics_rigid_bodies';
  const file=geometry=>packJsonToGlb({asset:{version:'2.0'},scene:0,scenes:[{nodes:[0]}],
    extensionsUsed:[ext,'KHR_implicit_shapes'],extensions:{KHR_implicit_shapes:{shapes:[{type:'box'}]}},
    nodes:[{name:'crate',extensions:{[ext]:{collider:{geometry}}}}]});
  for (const convexHull of [true,false]) {
    const bytes=file({shape:0,convexHull});
    assert.equal(validateKhrGlb(bytes).valid,true);
    const asset=await loadKhrGlb(bytes);
    assert.equal(asset.bodies[0].colliders[0].shape.type,'box');
    disposeKhrBundle(asset);
  }
  for (const extra of [{convexHull:1},{mesh:0},{node:0}])
    assert.equal(validateKhrGlb(file({shape:0,...extra})).valid,false);
});

test('buffer views respect declared lengths and integer byte ranges',()=>{
  for(const [byteOffset,byteLength] of [[1,4],[0,0],[0.5,1],[0,1.5],[null,1]]) {
    const bytes=packJsonToGlb({asset:{version:'2.0'},buffers:[{uri:'mesh.bin',byteLength:4}],
      bufferViews:[{buffer:0,byteOffset,byteLength}]});
    assert.equal(validateKhrGlb(bytes).valid,false);
  }
});
function append(buffer, type, size = 4) {
  const bytes = new Uint8Array(buffer.byteLength + 12);
  bytes.set(new Uint8Array(buffer));
  const view = new DataView(bytes.buffer);
  view.setUint32(8, bytes.length, true);
  view.setUint32(bytes.length - 12, size, true);
  view.setUint32(bytes.length - 8, type, true);
  bytes.set([1,2,3,4], bytes.length - 4);
  return bytes.buffer;
}

for (const [name, bytes] of [
  ['truncated payload', append(base, 123, 8)],
  ['unaligned chunk', append(base, 123, 3)],
  ['duplicate JSON', append(base, GLB_JSON_CHUNK)],
  ['duplicate BIN', append(append(base, GLB_BIN_CHUNK), GLB_BIN_CHUNK)],
  ['misplaced BIN', append(append(base, 123), GLB_BIN_CHUNK)],
  ['array root', packJsonToGlb([])],
]) test('rejects ' + name + ' before calling the mutator', () => {
  let calls = 0;
  assert.throws(() => patchGlbJsonChunk(bytes, () => calls++), KhrValidationError);
  assert.equal(calls, 0);
});

test('patching an offset view retains unknown chunks byte for byte', () => {
  const bytes = new Uint8Array(append(base, 123));
  const padded = new Uint8Array(bytes.length + 10);
  padded.set(bytes, 3);
  const result = patchGlbJsonChunk(padded.subarray(3,-7), json => json.extras = {note:'✓'});
  assert.deepEqual(new Uint8Array(result).slice(-12), bytes.slice(-12));
  assert.equal(parseGlbJson(result).extras.note, '✓');
});

test('authored motion and shape survive GLB export and loading', async () => {
  const scene = new Scene();
  const group = new Group();
  group.name = 'crate';
  scene.add(group);
  const shape = {type:'box',size:[1,2,3]};
  const bytes = await exportKhrGlb(scene, [{nodeName:'crate',motion:{mass:7,inertiaDiagonal:[2,3,4]},collider:{shape}}]);
  const report = validateKhrGlb(bytes);
  assert.ok(report.valid, report.issues.join('\n'));
  const bundle = await loadKhrGlb(bytes);
  try {
    const [body] = bundle.bodies;
    assert.equal(body.mass,7);
    assert.deepEqual(body.inertiaDiagonal,[2,3,4]);
    assert.deepEqual(body.colliders[0].shape,shape);
  } finally { disposeKhrBundle(bundle); }
});

test('schema and loader preserve systems, coupled limits and all drives independently of Rapier', async () => {
  const scene=new Scene(), parent=new Group(), child=new Group();
  parent.name='p'; child.name='c'; scene.add(parent,child);
  const systems=Array.from({length:20},(_,i)=>'system'+i);
  const bytes=await exportKhrGlb(scene,[
    {nodeName:'p',motion:{isKinematic:true}},
    {nodeName:'c',motion:{mass:0,inertiaDiagonal:[1,0,2]},collider:{shape:{type:'sphere',radius:1},collisionSystems:systems},
      joint:{kind:'prismatic',connectedNodeName:'p',axis:[1,0,0],drives:[
        {mode:'force',positionTarget:1,stiffness:2,maxForce:4},{mode:'acceleration',velocityTarget:2,damping:3}]}}
  ]);
  const edit=fn=>patchGlbJsonChunk(bytes,json=>fn(json.extensions.KHR_physics_rigid_bodies.physicsJoints[0]));
  const modified=edit(j=>{j.limits[1].max=1;j.extras={jointAxis:[1,2,3],custom:'preserved'};});
  assert.equal(validateKhrGlb(modified).valid,true);
  const asset=await loadKhrGlb(modified);
  assert.deepEqual(asset.collisionFilters[0].collisionSystems,systems);
  assert.equal(asset.bodies.find(b=>b.nodeName==='c').colliders[0].collisionFilter,0);
  assert.equal(asset.joints[0].drives.length,2);
  assert.equal(asset.joints[0].definition.extras.custom,'preserved');
  assert.match(asset.diagnostics.join(' '),/multi-axis|degrees of freedom/);
  disposeKhrBundle(asset);
  assert.equal(validateKhrGlb(edit(j=>j.limits=[{linearAxes:[3]}])).valid,false);
  assert.equal(validateKhrGlb(edit(j=>j.limits=[{linearAxes:[1],angularAxes:[0]}])).valid,false);
  const other=await loadKhrGlb(edit(j=>j.extras={jointAxis:[0,1,0]}));
  assert.deepEqual(other.joints[0].axis,[1,0,0]);
  assert.equal(other.joints[0].drives[0].maxForce,4);
  disposeKhrBundle(other);
});

test('buffer declarations must provide a usable length and external URI', () => {
  for (const buffer of [null, {}, {byteLength:0,uri:'b.bin'}, {byteLength:1.5,uri:'b.bin'},
    {byteLength:2}, {byteLength:2,uri:7}, {byteLength:2,uri:''}, {byteLength:2,uri:'   '}]) {
    const glb = packJsonToGlb({asset:{version:'2.0'},buffers:[{uri:'first.bin',byteLength:4},buffer]});
    assert.equal(validateKhrGlb(glb).valid,false);
  }
});

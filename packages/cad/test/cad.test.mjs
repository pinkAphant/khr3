import test from 'node:test';
import assert from 'node:assert/strict';
import { panelSolid, dragLandmark, boxMassProperties, drivenAxis } from '../dist/index.js';

test('a moved seam retains matching outer and inner positions in both solids', () => {
  const surface = {
    positions:[[0,0,0],[1,0,0],[1,1,0],[0,1,0]], offsets:Array(4).fill([0,0,-1]),
    triangles:[[0,1,2],[0,2,3]], faceTags:['left','right'],
  };
  for (const x of [1,1.4]) {
    surface.positions[2][0] = x;
    const [a,b] = surface.faceTags.map(id => panelSolid(surface,id,.01));
    for (const i of [0,2,-1,-3])
      assert.deepEqual(a.positions[a.sourceIds.indexOf(i)], b.positions[b.sourceIds.indexOf(i)]);
    assert.equal(a.triangles.length,8);
  }
  assert.throws(()=>panelSolid({...surface,faceTags:[]},'left',.01));
});

test('landmark motion projects and clamps in model space', () => {
  const h = {id:'span', value:1, min:0, max:2, tangent:[0,0,-2]};
  assert.equal(dragLandmark(h,[9,0,-1]),1.5);
  assert.equal(dragLandmark(h,[0,0,9]),0);
  assert.throws(()=>dragLandmark({...h,tangent:[0,0,0]},[0,0,1]));
});

test('SI mass, bounded travel and invalid inputs', () => {
  assert.deepEqual(boxMassProperties([1,1,1],6),{mass:6,inertiaDiagonal:[1,1,1]});
  assert.throws(()=>boxMassProperties([1,1,1],-1));
  const spec = {kind:'prismatic',axis:[0,-2,0],limits:[0,.35],positionTarget:1,stiffness:80,damping:10};
  const joint = drivenAxis(spec);
  assert.equal(joint.drive.positionTarget,.35);
  assert.equal(joint.drive.type,'linear');
  assert.deepEqual(joint.axis,[0,-1,0]);
  assert.throws(()=>drivenAxis({...spec,limits:[1,0]}));
});

import {BoxGeometry, SphereGeometry, CylinderGeometry, CapsuleGeometry} from 'three';
import {implicitCollider} from '../dist/index.js';
test('implicit recognition preserves offsets, material and uncertain geometry',()=>{
  const col = geo=>({shape:{type:'convexHull',vertices:geo.attributes.position.array,meshNodeName:'part'},
    localPosition:[1,0,0],localQuaternion:[0,0,0,1],friction:.3});
  const b=implicitCollider(col(new BoxGeometry(1,2,3).translate(2,0,0)));
  assert.equal(b.shape.type,'box');
  assert.equal(b.friction,.3);
  assert.deepEqual(b.localPosition,[3,0,0]);
  for (const [geo,type] of [[new SphereGeometry(1,16,16),'sphere'],
    [new CapsuleGeometry(1,2,4,16),'capsule'],[new CylinderGeometry(1,1,2,16),'cylinder'],
    [new CylinderGeometry(1,1,2,6),'convexHull']])
    assert.equal(implicitCollider(col(geo)).shape.type,type);
});

import {workstationSchema, cadValue, dragCadParam, declarePrimitive, primitiveCollider, panelCells, profileSolid, analyzeGeometry} from '../dist/index.js';
import {Group, Mesh} from 'three';
test('workstation data preserves independent extras and rejects missing keys',()=>{
  const input={domain:'marine',archetypes:['water/tug'],extras:{author:{label:'a'}}};
  const copy=workstationSchema(input,['water/tug']);
  copy.extras.author.label='b';
  assert.equal(input.extras.author.label,'a');
  assert.throws(()=>workstationSchema(input,[]));
});

test('cadValue, dragCadParam, primitiveCollider, panelCells and profileSolid uphold integer mm and open holes',()=>{
  const param={id:'spanMm',label:'Span',position:[0,0,0],tangent:[0,0,.001],value:1200,min:800,max:2000,
    quantity:'length',unit:'mm',default:1200,step:10,frame:'asset'};
  assert.equal(cadValue(param,1250),1250);
  assert.throws(()=>cadValue(param,1250.5));
  assert.equal(dragCadParam(param,[0,0,.044]),1240);

  const root=new Group(), g=new BoxGeometry(1,2,3);
  declarePrimitive(g,{type:'box',size:[1,2,3]});
  const m=new Mesh(g);
  m.position.set(0,1,0);
  root.add(m);
  const prim=primitiveCollider(m,root);
  assert.equal(prim.shape.type,'box');
  assert.deepEqual(prim.localPosition,[0,1,0]);

  const ring=profileSolid({name:'Ring',depthM:.08,densityKgM3:950,
    profile:{kind:'annulus',diameterM:.48,boreM:.2,segments:12}});
  assert.equal(ring.colliders.length,12);
  assert.equal(ring.colliders.every(c=>c.shape.type==='convexHull'),true);
  const diag=analyzeGeometry(ring.geometry);
  assert.equal(diag.finite,true);
  assert.ok(diag.signedVolume>0);

  const disk=profileSolid({name:'Disk',depthM:.08,densityKgM3:950,
    profile:{kind:'annulus',diameterM:.48,boreM:0,segments:12}});
  assert.equal(disk.colliders.length,1);
  assert.equal(disk.colliders[0].shape.type,'cylinder');
});

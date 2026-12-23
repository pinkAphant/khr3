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

import {workstationSchema} from '../dist/index.js';
test('workstation data preserves independent extras and rejects missing keys',()=>{
  const input={domain:'marine',archetypes:['water/tug'],extras:{author:{label:'a'}}};
  const copy=workstationSchema(input,['water/tug']);
  copy.extras.author.label='b';
  assert.equal(input.extras.author.label,'a');
  assert.throws(()=>workstationSchema(input,[]));
});

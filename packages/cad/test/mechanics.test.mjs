import assert from "node:assert/strict";
import test from "node:test";
import { Object3D } from "three";
import { computeAssemblyMassAndCom, computeCompositeMass, roadSuspension, solveWheelLoads, solidVolume } from "@khr3/cad/mechanics";

test("assembly COM includes rotated offsets and counts a rigid wheel only once", () => {
  const body = {object: new Object3D(), localPosition: [0,1,0], localQuaternion: [0,1,0,0], centerOfMass: [1,0,0], mass: 90,
    colliders: [{shape:{type:"box",size:[1,2,3]}}]};
  const wheel = {object:body.object, radius:0.4,width:0.2,position:[1,0,0]};
  assert.deepEqual(computeAssemblyMassAndCom([body],[wheel]),{totalDynamicMass:90,centerOfMass:[-1,1,0]});
  assert.equal(solidVolume(body),6);
  const result = computeCompositeMass([{center:[-1,1,0],massKg:90},{center:[1,0,0],massKg:10,articulated:true}]);
  assert.equal(result.totalMassKg,100);
  assert.equal(result.chassisMassKg,90);
});

test("quarter-car suspension balances static load and preserves authored hub height", () => {
  const spec = roadSuspension(1000,4,0.22,0.16);
  const wheels = Array.from({length:4},(_,i)=>({nodeName:String(i),position:[0,0.3,0],...spec}));
  const solved = solveWheelLoads(wheels,1000);
  for (const {springK,mountPos,cornerMassKg} of solved) {
    assert.ok(Math.abs(springK * spec.staticSag - cornerMassKg * 9.81) < 1e-9);
    assert.ok(Math.abs(mountPos[1] - spec.travel + spec.staticSag - 0.3) < 1e-9);
  }
  assert.throws(() => roadSuspension(0,0,0,0));
});

import { applyAssemblyEdits } from "@khr3/cad/mechanics";
import { compileCadDocument, resolveCadMeasurements } from "@khr3/cad";
import { disposeKhrBundle } from "@khr3/core/bundle";

test("assembly edits preserve drive mode, force limit and density-dependent rotational inertia", () => {
  const body = {nodeName:"panel", mass:6, inertiaDiagonal:[1,2,3],
    colliders:[{shape:{type:"box",size:[1,2,3]}}],
    joint:{kind:"revolute",axis:[0,1,0],limits:[-2,0],axes:["locked",[-2,0],"locked"],
      drives:[{mode:"force",maxForce:52}]}};
  const materials = {panel:{density:3,friction:.4}};
  assert.throws(()=>applyAssemblyEdits([body],{materials,joints:{missing:{}}}), /Missing driven joint/);
  assert.equal(body.mass,6);
  applyAssemblyEdits([body],{materials,joints:{panel:{fraction:.5,travel:.75}}});
  assert.equal(body.mass,18);
  assert.deepEqual(body.inertiaDiagonal,[3,6,9]);
  assert.equal(body.colliders[0].dynamicFriction,.4);
  assert.equal(body.joint.drive.mode,"force");
  assert.equal(body.joint.drive.maxForce,52);
  assert.equal(body.joint.drive.positionTarget,-.75);
  assert.deepEqual(body.joint.axes[1],[-1.5,0]);
});

test("native runtime bundle has the same resolved extras as a CAD export", () => {
  const input = {unit:"cm",value:37};
  const compiled = compileCadDocument({name:"probe",params:[{id:"width",label:"width",unit:"m",default:.4,min:.1,max:1}],
    extras:{probe:{$cad:"width",unit:"m"}},bodies:[{id:"slab",motion:"fixed",solids:[{kind:"box",size:["width",.2,.1]}]}]}, {width:input});
  const bundle = compiled.toBundle();
  try {
    assert.equal(bundle.scene.userData.probe,.37);
    assert.equal(bundle.scene.userData.khrCad.values.width,.37);
    assert.equal(bundle.bodies.length,1);
    assert.equal(resolveCadMeasurements({width:{unit:"m",input:.36+.01}}).width,.37);
    assert.equal(resolveCadMeasurements({width:{unit:"m",input:.1+.2}}).width,.3);
  } finally {disposeKhrBundle(bundle);}
});

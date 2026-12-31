import { test } from "node:test";
import assert from "node:assert/strict";
import { Group, Mesh, BoxGeometry, MeshBasicMaterial, DataTexture } from "three";
import { exportKhrGlb } from "@khr3/core";
import { loadKhrGlb, cloneKhrBundle, disposeKhrBundle, claimBundleMount, releaseBundleMount } from "@khr3/core/bundle";

test("headless textured articulated bundle preserves materials, joints and ownership", async () => {
  const root = new Group();
  const map = new DataTexture(new Uint8Array([1, 2, 3, 255]), 1, 1);
  const base = new Mesh(new BoxGeometry(), new MeshBasicMaterial({ map }));
  base.name = "base";
  const door = new Mesh(new BoxGeometry());
  door.name = "door";
  door.position.x = 1;
  root.add(base, door);
  const collider = { shape: { type: "box", size: [1, 1, 1] }, friction: 0.4 };
  const bytes = await exportKhrGlb(root, [
    { node: base, motion: { isKinematic: true }, collider },
    { node: door, motion: { mass: 5 }, collider, joint: {
      kind: "revolute", connectedNodeName: "base", axis: [0, 1, 0], limits: [-1, 1]
    } },
  ], { author: "test" });
  const bundle = await loadKhrGlb(new Uint8Array(bytes));
  assert.equal(bundle.json.images[0].mimeType, "image/png");
  assert.equal(bundle.scene.userData.author, "test");
  assert.equal(bundle.bodies.length, 2);
  assert.equal(bundle.joints[0].kind, "revolute");
  const clone = cloneKhrBundle(bundle);
  assert.notEqual(clone.bodies[0].object, bundle.bodies[0].object);
  assert.equal(clone.scene.getObjectByName(bundle.bodies[0].object.name), clone.bodies[0].object);
  claimBundleMount(clone, "first");
  assert.throws(() => claimBundleMount(clone, "second"));
  releaseBundleMount(clone);
  let count = 0;
  bundle.scene.getObjectByName("base").geometry.addEventListener("dispose", () => count++);
  disposeKhrBundle(bundle);
  assert.equal(count, 0);
  disposeKhrBundle(clone);
  disposeKhrBundle(clone);
  assert.equal(count, 1);
  assert.throws(() => cloneKhrBundle(bundle), /disposed/);
});

test("bundle admission rejects truncated input", async () => {
  await assert.rejects(loadKhrGlb(new Uint8Array(11)), /GLB/i);
});

test("compiled and loaded assemblies share collider transforms, joint frames and sockets", async () => {
  const {compileKhrBundle, collectCanonicalSockets} = await import("@khr3/core/bundle");
  const root = new Group();
  const base = new Group();
  base.name = "base";
  const arm = new Group();
  arm.name = "arm";
  arm.position.x = 1;
  const pivot = new Group();
  pivot.name = "Socket_Grip";
  pivot.position.z = 0.5;
  arm.add(pivot);
  root.add(base, arm);
  const specs = [
    {node:base, motion:{isKinematic:true}},
    {node:arm, motion:{mass:2}, joint:{connectedNode:base, kind:"revolute",axis:[0,1,0],limits:[0,1.2]}},
    {node:pivot, collider:{shape:{type:"sphere",radius:0.25}}},
  ];
  const live = compileKhrBundle(root,specs);
  const loaded = await loadKhrGlb(await exportKhrGlb(root,specs));
  assert.deepEqual(live.joints,loaded.joints);
  const armOf = asset => asset.bodies.find(b => b.nodeName === "arm");
  assert.deepEqual(armOf(live).colliders, armOf(loaded).colliders);
  const {socketPoses} = collectCanonicalSockets(live.scene,null,new Set(live.bodies.map(b => b.object)));
  assert.equal(socketPoses.Grip.parentPartName,"arm");
  assert.deepEqual(socketPoses.Grip.position,[1,0,0.5]);
  assert.equal(root.children.length,2);
});

import { exportKhrBundle, compileKhrBundle } from "@khr3/core/bundle";
import { validateGlbBinary, validateJointGraph } from "@khr3/core/glb";

test("bundle export retains offset attachment frames, mass and sensor identity", async () => {
  const root = new Group(), base = new Mesh(new BoxGeometry()), arm = new Mesh(new BoxGeometry());
  base.name = "base";
  arm.name = "arm";
  arm.position.x = 1;
  const socket = new Group();
  socket.name = "trigger";
  arm.add(socket);
  root.add(base, arm);
  const collider = {shape:{type:"box", size:[1,1,1]}};
  const bundle = compileKhrBundle(root, [
    {node:base, motion:{isKinematic:true}, collider},
    {node:arm, motion:{mass:3}, collider, joint:{connectedNode:base, kind:"revolute",
      frame:{translation:[-0.4,0,0]}, axis:[0,1,0], limits:[0,1.2]}},
    {node:socket, trigger:{shape:{type:"sphere",radius:0.2}}},
  ]);
  const original = base.children.slice();
  const bytes = await exportKhrBundle(bundle,{nodes:[{nodeName:"trigger",extras:{label:"contact"}}]});
  assert.deepEqual(base.children,original);
  const loaded = await loadKhrGlb(bytes);
  assert.deepEqual(loaded.joints[0].anchor1,[0.6,0,0]);
  assert.deepEqual(loaded.joints[0].anchor2,[-0.4,0,0]);
  assert.equal(loaded.triggers.length,1);
  assert.equal(loaded.triggers[0].object.userData.label,"contact");
  assert.equal(loaded.bodies.find(b=>b.nodeName==="arm").mass,3);
  const report = validateGlbBinary(new Uint8Array(bytes));
  assert.ok(report.valid,report.errors.join(", "));
  assert.equal(report.stats.triangles,24);
  await assert.rejects(exportKhrBundle(bundle,{nodes:[{nodeName:"missing",motion:{mass:1}}]}));
  assert.deepEqual(base.children,original);
  disposeKhrBundle(loaded);
  disposeKhrBundle(bundle);
});

test("CAD inspection reports cycles and truncated binary data", () => {
  const nodes = [1,0].map(connectedNode => ({extensions:{KHR_physics_rigid_bodies:{joint:{connectedNode}}}}));
  assert.match(validateJointGraph(nodes).join(),/cycle/);
  assert.equal(validateGlbBinary(new Uint8Array(9)).valid,false);
});

test("a closed three-body linkage keeps all links and distinct authored densities", async () => {
  const root = new Group();
  const parts = ["A","B","C"].map(name => Object.assign(new Group(),{name}));
  root.add(...parts);
  const bundle = compileKhrBundle(root,parts.map((node,i)=>({
    node,motion:{mass:2},collider:{shape:{type:"sphere",radius:0.5}},
    joint:{connectedNode:parts[(i+1)%3],kind:"fixed"},
  })));
  const body = bundle.bodies.find(b=>b.nodeName==="A");
  body.colliders[0].density = 900;
  body.colliders.push({...body.colliders[0],density:450,localPosition:[0,0,1]});
  assert.equal(bundle.joints.length,3);
  const restored = await loadKhrGlb(await exportKhrBundle(bundle));
  assert.equal(restored.joints.length,3);
  assert.deepEqual(restored.bodies.find(b=>b.nodeName==="A").colliders.map(c=>c.density).sort(),[450,900]);
  disposeKhrBundle(restored);
  disposeKhrBundle(bundle);
});

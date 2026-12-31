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

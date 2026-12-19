import test from "node:test";
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { createRef } from "react";
import { RigidBody, CuboidCollider } from "@react-three/rapier";
import { KhrGlb } from "../../../dist/index.js";
import {
  CAR_RECIPE_PRESETS,
  buildVehicle,
  compileKolmogorovCarBundle,
  compileKolmogorovRecipeBundle,
  disposeRigBundle,
  exportKolmogorovCarGlb,
  loadKhrGlb,
  rigToKhrBundle,
} from "../dist/index.js";
import { createElement, mount, physics, Stepper } from "./helpers/r3f.mjs";

const sha256 = bytes => createHash("sha256").update(bytes).digest("hex");

test("cars: compiled car bundle is deterministic and carries the ecctrl wheel metadata", () => {
  const a = compileKolmogorovCarBundle(0x1a2b3c);
  const b = compileKolmogorovCarBundle(0x1a2b3c);
  assert.equal(a.bodies.length, 9);
  assert.equal(a.wheels.length, 4);
  assert.equal(a.joints?.length ?? a.bodies.filter(body => body.joint).length, 8);
  assert.ok(a.totalDynamicMass > 1000, `dynamic mass ${a.totalDynamicMass}`);
  assert.ok(a.centerOfMass.every(Number.isFinite));
  assert.ok(a.tune, "car tune is attached for EcctrlVehicle carConfig");
  for (const wheel of a.wheels) {
    assert.ok(wheel.radius > 0 && wheel.width > 0 && wheel.travel > 0);
    assert.ok(wheel.springK > 0 && wheel.dampingC > 0, "solveWheelLoads sized the suspension");
    assert.ok(["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"].includes(wheel.nodeName));
  }
  const fingerprint = bundle => JSON.stringify(bundle.bodies.map(body => [body.nodeName, body.mass, body.localPosition, body.localQuaternion, body.colliders.length]));
  assert.deepEqual(fingerprint(a), fingerprint(b), "same gene compiles to the same bodies");
  disposeRigBundle(a);
  disposeRigBundle(b);
});

test("cars: archetypes, recipes and gene export all compile and round-trip through GLB", async () => {
  for (const id of ["pickup", "pickup-ext", "car-2door-trunk", "car-4door-trunk", "minivan", "suv-4door"]) {
    const rig = buildVehicle(id);
    const bundle = rigToKhrBundle(rig, true);
    assert.ok(bundle.bodies.length >= 2, `${id} has bodies`);
    assert.ok(bundle.wheels.length === 4, `${id} has 4 wheels`);
    disposeRigBundle(bundle);
  }
  for (const slug of Object.keys(CAR_RECIPE_PRESETS).slice(0, 3)) {
    const bundle = compileKolmogorovRecipeBundle(slug);
    assert.ok(bundle.bodies.length >= 2, `${slug} compiled`);
    disposeRigBundle(bundle);
  }

  const glb = await exportKolmogorovCarGlb(0);
  const loaded = await loadKhrGlb(glb);
  assert.equal(loaded.bodies.length, 9);
  assert.equal(loaded.joints.length, 8);
  assert.ok(loaded.json.extensionsUsed.includes("KHR_physics_rigid_bodies"));
  assert.ok(loaded.bodies.every(body => body.colliders.length > 0), "every body has KHR colliders");
  const wheelNodes = loaded.json.nodes.filter(node => node.extras?.ecctrl?.radius !== undefined);
  assert.equal(wheelNodes.length, 4);
  for (const node of wheelNodes) {
    assert.ok(node.extras.ecctrl.springK > 0 && node.extras.ecctrl.dampingC > 0);
    assert.ok(node.extras.ecctrl.travel > 0);
  }
  const glbAgain = await exportKolmogorovCarGlb(0);
  assert.equal(sha256(glb), sha256(glbAgain), "GLB export is byte-deterministic");
});

test("cars: compiled GLB mounts into KhrGlb and simulates in real Rapier under manual stepping", async () => {
  const glb = await exportKolmogorovCarGlb(0);
  const src = `data:model/gltf-binary;base64,${Buffer.from(glb).toString("base64")}`;
  let asset;
  let resolveAsset;
  const assetReady = new Promise(resolve => { resolveAsset = resolve; });
  const ref = createRef();
  const element = physics([
    createElement(Stepper),
    createElement(
      RigidBody,
      { type: "fixed", colliders: false, position: [0, -0.7, 0] },
      createElement(CuboidCollider, { args: [20, 0.1, 20] }),
    ),
    createElement(KhrGlb, {
      src,
      ref,
      onAsset: value => { asset = value; resolveAsset(value); },
    }),
  ], { gravity: [0, -9.81, 0] });
  const scene = await mount(element);
  await assetReady;
  assert.equal(asset.bodies.length, 9, "all 9 physics bodies mounted");
  const chassis = asset.bodies.find(body => body.object.name === "Chassis");
  assert.ok(chassis?.ref.current, "chassis rigid body exists");
  const startY = chassis.ref.current.translation().y;
  await scene.advance(150);
  const end = chassis.ref.current.translation();
  assert.ok(end.y < startY, "chassis falls under gravity");
  assert.ok(end.y > -0.7, "chassis is stopped by the ground");
  assert.ok(Math.abs(chassis.ref.current.linvel().y) < 0.2, "chassis comes to rest on the ground");
  await scene.unmount();
});

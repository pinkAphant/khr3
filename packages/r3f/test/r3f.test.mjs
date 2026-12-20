import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { CuboidCollider, RigidBody } from "@react-three/rapier";
import RAPIER from "@dimforge/rapier3d-compat";
import { decomposeTaperedCapsule, exportKhrGlb, taperedCapsuleMassProperties } from "../../core/dist/index.js";
import * as r3fPkg from "../dist/index.js";
import { createElement, mount, physics, Stepper } from "./helpers/r3f.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const fixturesDir = path.join(__dirname, "../../core/test/fixtures");

function toDataUri(bytes) {
  return `data:model/gltf-binary;base64,${Buffer.from(bytes).toString("base64")}`;
}

test("r3f 1: public barrel stays thin (<KhrGlb />, readScene, resolveCollisionGroups) and keeps applyBodyMotion private", () => {
  assert.equal(typeof r3fPkg.KhrGlb, "function");
  assert.equal(typeof r3fPkg.readScene, "function");
  assert.equal(typeof r3fPkg.resolveCollisionGroups, "function");
  assert.equal("applyBodyMotion" in r3fPkg, false, "applyBodyMotion must remain private to KhrGlb");
});

test("r3f 2: <KhrGlb /> mounts official Khronos MotionProperties.glb and simulates in real Rapier WASM", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "MotionProperties.glb"));
  let asset;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(bytes),
        onAsset: (value) => {
          asset = value;
          resolveAsset(value);
        },
      }),
    ]),
  );
  await ready;

  const balloon = asset.bodies.find((b) => b.object.name === "Balloon_GravityFactor")?.ref.current;
  const wobbly = asset.bodies.find((b) => b.object.name === "WobbyToy_ModifiedCOM")?.ref.current;
  const wheel = asset.bodies.find((b) => b.object.name === "Wheel_InfiniteMassFiniteInertia")?.ref.current;
  assert.ok(balloon && wobbly && wheel, "mounted official MotionProperties rigid bodies");
  assert.ok(Math.abs(wobbly.mass() - 1) < 1e-4, `wobbly mass=${wobbly.mass()}`);
  assert.ok(Math.abs(wobbly.localCom().y - -0.35) < 1e-4, `wobbly CoM.y=${wobbly.localCom().y}`);

  const upVec = (rb) => {
    const q = rb.rotation();
    return new THREE.Vector3(0, 1, 0).applyQuaternion(new THREE.Quaternion(q.x, q.y, q.z, q.w));
  };
  assert.ok(upVec(wobbly).y < 0.35, `wobbly spawns tilted sideways (up.y=${upVec(wobbly).y})`);

  const balloonStartY = balloon.translation().y;
  const wheelStartY = wheel.translation().y;
  let peakUpY = -1;
  let minUpX = Infinity;
  let maxUpX = -Infinity;
  for (let i = 0; i < 240; i++) {
    await scene.advance(1);
    if (i >= 60) {
      const u = upVec(wobbly);
      if (u.y > peakUpY) peakUpY = u.y;
      if (u.x < minUpX) minUpX = u.x;
      if (u.x > maxUpX) maxUpX = u.x;
    }
  }
  assert.ok(peakUpY > 0.99, `smooth C^inf ball cap swings cleanly through vertical +Y (peakUpY=${peakUpY})`);
  assert.ok(minUpX < -0.2 && maxUpX > 0.2, `roly-poly oscillates across both sides of vertical ([${minUpX}, ${maxUpX}])`);
  assert.ok(balloon.translation().y > balloonStartY + 0.1, "balloon rises under gravityFactor -0.5");
  assert.ok(Math.abs(wheel.translation().y - wheelStartY) < 1e-6, "mass=0 wheel stays fixed in translation");
  await scene.unmount();
});

test("r3f 3: <KhrGlb /> preserves unit-density volume-ratio mass distribution across unequal compound colliders", async () => {
  const root = new THREE.Scene();
  const compound = new THREE.Group();
  compound.name = "CompoundChassis";
  const hull = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 2)); // volume = 8
  hull.name = "Hull";
  const latch = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.2, 0.2)); // volume = 0.008
  latch.name = "Latch";
  latch.position.set(4, 0, 0);
  compound.add(hull, latch);
  root.add(compound);

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "CompoundChassis",
      motion: { mass: 800.8 },
    },
    {
      nodeName: "Hull",
      collider: { shape: { type: "box", size: [2, 2, 2] } },
    },
    {
      nodeName: "Latch",
      collider: { shape: { type: "box", size: [0.2, 0.2, 0.2] } },
    },
  ]);

  let asset;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(glb),
        onAsset: (value) => {
          asset = value;
          resolveAsset(value);
        },
      }),
    ]),
  );
  await ready;

  const body = asset.bodies.find((b) => b.object.name === "CompoundChassis")?.ref.current;
  assert.ok(body);
  assert.ok(Math.abs(body.mass() - 800.8) < 1e-2, `total mass=${body.mass()}`);
  // Volume-weighted CoM.x = (800 * 0 + 0.8 * 4) / 800.8 = 3.2 / 800.8 ≈ 0.003996 (NOT 2.0 from equal 1/N split!)
  assert.ok(Math.abs(body.localCom().x - 3.2 / 800.8) < 1e-3, `volume-weighted CoM.x=${body.localCom().x}`);
  await scene.unmount();
});

test("r3f 4: un-overridden tapered capsule (motion: {}) zeros RoundCone mass and exposes exact solid-of-revolution massProps in onAsset", async () => {
  const root = new THREE.Scene();
  const node = new THREE.Object3D();
  node.name = "DefaultDensityTapered";
  root.add(node);

  const h = 0.5498, rb = 0.389, rt = 0.25;
  const glb = await exportKhrGlb(root, [
    {
      nodeName: "DefaultDensityTapered",
      motion: {},
      collider: { shape: { type: "capsule", height: h, radiusBottom: rb, radiusTop: rt } },
    },
  ]);

  let asset;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(glb),
        onAsset: (value) => {
          asset = value;
          resolveAsset(value);
        },
      }),
    ]),
  );
  await ready;

  const body = asset.bodies[0].ref.current;
  const mp = taperedCapsuleMassProperties(h, rb, rt);
  assert.equal(body.numColliders(), 2);
  assert.equal(body.collider(1).mass(), 0, "RoundConeCollider explicitly zeroed so 0.00975 core mass never leaks");
  assert.ok(Math.abs(body.mass() - mp.volume) < 1e-6, `mass=${body.mass()} vs ${mp.volume}`);
  assert.ok(Math.abs(body.localCom().y - mp.centerY) < 1e-6, `comY=${body.localCom().y} vs ${mp.centerY}`);
  assert.ok(Math.abs(body.principalInertia().x - mp.ixx) < 1e-6, `ixx=${body.principalInertia().x} vs ${mp.ixx}`);
  assert.ok(Math.abs(body.principalInertia().y - mp.iyy) < 1e-6, `iyy=${body.principalInertia().y} vs ${mp.iyy}`);
  await scene.unmount();
});

test("r3f 5: Ball + RoundCone analytical tapered capsule is SO(2) rotationally symmetric across all azimuths in Rapier raycasts", () => {
  const h = 0.5498, rb = 0.389, rt = 0.25;
  const parts = decomposeTaperedCapsule(h, rb, rt);
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
  world.createCollider(RAPIER.ColliderDesc.ball(parts.ball.radius).setTranslation(0, parts.ball.y, 0), body);
  world.createCollider(
    RAPIER.ColliderDesc.roundCone(parts.cone.halfHeight, parts.cone.baseRadius, parts.cone.borderRadius)
      .setDensity(0)
      .setTranslation(0, parts.cone.y, 0),
    body,
  );
  world.step();

  const sinT = (rb - rt) / h;
  const cosT = Math.sqrt(1 - sinT * sinT);
  const y1 = -h / 2 + rb * sinT, r1 = rb * cosT;
  const y2 = h / 2 + rt * sinT, r2 = rt * cosT;
  const exactRadiusAtY = (y) =>
    y <= y1 ? Math.sqrt(rb * rb - (y + h / 2) ** 2) : y >= y2 ? Math.sqrt(rt * rt - (y - h / 2) ** 2) : r1 + ((y - y1) / (y2 - y1)) * (r2 - r1);
  const castRadius = (y, phi) => {
    const dx = Math.cos(phi), dz = Math.sin(phi);
    const hit = world.castRay(new RAPIER.Ray({ x: 2 * dx, y, z: 2 * dz }, { x: -dx, y: 0, z: -dz }), 4, true);
    assert.ok(hit);
    return 2 - hit.timeOfImpact;
  };
  for (const y of [-0.45, y1, 0.5 * (y1 + y2), y2, 0.42]) {
    const r0 = castRadius(y, 0);
    const rMid = castRadius(y, Math.PI / 24);
    assert.ok(Math.abs(r0 - rMid) < 1e-6, `SO(2) rotational invariance at y=${y}`);
    assert.ok(Math.abs(rMid - exactRadiusAtY(y)) < 2.5e-4);
  }
  world.free();
});

test("r3f 6: Kolmo pickup.glb mounts all 9 bodies, 8 live joints, and custom ecctrl/ikSockets extras in <KhrGlb /> and drops cleanly onto ground", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "pickup.glb"));
  let asset;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(
        RigidBody,
        { type: "fixed", colliders: false, position: [0, -0.7, 0] },
        createElement(CuboidCollider, { args: [20, 0.1, 20] }),
      ),
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(bytes),
        onAsset: (value) => {
          asset = value;
          resolveAsset(value);
        },
      }),
    ]),
  );
  await ready;

  assert.equal(asset.bodies.length, 9, "all 9 pickup rigid bodies mounted");
  assert.equal(asset.joints.length, 8, "all 8 pickup panel hinge joints parsed");
  assert.ok(asset.joints.every((j) => j.ref.current !== null), "all 8 Rapier ImpulseJoint handles live");
  assert.ok(asset.scene.userData.tune && asset.scene.userData.ikSockets, "scene userData extras intact on <KhrGlb />");

  const chassis = asset.bodies.find((b) => b.object.name === "Chassis");
  assert.ok(chassis?.ref.current);
  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const w = asset.scene.getObjectByName(wheelName);
    assert.ok(w?.userData?.ecctrl?.springK > 0, `${wheelName} ecctrl wheel extras intact under mounted <KhrGlb />`);
  }

  const startY = chassis.ref.current.translation().y;
  await scene.advance(120);
  const endY = chassis.ref.current.translation().y;
  assert.ok(endY < startY && endY > -0.7, `pickup chassis settled on ground (startY=${startY}, endY=${endY})`);
  await scene.unmount();
});

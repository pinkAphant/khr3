import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { createRef } from "react";
import * as THREE from "three";
import { useFrame } from "@react-three/fiber";
import { CuboidCollider, RigidBody, useRapier } from "@react-three/rapier";
import RAPIER from "@dimforge/rapier3d-compat";
import {
  decomposeTaperedCapsule,
  exportKhrGlb,
  loadKhrGlb,
  roundHullMassProperties,
  taperedCapsuleMassProperties,
  taperedCylinderMassProperties,
} from "../../core/dist/index.js";
import * as r3fPkg from "../dist/index.js";
import { createElement, mount, physics, Stepper } from "./helpers/r3f.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const fixturesDir = path.join(__dirname, "../../core/test/fixtures");

function toDataUri(bytes) {
  return `data:model/gltf-binary;base64,${Buffer.from(bytes).toString("base64")}`;
}

test("r3f 1: public barrel exposes composable 0.22.0 primitives and body-motion helpers", () => {
  assert.equal(typeof r3fPkg.KhrGlb, "function");
  assert.equal(typeof r3fPkg.KhrScene, "function");
  assert.equal(typeof r3fPkg.KhrCollider, "function");
  assert.equal(typeof r3fPkg.KhrJoint, "function");
  assert.equal(typeof r3fPkg.applyKhrBodyMass, "function");
  assert.equal(typeof r3fPkg.applyKhrBodyVelocities, "function");
  assert.equal(typeof r3fPkg.isLiveRapierBody, "function");
  assert.equal(typeof r3fPkg.readScene, "function");
  assert.equal(typeof r3fPkg.resolveCollisionGroups, "function");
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

test("r3f 7: 1-ULP TRS uniform scale stays analytical, hull fallbacks carry exact closed-form massProps, mass=0 preserves custom CoM, and inline onAsset re-render preserves live velocity", async () => {
  const root = new THREE.Scene();

  // 1-ULP f32 jitter from rotated TRS decomposition (exact values from Khronos MotionProperties.glb node 7: 1.14e-7 <= SCALE_UNIFORM_TOL=1e-6)
  const jitterTapered = new THREE.Object3D();
  jitterTapered.name = "JitterTapered";
  jitterTapered.quaternion.setFromEuler(new THREE.Euler(0.4, -0.7, 1.1));
  jitterTapered.scale.set(0.26224279403686523, 0.26224276423454285, 0.26224279403686523);
  root.add(jitterTapered);

  // Intentional anisotropy above SCALE_UNIFORM_TOL=1e-6 (e.g. 2e-5 relative difference) routes to roundHull + roundHullMassProperties
  const anisoTapered = new THREE.Object3D();
  anisoTapered.name = "AnisoTapered";
  anisoTapered.position.set(1.5, 0, 0);
  anisoTapered.scale.set(1, 1, 1.00002);
  root.add(anisoTapered);

  // Flat-ended tapered cylinder frustum + rotated offset child triaxial ellipsoid
  const frustum = new THREE.Object3D();
  frustum.name = "Frustum";
  frustum.position.set(3, 0, 0);
  root.add(frustum);

  const ellipsoidBodyNode = new THREE.Object3D();
  ellipsoidBodyNode.name = "EllipsoidBody";
  ellipsoidBodyNode.position.set(6, 0, 0);
  const ellipsoidColNode = new THREE.Object3D();
  ellipsoidColNode.name = "EllipsoidCol";
  ellipsoidColNode.position.set(1.2, -0.4, 0.8);
  ellipsoidColNode.quaternion.setFromEuler(new THREE.Euler(0.7, -1.1, 0.5));
  ellipsoidColNode.scale.set(1, 2, 3);
  ellipsoidBodyNode.add(ellipsoidColNode);
  root.add(ellipsoidBodyNode);

  // Off-axis centerOfMass override (central principal inertia preserved without diagonal-only Steiner distortion)
  const offAxis = new THREE.Object3D();
  offAxis.name = "OffAxisComBox";
  offAxis.position.set(9, 0, 0);
  root.add(offAxis);

  // Infinite translational mass (mass: 0) with custom centerOfMass pivot and collider-derived finite anisotropic inertia
  const pin = new THREE.Object3D();
  pin.name = "PinnedPendulum";
  pin.position.set(12, 4, -2);
  root.add(pin);

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "JitterTapered",
      motion: {},
      collider: { shape: { type: "capsule", height: 0.6, radiusBottom: 0.4, radiusTop: 0.25 } },
    },
    {
      nodeName: "AnisoTapered",
      motion: {},
      collider: { shape: { type: "capsule", height: 0.6, radiusBottom: 0.4, radiusTop: 0.25 } },
    },
    {
      nodeName: "Frustum",
      motion: { linearVelocity: [4, 0, 0] },
      collider: { shape: { type: "cylinder", height: 1.0, radiusBottom: 0.25, radiusTop: 0.5 } },
    },
    {
      nodeName: "EllipsoidBody",
      motion: {},
    },
    {
      nodeName: "EllipsoidCol",
      collider: { shape: { type: "sphere", radius: 0.5 } },
    },
    {
      nodeName: "OffAxisComBox",
      motion: { mass: 12, centerOfMass: [0.25, -0.35, 0.15] },
      collider: { shape: { type: "box", size: [1, 2, 3] } },
    },
    {
      nodeName: "PinnedPendulum",
      motion: { mass: 0, centerOfMass: [0, -0.5, 0], gravityFactor: 0 },
      collider: { shape: { type: "box", size: [1, 2, 3] } },
    },
  ]);

  const src = toDataUri(glb);
  let asset;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, {
        src,
        onAsset: (value) => {
          asset = value;
          resolveAsset(value);
        },
      }),
    ]),
  );
  await ready;

  const byName = (n) => asset.bodies.find((b) => b.object.name === n)?.ref.current;
  const jitterBody = byName("JitterTapered");
  assert.equal(jitterBody.numColliders(), 2, "1-ULP TRS uniform scale (<= 1e-6) mounts analytical Ball + RoundCone");

  const anisoBody = byName("AnisoTapered");
  assert.equal(anisoBody.numColliders(), 1, "2e-5 anisotropy (> 1e-6) routes to roundHull ConvexHullCollider");
  const expAniso = roundHullMassProperties({ type: "capsule", height: 0.6, radiusBottom: 0.4, radiusTop: 0.25 }, 1, 1, 1.00002);
  assert.ok(Math.abs(anisoBody.mass() - expAniso.volume) < 1e-6);

  const frustumBody = byName("Frustum");
  const expectedFrustum = taperedCylinderMassProperties(1.0, 0.25, 0.5);
  assert.ok(Math.abs(frustumBody.mass() - expectedFrustum.volume) < 1e-6, "exact frustum volume (no -0.64% 32-gon undercount)");
  assert.ok(Math.abs(frustumBody.localCom().y - expectedFrustum.centerY) < 1e-6, "exact frustum centerY");
  assert.ok(Math.abs(frustumBody.principalInertia().x - expectedFrustum.ixx) < 1e-6, "exact frustum ixx");
  assert.ok(Math.abs(frustumBody.principalInertia().y - expectedFrustum.iyy) < 1e-6, "exact frustum iyy (no -1.28% 32-gon undercount)");

  // Verify full 3x3 rotated central inertia tensor R_b * diag(I_b) * R_b^T on rotated + offset child triaxial ellipsoid collider
  const ellBody = byName("EllipsoidBody");
  const expectedEll = roundHullMassProperties({ type: "sphere", radius: 0.5 }, 1, 2, 3);
  assert.ok(Math.abs(ellBody.mass() - expectedEll.volume) < 1e-5, "exact triaxial ellipsoid volume");
  assert.ok(
    Math.hypot(ellBody.localCom().x - 1.2, ellBody.localCom().y - -0.4, ellBody.localCom().z - 0.8) < 1e-5,
    "offset child ellipsoid CoM in body frame",
  );
  const rf = ellBody.principalInertiaLocalFrame();
  const rI = ellBody.principalInertia();
  const mRotRapier = new THREE.Matrix3().setFromMatrix4(
    new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(rf.x, rf.y, rf.z, rf.w)),
  );
  const tensorRapier = mRotRapier
    .clone()
    .multiply(new THREE.Matrix3().set(rI.x, 0, 0, 0, rI.y, 0, 0, 0, rI.z))
    .multiply(mRotRapier.clone().transpose());
  const mRotExact = new THREE.Matrix3().setFromMatrix4(
    new THREE.Matrix4().makeRotationFromQuaternion(ellipsoidColNode.quaternion),
  );
  const tensorExact = mRotExact
    .clone()
    .multiply(new THREE.Matrix3().set(expectedEll.ixx, 0, 0, 0, expectedEll.iyy, 0, 0, 0, expectedEll.izz))
    .multiply(mRotExact.clone().transpose());
  for (let i = 0; i < 9; i++) {
    assert.ok(
      Math.abs(tensorRapier.elements[i] - tensorExact.elements[i]) < 1e-5,
      `rotated ellipsoid 3x3 inertia tensor[${i}] matches R * diag(I) * R^T`,
    );
  }

  // Box(1, 2, 3) with mass=12 has central principal inertia [12*(4+9)/12, 12*(1+9)/12, 12*(1+4)/12] = [13, 10, 5]
  const offAxisBody = byName("OffAxisComBox");
  const boxI = [offAxisBody.principalInertia().x, offAxisBody.principalInertia().y, offAxisBody.principalInertia().z].sort((a, b) => a - b);
  assert.ok(Math.abs(boxI[0] - 5) < 1e-4 && Math.abs(boxI[1] - 10) < 1e-4 && Math.abs(boxI[2] - 13) < 1e-4);

  // Live Rapier WASM rotational & impulsive dynamics on mass: 0 + custom centerOfMass = (0, -0.5, 0) + box [1, 2, 3] (V=6, I=[6.5, 5.0, 2.5]):
  const pinBody = byName("PinnedPendulum");
  assert.equal(pinBody.mass(), 0);
  assert.equal(pinBody.invMass(), 0);
  assert.ok(Math.abs(pinBody.localCom().y - -0.5) < 1e-6);
  assert.ok(
    Math.abs(pinBody.principalInertia().x - 6.5) < 1e-5 &&
      Math.abs(pinBody.principalInertia().y - 5.0) < 1e-5 &&
      Math.abs(pinBody.principalInertia().z - 2.5) < 1e-5,
  );
  const pinnedWorldCom = { ...pinBody.worldCom() };
  assert.ok(Math.hypot(pinnedWorldCom.x - 12, pinnedWorldCom.y - 3.5, pinnedWorldCom.z - -2) < 1e-5);

  // 1) Pure linear impulse at worldCom -> zero translation and zero rotation
  pinBody.applyImpulseAtPoint({ x: 500, y: -300, z: 200 }, pinnedWorldCom, true);
  assert.equal(Math.hypot(pinBody.linvel().x, pinBody.linvel().y, pinBody.linvel().z), 0);
  assert.equal(Math.hypot(pinBody.angvel().x, pinBody.angvel().y, pinBody.angvel().z), 0);

  // 2) Off-center impulse J=(13,0,0) at lever arm r=(0,+0.5,0) above worldCom -> r x J = (0,0,-6.5), angvel.z = -6.5 / 2.5 = -2.6 rad/s
  pinBody.applyImpulseAtPoint(
    { x: 13, y: 0, z: 0 },
    { x: pinnedWorldCom.x, y: pinnedWorldCom.y + 0.5, z: pinnedWorldCom.z },
    true,
  );
  assert.equal(Math.hypot(pinBody.linvel().x, pinBody.linvel().y, pinBody.linvel().z), 0);
  assert.ok(Math.abs(pinBody.angvel().z - -2.6) < 1e-5, `expected angvel.z=-2.6, got ${pinBody.angvel().z}`);

  // Advance 30 frames (0.5 s): verify Frustum gravity velocity, PinnedPendulum fixed worldCom + 0.5 m body-origin orbit, and onAsset re-render safety
  await scene.advance(30);
  const wcAfter = pinBody.worldCom();
  const trAfter = pinBody.translation();
  assert.ok(
    Math.hypot(wcAfter.x - pinnedWorldCom.x, wcAfter.y - pinnedWorldCom.y, wcAfter.z - pinnedWorldCom.z) < 1e-6,
    "mass=0 worldCom stays pinned under dynamic rotation",
  );
  assert.ok(
    Math.abs(Math.hypot(trAfter.x - wcAfter.x, trAfter.y - wcAfter.y, trAfter.z - wcAfter.z) - 0.5) < 1e-5,
    "body origin orbits pinned worldCom at exact 0.5 m CoM lever arm",
  );
  assert.ok(Math.abs(trAfter.x - 12) > 0.2, "pinned body rotated significantly around worldCom");

  const vyBefore = frustumBody.linvel().y;
  assert.ok(vyBefore < -2, `frustum acquired downward velocity (${vyBefore})`);
  let callbackCalls = 0;
  await scene.update(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, {
        src,
        onAsset: () => {
          callbackCalls++;
        },
      }),
    ]),
  );
  assert.equal(callbackCalls, 1, "fresh onAsset callback notified");
  assert.ok(Math.abs(frustumBody.linvel().y - vyBefore) < 1e-6, "onAsset prop update did not reset live body velocity");

  await scene.unmount();
});

test("r3f 8: resolveCollisionGroups isolates unnamed colliders in group 0 from named collideWithSystems and notCollideWithSystems", async () => {
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  const unnamed = r3fPkg.resolveCollisionGroups(world, {});
  const emptySys = r3fPkg.resolveCollisionGroups(world, { collisionSystems: [], notCollideWithSystems: ["player"] });
  const onlyPlayer = r3fPkg.resolveCollisionGroups(world, {
    collisionSystems: ["sensor"],
    collideWithSystems: ["player"],
  });
  const player = r3fPkg.resolveCollisionGroups(world, { collisionSystems: ["player"] });

  const interacts = (a, b) => {
    const memA = (a >>> 16) & 0xffff, filA = a & 0xffff;
    const memB = (b >>> 16) & 0xffff, filB = b & 0xffff;
    return (memA & filB) !== 0 && (memB & filA) !== 0;
  };

  assert.equal(interacts(unnamed, onlyPlayer), false, "unnamed collider must not match collideWithSystems: ['player']");
  assert.equal(interacts(emptySys, onlyPlayer), false, "empty collisionSystems must not match collideWithSystems: ['player']");
  assert.equal(interacts(player, onlyPlayer), true, "player matches collideWithSystems: ['player']");
  assert.equal(interacts(emptySys, unnamed), true, "empty collisionSystems still collides with unnamed colliders");
  assert.equal(interacts(emptySys, player), false, "notCollideWithSystems: ['player'] excludes player");
  world.free();
});

test("r3f 9: kinematicVelocity bodies with non-zero KHR mass stay kinematic without throwing, and @khr3/cad doorway assembly simulates open bore + fixed frame in Rapier", async () => {
  const { createKhrAsset, drivenAxis, profileSolid } = await import("../../cad/dist/index.js");
  const assetBuilder = createKhrAsset("LiveDoorway");
  const frame = profileSolid({
    name: "Frame",
    depthM: 0.4,
    densityKgM3: 700,
    profile: { kind: "door", widthM: 1.6, heightM: 2.4, openingWidthM: 1.0, openingHeightM: 2.0 },
  });
  assetBuilder.addBody("Frame", { solid: frame, motion: "fixed" });
  assetBuilder.addBody("Platform", {
    position: [4, 0, 0],
    motion: { isKinematic: true, mass: 250, linearVelocity: [0, 1.5, 0] },
    parts: [{ shape: { type: "box", size: [1, 0.2, 1] } }],
  });
  assetBuilder.addBody("ProbeBall", {
    position: [0, 0, -1.0],
    motion: { mass: 2, gravityFactor: 0, linearVelocity: [0, 0, 6] },
    parts: [{ shape: { type: "sphere", radius: 0.2 } }],
  });
  assetBuilder.addBody("HingedGate", {
    position: [-0.5, -1.2, 0.3],
    motion: "dynamic",
    density: 500,
    parts: [{ shape: { type: "box", size: [0.9, 1.8, 0.05] }, position: [0.45, 0.9, 0] }],
    joint: {
      connectedNodeName: "Frame",
      ...drivenAxis({ kind: "revolute", axis: [0, 1, 0], limits: [-1.4, 0], positionTarget: -1.2, stiffness: 120, damping: 16 }),
    },
  });

  const glb = await assetBuilder.toGlb();
  let mounted;
  let resolveAsset;
  const ready = new Promise((resolve) => {
    resolveAsset = resolve;
  });
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(glb),
        onAsset: (v) => {
          mounted = v;
          resolveAsset(v);
        },
      }),
    ]),
  );
  await ready;

  const platform = mounted.bodies.find((b) => b.object.name === "Platform")?.ref.current;
  const probe = mounted.bodies.find((b) => b.object.name === "ProbeBall")?.ref.current;
  const gate = mounted.bodies.find((b) => b.object.name === "HingedGate")?.ref.current;
  assert.ok(platform && probe && gate);
  assert.equal(platform.isKinematic(), true, "Platform stays kinematic despite KHR motion.mass");

  await scene.advance(30);
  assert.ok(platform.translation().y > 0.5, `kinematicVelocity platform moved upward (y=${platform.translation().y})`);
  assert.ok(probe.translation().z > 1.0, `sphere flew cleanly through open doorway cutout (z=${probe.translation().z})`);
  await scene.unmount();

  // Verify explicit inertiaDiagonal scales by s^2 on uniformly scaled rigid-body nodes
  const scaledRoot = new THREE.Scene();
  const scaledInertNode = new THREE.Object3D();
  scaledInertNode.name = "ScaledInertia";
  scaledInertNode.scale.set(2, 2, 2);
  scaledRoot.add(scaledInertNode);
  const scaledGlb = await exportKhrGlb(scaledRoot, [
    {
      nodeName: "ScaledInertia",
      motion: { mass: 10, inertiaDiagonal: [1, 2, 3] },
      collider: { shape: { type: "box", size: [1, 1, 1] } },
    },
  ]);
  let scaledAsset;
  let resolveScaled;
  const scaledReady = new Promise((r) => {
    resolveScaled = r;
  });
  const scaledScene = await mount(
    physics([
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(scaledGlb),
        onAsset: (v) => {
          scaledAsset = v;
          resolveScaled(v);
        },
      }),
    ]),
  );
  await scaledReady;
  const siBody = scaledAsset.bodies[0].ref.current;
  const pI = [siBody.principalInertia().x, siBody.principalInertia().y, siBody.principalInertia().z].sort((a, b) => a - b);
  assert.ok(Math.abs(pI[0] - 4) < 1e-4 && Math.abs(pI[1] - 8) < 1e-4 && Math.abs(pI[2] - 12) < 1e-4);
  await scaledScene.unmount();
});

test("r3f 10: <KhrScene /> mounts pre-parsed KhrParsedAsset directly, binds group ref, simulates infinite HalfSpace plane + sensor events via R3F useFrame, and skips doubleSided infinite planes cleanly", async () => {
  const root = new THREE.Scene();
  const infFloor = new THREE.Object3D();
  infFloor.name = "InfiniteFloor";
  const infSensor = new THREE.Object3D();
  infSensor.name = "AltitudeGate";
  infSensor.position.set(0, 1.0, 0);
  const doubleInf = new THREE.Object3D();
  doubleInf.name = "UnsupportedDoublePlane";
  doubleInf.position.set(0, -10, 0);

  const ball = new THREE.Group();
  ball.name = "FarBall";
  // Far off-origin (500 m, -800 m) proves the floor is an infinite HalfSpace, not a finite box
  ball.position.set(500, 2.0, -800);
  const ballProxy = new THREE.Mesh(new THREE.SphereGeometry(0.3, 8, 8));
  ballProxy.name = "BallColliderProxy";
  ballProxy.userData.khrColliderOnly = true;
  ball.add(ballProxy);
  root.add(infFloor, infSensor, doubleInf, ball);

  root.animations = [
    new THREE.AnimationClip("Pulse", 1.0, [
      new THREE.NumberKeyframeTrack("FarBall.scale[x]", [0, 1], [1, 1]),
    ]),
  ];

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "InfiniteFloor",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false }, friction: 0.7, restitution: 0 },
    },
    {
      nodeName: "AltitudeGate",
      trigger: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false } },
    },
    {
      nodeName: "UnsupportedDoublePlane",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: true } },
    },
    {
      nodeName: "FarBall",
      motion: { mass: 5 },
      collider: { shape: { type: "sphere", radius: 0.3 }, restitution: 0 },
    },
  ]);

  const asset = await loadKhrGlb(glb);
  assert.equal(asset.animations.length, 1);

  const warnings = [];
  const origWarn = console.warn;
  console.warn = (msg) => warnings.push(String(msg));

  const groupRef = createRef();
  let collisions = 0;
  let intersections = 0;
  let onAssetColliderCount = -1;
  let resolveReady;
  const ready = new Promise((r) => {
    resolveReady = r;
  });

  try {
    // Use paused: false + timeStep: 1/60 to exercise @react-three/rapier's own UseFrameStepper via R3F advanceFrames
    const scene = await mount(
      physics(
        [
          createElement(r3fPkg.KhrScene, {
            ref: groupRef,
            asset,
            onCollisionEnter: () => {
              collisions++;
            },
            onIntersectionEnter: () => {
              intersections++;
            },
            onAsset: (mounted) => {
              const fixed = mounted.bodies.find((b) => !b.motion)?.ref.current;
              onAssetColliderCount = fixed ? fixed.numColliders() : 0;
              resolveReady(mounted);
            },
          }),
        ],
        { paused: false, timeStep: 1 / 60 },
      ),
    );
    await ready;

    assert.ok(groupRef.current?.isGroup, "<KhrScene ref={groupRef} /> binds the live THREE.Group");
    assert.equal(
      asset.bodies.find((b) => b.object.name === "FarBall")?.object.getObjectByName("BallColliderProxy")?.material.visible,
      false,
      "khrColliderOnly mesh material hidden inside mounted <KhrScene />",
    );
    assert.equal(
      onAssetColliderCount,
      2,
      "both HalfSpace colliders (floor + sensor) are already attached when onAsset fires",
    );
    assert.ok(
      warnings.some((w) => w.includes("double-sided infinite plane is unsupported by Rapier HalfSpace")),
      "doubleSided infinite plane emits clean warning skip",
    );

    const ballRb = asset.bodies.find((b) => b.object.name === "FarBall")?.ref.current;
    assert.ok(ballRb);
    await scene.advance(90);

    assert.ok(intersections >= 1, `HalfSpace sensor fired onIntersectionEnter (${intersections})`);
    assert.ok(collisions >= 1, `HalfSpace floor fired onCollisionEnter (${collisions})`);
    assert.ok(
      Math.abs(ballRb.translation().y - 0.3) < 0.02,
      `ball landed on infinite HalfSpace at (500, 0.3, -800), got y=${ballRb.translation().y}`,
    );
    await scene.unmount();

    // Also test standalone <RigidBody><KhrCollider /></RigidBody> without parentBody prop (enclosing rigidBodyStates lookup + onCollider cleanup)
    const fixedBodySpec = asset.bodies.find((b) => !b.motion);
    const floorItem = fixedBodySpec.colliders.find((c) => c.name === "InfiniteFloor");
    const observedColliders = [];
    const standaloneRbRef = createRef();
    const standaloneScene = await mount(
      physics([
        createElement(
          RigidBody,
          { ref: standaloneRbRef, type: "fixed", colliders: false },
          createElement(r3fPkg.KhrCollider, {
            item: floorItem,
            asset,
            onCollider: (col) => observedColliders.push(col),
          }),
        ),
      ]),
    );
    assert.equal(standaloneRbRef.current.numColliders(), 1, "standalone KhrHalfSpaceCollider attached via enclosing RigidBody");
    assert.equal(observedColliders.length, 1);
    assert.ok(observedColliders[0] !== null);
    await standaloneScene.unmount();
    assert.equal(observedColliders.length, 2);
    assert.equal(observedColliders[1], null, "onCollider(null) fires on unmount");
  } finally {
    console.warn = origWarn;
  }
});

test("r3f 11: composable external controller (<RigidBody ref> + <KhrCollider onCollider> + <KhrJoint firstRef> + priority useFrame)", async () => {
  const root = new THREE.Scene();
  const chassis = new THREE.Group();
  chassis.name = "Chassis";
  chassis.position.set(0, 1, 0);
  const hull = new THREE.Mesh(new THREE.BoxGeometry(1.6, 0.5, 3.2));
  hull.name = "ChassisHull";
  chassis.add(hull);

  const door = new THREE.Group();
  door.name = "LeftDoor";
  door.position.set(-0.85, 1.0, 0.2);
  root.add(chassis, door);

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "Chassis",
      motion: { mass: 1200, centerOfMass: [0, -0.15, 0.1] },
    },
    {
      nodeName: "ChassisHull",
      collider: { shape: { type: "box", size: [1.6, 0.5, 3.2] }, friction: 0.8 },
    },
    {
      nodeName: "LeftDoor",
      motion: { mass: 25 },
      collider: { shape: { type: "box", size: [0.08, 0.8, 1.0] } },
      joint: {
        connectedNodeName: "Chassis",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [0, 0, 0.5] },
        limits: [0, 1.1],
        drives: [{ mode: "acceleration", type: "angular", axis: 1, positionTarget: 0, stiffness: 80, damping: 12 }],
      },
    },
  ]);

  const asset = await loadKhrGlb(glb);
  const chassisParsed = asset.bodies.find((b) => b.object.name === "Chassis");
  const doorParsed = asset.bodies.find((b) => b.object.name === "LeftDoor");
  const jointParsed = asset.joints[0];
  assert.ok(chassisParsed && doorParsed && jointParsed);

  const externalChassisRef = createRef();
  const liveColliders = new Set();
  let worldHandle = null;
  let controllerFrames = 0;

  // Simulates an external controller (like EcctrlVehicle) running in useFrame at priority -1 before physics step (priority 0)
  function ExternalChassisController() {
    const { world } = useRapier();
    worldHandle = world;
    useFrame((_, dt) => {
      if (!r3fPkg.isLiveRapierBody(world, externalChassisRef.current)) return;
      controllerFrames++;
      externalChassisRef.current.applyImpulse({ x: 0, y: 0, z: 4800 * dt }, true);
    }, -1);
    return null;
  }

  function MountHarness() {
    const { world } = useRapier();
    // Apply authored KHR mass properties onto the external controller's RigidBody once mounted
    return createElement(
      "group",
      null,
      createElement(ExternalChassisController),
      createElement(Stepper, { priority: 0 }),
      createElement(
        RigidBody,
        {
          ref: externalChassisRef,
          type: "dynamic",
          colliders: false,
          gravityScale: 0,
          position: chassisParsed.position.toArray(),
          quaternion: chassisParsed.rotation.toArray(),
        },
        ...chassisParsed.colliders.map((item, idx) =>
          createElement(r3fPkg.KhrCollider, {
            key: idx,
            item,
            asset,
            onCollider: (col) => {
              if (col) liveColliders.add(col);
              else liveColliders.clear();
              if (col && r3fPkg.isLiveRapierBody(world, externalChassisRef.current)) {
                r3fPkg.applyKhrBodyMass(externalChassisRef.current, chassisParsed.motion, {
                  scale: chassisParsed.scale,
                });
              }
            },
          }),
        ),
      ),
      createElement(
        RigidBody,
        {
          ref: doorParsed.ref,
          type: "dynamic",
          colliders: false,
          gravityScale: 0,
          position: doorParsed.position.toArray(),
          quaternion: doorParsed.rotation.toArray(),
        },
        ...doorParsed.colliders.map((item, idx) =>
          createElement(r3fPkg.KhrCollider, { key: idx, item, asset }),
        ),
      ),
      // Chassis in parsed joint is either first or second depending on export attachment direction
      createElement(r3fPkg.KhrJoint, {
        link: jointParsed,
        ...(jointParsed.first === chassisParsed
          ? { firstRef: externalChassisRef }
          : { secondRef: externalChassisRef }),
      }),
    );
  }

  const scene = await mount(physics([createElement(MountHarness)]));
  const rb = externalChassisRef.current;
  const doorRb = doorParsed.ref.current;
  assert.ok(rb && doorRb && jointParsed.ref.current, "external chassis, door body, and overridden KhrJoint are live");
  assert.equal(r3fPkg.isLiveRapierBody(worldHandle, rb), true);
  assert.equal(liveColliders.size, 1);
  assert.ok(Math.abs(rb.mass() - 1200) < 1e-3, `authored chassis mass applied (${rb.mass()})`);
  assert.ok(Math.abs(rb.localCom().y - -0.15) < 1e-4, `authored chassis CoM applied (${rb.localCom().y})`);

  await scene.advance(60);
  assert.equal(controllerFrames, 60, "priority -1 useFrame controller stepped every frame interleaved with Rapier");
  assert.ok(rb.translation().z > 1.5, `external chassis accelerated forward under useFrame impulse (z=${rb.translation().z})`);
  assert.ok(
    Math.abs(doorRb.translation().z - rb.translation().z) < 1.2,
    `hinged door followed external chassis via KhrJoint firstRef/secondRef override (door.z=${doorRb.translation().z}, chassis.z=${rb.translation().z})`,
  );

  await scene.unmount();
  assert.equal(liveColliders.size, 0, "onCollider(null) cleared tracked collider handles on unmount");
  assert.equal(jointParsed.ref.current, null, "KhrJoint cleared link.ref.current on unmount");
  assert.equal(r3fPkg.isLiveRapierBody(worldHandle, rb), false, "isLiveRapierBody returns false after unmount");
});

test("r3f 12: applyKhrBodyMass is idempotent across density override cycles on standard & analytical shapes, supports nodeToBody frame rotation, and conserves world velocity at shifted CoM", async () => {
  const root = new THREE.Scene();
  const boxNode = new THREE.Object3D();
  boxNode.name = "AuthoredBox";
  const capNode = new THREE.Object3D();
  capNode.name = "AnalyticalTapered";
  capNode.position.set(3, 0, 0);
  const ellBody = new THREE.Object3D();
  ellBody.name = "AnalyticalEllipsoid";
  ellBody.position.set(6, 0, 0);
  const ellCol = new THREE.Object3D();
  ellCol.name = "EllCol";
  ellCol.scale.set(1, 2, 3);
  ellBody.add(ellCol);
  root.add(boxNode, capNode, ellBody);

  const h = 0.6, rb = 0.4, rt = 0.25;
  const glb = await exportKhrGlb(root, [
    {
      nodeName: "AuthoredBox",
      motion: { mass: 50, centerOfMass: [0, -0.2, 0.4] },
      collider: { shape: { type: "box", size: [1, 2, 1] } }, // volume = 2.0
    },
    {
      nodeName: "AnalyticalTapered",
      motion: {},
      collider: { shape: { type: "capsule", height: h, radiusBottom: rb, radiusTop: rt } },
    },
    {
      nodeName: "AnalyticalEllipsoid",
      motion: {},
    },
    {
      nodeName: "EllCol",
      collider: { shape: { type: "sphere", radius: 0.5 } },
    },
  ]);

  const asset = await loadKhrGlb(glb);
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, { asset }),
    ]),
  );

  const byName = (n) => asset.bodies.find((b) => b.object.name === n)?.ref.current;
  const boxRb = byName("AuthoredBox");
  const capRb = byName("AnalyticalTapered");
  const ellRb = byName("AnalyticalEllipsoid");
  const capMp = taperedCapsuleMassProperties(h, rb, rt);
  const ellMp = roundHullMassProperties({ type: "sphere", radius: 0.5 }, 1, 2, 3);

  // Initial authored state (density = undefined)
  assert.ok(Math.abs(boxRb.mass() - 50) < 1e-4);
  assert.ok(Math.abs(boxRb.localCom().z - 0.4) < 1e-5);
  assert.ok(Math.abs(capRb.mass() - capMp.volume) < 1e-5);
  assert.ok(Math.abs(capRb.localCom().y - capMp.centerY) < 1e-5);
  assert.ok(Math.abs(ellRb.mass() - ellMp.volume) < 1e-5);

  // Step 20 frames so bodies acquire downward velocity
  await scene.advance(20);
  const vyBefore = boxRb.linvel().y;
  assert.ok(vyBefore < -1.5);

  // Override density = 2700 kg/m^3
  await scene.update(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, { asset, density: 2700 }),
    ]),
  );
  assert.ok(Math.abs(boxRb.linvel().y - vyBefore) < 1e-5, "density override preserves live linear velocity");
  assert.ok(Math.abs(boxRb.mass() - 5400) < 1e-2, `2700 * 2.0 m^3 = 5400 kg (got ${boxRb.mass()})`);
  assert.ok(Math.abs(boxRb.localCom().z) < 1e-5, "density override uses geometric collider CoM");
  assert.ok(Math.abs(capRb.mass() - 2700 * capMp.volume) < 1e-3, "tapered capsule scales analytical volume by 2700");
  assert.ok(Math.abs(capRb.localCom().y - capMp.centerY) < 1e-5, "tapered capsule preserves exact analytical centerY");
  assert.equal(capRb.collider(1).mass(), 0, "companion RoundCone stays 0 mass under density override");
  assert.ok(Math.abs(ellRb.mass() - 2700 * ellMp.volume) < 1e-3, "ellipsoid scales exact triaxial volume by 2700");

  // Clear density override back to undefined -> exact authored / unit-density baseline restored with zero stacking!
  await scene.update(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, { asset, density: undefined }),
    ]),
  );
  assert.ok(Math.abs(boxRb.mass() - 50) < 1e-4, `restored authored 50 kg (got ${boxRb.mass()})`);
  assert.ok(Math.abs(boxRb.localCom().y - -0.2) < 1e-5 && Math.abs(boxRb.localCom().z - 0.4) < 1e-5);
  assert.ok(Math.abs(capRb.mass() - capMp.volume) < 1e-5, "restored unit-density tapered capsule volume");
  assert.ok(Math.abs(capRb.principalInertia().x - capMp.ixx) < 1e-5, "restored exact tapered capsule ixx");
  assert.ok(Math.abs(ellRb.mass() - ellMp.volume) < 1e-5, "restored unit-density triaxial ellipsoid volume");
  await scene.unmount();

  // Direct unit check on nodeToBody frame rotation and moving-body CoM velocity conservation
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
  world.createCollider(RAPIER.ColliderDesc.cuboid(0.5, 0.5, 0.5), body);
  // Rotate +90 deg around +Y: node +Z maps to body +X, node +X maps to body -Z
  const qRotY90 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
  r3fPkg.applyKhrBodyMass(
    body,
    { mass: 20, centerOfMass: [0, 0, 2], inertiaDiagonal: [10, 20, 30] },
    { nodeToBody: qRotY90 },
  );
  assert.ok(Math.abs(body.localCom().x - 2) < 1e-5 && Math.abs(body.localCom().z) < 1e-5, "nodeToBody rotates CoM [0,0,2] -> [+2,0,0]");
  const rf = body.principalInertiaLocalFrame();
  const rI = body.principalInertia();
  const mRot = new THREE.Matrix3().setFromMatrix4(
    new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(rf.x, rf.y, rf.z, rf.w)),
  );
  const tensor = mRot
    .clone()
    .multiply(new THREE.Matrix3().set(rI.x, 0, 0, 0, rI.y, 0, 0, 0, rI.z))
    .multiply(mRot.clone().transpose());
  // Under +90 deg Y rotation, node Z (I=30) aligns with body X, node Y (I=20) aligns with body Y, node X (I=10) aligns with body -Z
  assert.ok(Math.abs(tensor.elements[0] - 30) < 1e-4, `I_xx_body=${tensor.elements[0]} expected 30`);
  assert.ok(Math.abs(tensor.elements[4] - 20) < 1e-4, `I_yy_body=${tensor.elements[4]} expected 20`);
  assert.ok(Math.abs(tensor.elements[8] - 10) < 1e-4, `I_zz_body=${tensor.elements[8]} expected 10`);

  // Moving spinning body CoM shift conserves point velocity at the new CoM:
  const spinBody = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
  world.createCollider(RAPIER.ColliderDesc.cuboid(0.5, 0.5, 0.5), spinBody);
  spinBody.setLinvel({ x: 1, y: 0, z: 0 }, true);
  spinBody.setAngvel({ x: 0, y: 4, z: 0 }, true);
  // At r = (0, 0, 0.5), v(r) = (1, 0, 0) + (0, 4, 0) x (0, 0, 0.5) = (1 + 2, 0, 0) = (3, 0, 0)
  r3fPkg.applyKhrBodyMass(spinBody, { mass: 10, centerOfMass: [0, 0, 0.5] });
  assert.ok(
    Math.abs(spinBody.linvel().x - 3) < 1e-5 && Math.abs(spinBody.linvel().y) < 1e-5 && Math.abs(spinBody.linvel().z) < 1e-5,
    `expected shifted-CoM linvel=(3,0,0), got (${spinBody.linvel().x}, ${spinBody.linvel().y}, ${spinBody.linvel().z})`,
  );
  world.free();
});

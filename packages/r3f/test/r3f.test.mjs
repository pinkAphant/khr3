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

test("r3f 1: public barrel stays thin (declarative JSX components, readScene, resolveCollisionGroups) and keeps imperative body-motion helpers private", () => {
  assert.equal(typeof r3fPkg.KhrGlb, "function");
  assert.equal(typeof r3fPkg.KhrScene, "function");
  assert.equal(typeof r3fPkg.KhrCollider, "function");
  assert.equal(typeof r3fPkg.KhrJoint, "function");
  assert.equal(typeof r3fPkg.readScene, "function");
  assert.equal(typeof r3fPkg.resolveCollisionGroups, "function");
  assert.equal("applyBodyMotion" in r3fPkg, false, "applyBodyMotion must remain private");
  assert.equal("applyKhrBodyMass" in r3fPkg, false, "no imperative mass helpers exported");
  assert.equal("isLiveRapierBody" in r3fPkg, false, "no Rapier world wrapper helpers exported");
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

  // Non-uniformly scaled body with rotated inertiaOrientation and explicit inertiaDiagonal
  const scaledRotInertiaQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.55, -0.85, 0.4)).normalize();
  const scaledRotBody = new THREE.Object3D();
  scaledRotBody.name = "ScaledRotatedInertia";
  scaledRotBody.position.set(15, 0, 0);
  scaledRotBody.scale.set(1.5, 2.5, 0.75);
  root.add(scaledRotBody);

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
    {
      nodeName: "ScaledRotatedInertia",
      motion: {
        mass: 10,
        inertiaDiagonal: [3, 5, 7],
        inertiaOrientation: scaledRotInertiaQuat.toArray(),
      },
      collider: { shape: { type: "box", size: [1, 1, 1] } },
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

  // Verify exact 3x3 inertia tensor I' = tr(Sigma') I - Sigma' where Sigma' = S * R * diag(Mx, My, Mz) * R^T * S^T
  const srBody = byName("ScaledRotatedInertia");
  const srFrame = srBody.principalInertiaLocalFrame();
  const srDiag = srBody.principalInertia();
  const mRotSr = new THREE.Matrix3().setFromMatrix4(
    new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(srFrame.x, srFrame.y, srFrame.z, srFrame.w)),
  );
  const actualSrTensor = mRotSr
    .clone()
    .multiply(new THREE.Matrix3().set(srDiag.x, 0, 0, 0, srDiag.y, 0, 0, 0, srDiag.z))
    .multiply(mRotSr.clone().transpose());
  const r0 = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(scaledRotInertiaQuat));
  // For [Ix, Iy, Iz] = [3, 5, 7]: [Mx, My, Mz] = [0.5*(5+7-3), 0.5*(7+3-5), 0.5*(3+5-7)] = [4.5, 2.5, 0.5]
  const sMat = new THREE.Matrix3().set(1.5, 0, 0, 0, 2.5, 0, 0, 0, 0.75);
  const sigmaPrime = sMat
    .clone()
    .multiply(r0)
    .multiply(new THREE.Matrix3().set(4.5, 0, 0, 0, 2.5, 0, 0, 0, 0.5))
    .multiply(r0.clone().transpose())
    .multiply(sMat);
  const se = sigmaPrime.elements;
  const trSigma = se[0] + se[4] + se[8];
  const expectedSrTensor = new THREE.Matrix3().set(
    trSigma - se[0], -se[3], -se[6],
    -se[1], trSigma - se[4], -se[7],
    -se[2], -se[5], trSigma - se[8],
  );
  for (let i = 0; i < 9; i++) {
    assert.ok(
      Math.abs(actualSrTensor.elements[i] - expectedSrTensor.elements[i]) < 1e-5,
      `non-uniform scaled rotated 3x3 inertia tensor[${i}]: got ${actualSrTensor.elements[i]}, expected ${expectedSrTensor.elements[i]}`,
    );
  }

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

test("r3f 10: <KhrScene /> mounts pre-parsed KhrParsedAsset directly, binds group ref, simulates finite KHR_implicit_shapes plane quad, and composable <KhrCollider /> + <KhrJoint /> bind onto external RigidBody refs", async () => {
  const root = new THREE.Scene();
  const finFloor = new THREE.Object3D();
  finFloor.name = "FinitePad";
  const infPlane = new THREE.Object3D();
  infPlane.name = "InfinitePlane";

  const ball = new THREE.Group();
  ball.name = "DropBall";
  ball.position.set(1.5, 2.0, -1.0);
  const ballProxy = new THREE.Mesh(new THREE.SphereGeometry(0.3, 8, 8));
  ballProxy.name = "BallColliderProxy";
  ballProxy.userData.khrColliderOnly = true;
  ball.add(ballProxy);
  root.add(finFloor, infPlane, ball);

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "FinitePad",
      collider: { shape: { type: "plane", sizeX: 20, sizeZ: 20, doubleSided: false }, friction: 0.7, restitution: 0 },
    },
    {
      nodeName: "InfinitePlane",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false } },
    },
    {
      nodeName: "DropBall",
      motion: { mass: 5 },
      collider: { shape: { type: "sphere", radius: 0.3 }, restitution: 0 },
    },
  ]);

  const asset = await loadKhrGlb(glb);
  const warnings = [];
  const origWarn = console.warn;
  console.warn = (msg) => warnings.push(String(msg));

  const groupRef = createRef();
  let resolveReady;
  const ready = new Promise((r) => {
    resolveReady = r;
  });

  try {
    const scene = await mount(
      physics(
        [
          createElement(r3fPkg.KhrScene, {
            ref: groupRef,
            asset,
            onAsset: resolveReady,
          }),
        ],
        { paused: false, timeStep: 1 / 60 },
      ),
    );
    await ready;

    assert.ok(groupRef.current?.isGroup, "<KhrScene ref={groupRef} /> binds the live THREE.Group");
    assert.equal(
      asset.bodies.find((b) => b.object.name === "DropBall")?.object.getObjectByName("BallColliderProxy")?.material.visible,
      false,
      "khrColliderOnly mesh material hidden inside mounted <KhrScene />",
    );
    assert.ok(warnings.some((w) => w.includes("infinite plane")), "infinite plane skipped cleanly");

    const ballRb = asset.bodies.find((b) => b.object.name === "DropBall")?.ref.current;
    assert.ok(ballRb);
    await scene.advance(90);
    assert.ok(Math.abs(ballRb.translation().y - 0.3) < 0.03, `ball landed on finite plane at y=${ballRb.translation().y}`);
    await scene.unmount();
  } finally {
    console.warn = origWarn;
  }

  // Composable <KhrCollider /> + <KhrJoint firstRef/secondRef /> onto external RigidBody ref
  const rigRoot = new THREE.Scene();
  const chassis = new THREE.Group();
  chassis.name = "Chassis";
  chassis.position.set(0, 1, 0);
  const door = new THREE.Group();
  door.name = "LeftDoor";
  door.position.set(-0.85, 1.0, 0.2);
  rigRoot.add(chassis, door);

  const rigGlb = await exportKhrGlb(rigRoot, [
    {
      nodeName: "Chassis",
      motion: { mass: 1200 },
      collider: { shape: { type: "box", size: [1.6, 0.5, 3.2] } },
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
      },
    },
  ]);

  const rigAsset = await loadKhrGlb(rigGlb);
  const chassisParsed = rigAsset.bodies.find((b) => b.object.name === "Chassis");
  const doorParsed = rigAsset.bodies.find((b) => b.object.name === "LeftDoor");
  const jointParsed = rigAsset.joints[0];
  const externalChassisRef = createRef();
  const liveColliders = new Set();

  function Controller() {
    useFrame((_, dt) => {
      externalChassisRef.current?.applyImpulse({ x: 0, y: 0, z: 20 * dt }, true);
    }, -1);
    return null;
  }

  const rigScene = await mount(
    physics([
      createElement(Controller),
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
            asset: rigAsset,
            density: 2,
            onCollider: (col) => {
              if (col) liveColliders.add(col);
              else liveColliders.clear();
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
          createElement(r3fPkg.KhrCollider, { key: idx, item, asset: rigAsset }),
        ),
      ),
      createElement(r3fPkg.KhrJoint, {
        link: jointParsed,
        ...(jointParsed.first === chassisParsed
          ? { firstRef: externalChassisRef }
          : { secondRef: externalChassisRef }),
      }),
    ]),
  );

  assert.equal(liveColliders.size, 1);
  assert.ok(Math.abs(externalChassisRef.current.mass() - 2 * 1.6 * 0.5 * 3.2) < 1e-3);
  await rigScene.advance(60);
  assert.ok(externalChassisRef.current.translation().z > 0.5);
  assert.ok(Math.abs(doorParsed.ref.current.translation().z - externalChassisRef.current.translation().z) < 1.2);
  await rigScene.unmount();
  assert.equal(liveColliders.size, 0);
  assert.equal(jointParsed.ref.current, null);
});

test("r3f 11: static KHR trigger sensors detect kinematic bodies without fixed-fixed false positives, and <KhrScene /> supports fixed & density overrides", async () => {
  const root = new THREE.Scene();

  const staticFloor = new THREE.Mesh(new THREE.BoxGeometry(4, 0.2, 4));
  staticFloor.name = "StaticFloor";
  root.add(staticFloor);

  const staticZone = new THREE.Object3D();
  staticZone.name = "StaticGoalTrigger";
  root.add(staticZone);

  const crate = new THREE.Mesh(new THREE.BoxGeometry(1, 2, 1)); // volume = 2
  crate.name = "Crate";
  crate.position.set(0, 6, 0);
  root.add(crate);

  const glb = await exportKhrGlb(root, [
    {
      node: staticFloor,
      collider: { shape: { type: "box", size: [4, 0.2, 4] } },
    },
    {
      node: staticZone,
      trigger: { shape: { type: "box", size: [1, 1, 1] } },
    },
    {
      node: crate,
      motion: { mass: 50 },
      collider: { shape: { type: "box", size: [1, 2, 1] } },
    },
  ]);

  const asset = await loadKhrGlb(glb);
  const kinRef = createRef();
  const entered = [];
  const exited = [];

  const renderTree = (opts = {}) =>
    physics([
      createElement(Stepper),
      createElement(
        RigidBody,
        { ref: kinRef, type: "kinematicPosition", colliders: false, position: [-3, 0, 0] },
        createElement(CuboidCollider, { args: [0.25, 0.25, 0.25] }),
      ),
      createElement(r3fPkg.KhrScene, {
        asset,
        ...opts,
        onIntersectionEnter: (payload) => entered.push(payload.other.rigidBodyObject?.name ?? "kin"),
        onIntersectionExit: (payload) => exited.push(payload.other.rigidBodyObject?.name ?? "kin"),
      }),
    ]);

  const scene = await mount(renderTree());
  await scene.advance(3);
  assert.equal(entered.length, 0, "co-located static floor must not trigger fixed-vs-fixed sensor overlap");

  const crateBody = asset.bodies.find((b) => b.object.name === "Crate")?.ref.current;
  assert.ok(crateBody);
  assert.equal(crateBody.isDynamic(), true);
  assert.ok(Math.abs(crateBody.mass() - 50) < 1e-4, `authored mass=${crateBody.mass()}`);

  // Sweep kinematic mover into static trigger sensor and back out
  kinRef.current.setNextKinematicTranslation({ x: 0, y: 0, z: 0 });
  await scene.advance(2);
  assert.equal(entered.length, 1, "kinematic mover entering static KHR trigger fires onIntersectionEnter");

  kinRef.current.setNextKinematicTranslation({ x: 3, y: 0, z: 0 });
  await scene.advance(2);
  assert.equal(exited.length, 1, "kinematic mover leaving static KHR trigger fires onIntersectionExit");

  // Density override replaces authored mass (volume 2 * density 7 = 14) without stacking +50 kg
  await scene.update(renderTree({ density: 7 }));
  await scene.advance(1);
  const crateDensityBody = asset.bodies.find((b) => b.object.name === "Crate")?.ref.current;
  assert.ok(Math.abs(crateDensityBody.mass() - 14) < 1e-4, `density override mass=${crateDensityBody.mass()}`);

  // Clearing density override restores authored 50 kg mass
  await scene.update(renderTree({ density: undefined }));
  await scene.advance(1);
  const crateRestoredBody = asset.bodies.find((b) => b.object.name === "Crate")?.ref.current;
  assert.ok(Math.abs(crateRestoredBody.mass() - 50) < 1e-4, `restored authored mass=${crateRestoredBody.mass()}`);

  // fixed={true} pins dynamic KHR body as fixed static body while keeping visual object intact
  await scene.update(renderTree({ fixed: true }));
  await scene.advance(5);
  const crateFixedBody = asset.bodies.find((b) => b.object.name === "Crate")?.ref.current;
  assert.equal(crateFixedBody.isFixed(), true);
  assert.equal(asset.bodies.find((b) => b.object.name === "Crate")?.object.visible, true);

  await scene.unmount();
});

test("r3f 12: @khr3/cad decorative parts keep Rapier mass, concave L-panel leaves notch empty with exact Rapier CoM, and single-body mixed-density solids match native Rapier angular dynamics", async () => {
  const { computeSurfaceOffsets, createKhrAsset, drivenAxis, panelPayload, panelSolid, profileSolid } =
    await import("../../cad/dist/index.js");

  const lPos = [
    [0, 0, 0],
    [2, 0, 0],
    [2, 1, 0],
    [1, 1, 0],
    [1, 2, 0],
    [0, 2, 0],
  ];
  const lTri = [
    [0, 1, 3],
    [1, 2, 3],
    [0, 3, 5],
    [3, 4, 5],
  ];
  const angle = panelPayload(
    panelSolid(
      { positions: lPos, triangles: lTri, faceTags: ["L", "L", "L", "L"], offsets: computeSurfaceOffsets(lPos, lTri) },
      "L",
      0.1,
    ),
    { densityKgM3: 10 },
  );

  const cube = profileSolid({
    profile: { kind: "polygon", outline: [[-0.5, 0], [0.5, 0], [0.5, 1], [-0.5, 1]] },
    name: "Solo",
    densityKgM3: 100,
    depthM: 1,
  });

  const rig = createKhrAsset();
  rig.addBody("Angle", { motion: "dynamic", solid: angle });
  rig.addBody("Decorated", {
    position: [5, 0, 0],
    motion: "dynamic",
    solid: cube,
    parts: [{ shape: { type: "sphere", radius: 0.01 }, collider: false }],
  });
  rig.addBody("Stand", { position: [10, 0, 0], parts: [{ shape: { type: "box", size: [0.2, 0.2, 0.2] } }] });
  rig.addBody("CappedArm", {
    position: [10, 1, 0],
    motion: "dynamic",
    parts: [{ shape: { type: "box", size: [0.2, 0.8, 0.2] } }],
    joint: {
      connectedNodeName: "Stand",
      ...drivenAxis({ kind: "revolute", axis: [0, 0, 1], positionTarget: 1.0, stiffness: 500, damping: 10, maxForce: 5 }),
    },
  });

  const warnings = [];
  const compiled = rig.compile();
  compiled.warn = (msg) => warnings.push(String(msg));
  let resolveReady;
  const ready = new Promise((r) => {
    resolveReady = r;
  });
  const view = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, { asset: compiled, onAsset: resolveReady }),
    ]),
  );
  await ready;

  const angleBody = compiled.bodies.find((b) => b.object.name === "Angle")?.ref.current;
  const colliders = Array.from({ length: angleBody.numColliders() }, (_, i) => angleBody.collider(i));
  assert.equal(colliders.length, 2);
  assert.equal(colliders.some((c) => c.containsPoint({ x: 1.25, y: 1.25, z: -0.05 })), false, "L-panel notch stays empty");
  assert.equal(colliders.some((c) => c.containsPoint({ x: 0.5, y: 0.5, z: -0.05 })), true, "L-panel solid arm occupied");
  assert.ok(Math.abs(angleBody.localCom().x - angle.centerOfMass[0]) < 1e-4, "Rapier CoM matches analytical L-panel CoM");

  const decBody = compiled.bodies.find((b) => b.object.name === "Decorated")?.ref.current;
  assert.ok(Math.abs(decBody.mass() - 100) < 1e-3, "decorative collider:false part leaves 100 kg solid mass intact");

  // Single-body mixed-density compound solid (100 kg at x=-1, 900 kg at x=+1) matches native Rapier mass (1000), CoM (0.8), inertia trace (1220), and angular velocity (15/79 rad/s)
  const pairRig = createKhrAsset();
  const cL = profileSolid({
    profile: { kind: "polygon", outline: [[-1.5, 0], [-0.5, 0], [-0.5, 1], [-1.5, 1]] },
    name: "L",
    densityKgM3: 100,
    depthM: 1,
  });
  const cR = profileSolid({
    profile: { kind: "polygon", outline: [[0.5, 0], [1.5, 0], [1.5, 1], [0.5, 1]] },
    name: "R",
    densityKgM3: 900,
    depthM: 1,
  });
  pairRig.addBody("Bar", { motion: "dynamic", solid: [cL, cR] });
  for (const pairAsset of [pairRig.compile(), await loadKhrGlb(await pairRig.toGlb())]) {
    let resolvePair;
    const pairReady = new Promise((r) => {
      resolvePair = r;
    });
    const pairView = await mount(
      physics(
        [createElement(Stepper), createElement(r3fPkg.KhrScene, { asset: pairAsset, onAsset: resolvePair })],
        { gravity: [0, 0, 0] },
      ),
    );
    await pairReady;
    const barBody = pairAsset.bodies[0].ref.current;
    assert.ok(Math.abs(barBody.mass() - 1000) < 1e-3);
    assert.ok(Math.abs(barBody.localCom().x - 0.8) < 1e-4);
    const pInert = barBody.principalInertia();
    assert.ok(Math.abs(pInert.x + pInert.y + pInert.z - 1220) < 1e-2);
    barBody.applyTorqueImpulse({ x: 0, y: 0, z: 100 }, true);
    assert.ok(
      Math.abs(barBody.angvel().z - 15 / 79) < 1e-4,
      `expected angvel.z=${15 / 79}, got ${barBody.angvel().z}`,
    );
    await pairView.unmount();
  }
  cL.geometry.dispose();
  cR.geometry.dispose();

  // Capped motor is preserved in parsed drives, warns via asset.warn, and is not mounted as an unbounded 500-stiffness servo
  assert.equal(compiled.joints[0].drives[0].maxForce, 5);
  assert.equal(warnings.some((w) => w.includes("maxForce")), true);
  await view.advance(5);
  const armBody = compiled.bodies.find((b) => b.object.name === "CappedArm")?.ref.current;
  assert.ok(Math.abs(armBody.angvel().z) < 1e-4, "unsupported maxForce cap does not drive unbounded Rapier torque");

  await view.unmount();
  angle.geometry.dispose();
  cube.geometry.dispose();
});

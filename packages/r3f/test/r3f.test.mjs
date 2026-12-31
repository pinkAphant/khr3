import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { createRequire } from "node:module";
import { fileURLToPath } from "node:url";
import { createRef } from "react";
import * as THREE from "three";
import { useFrame } from "@react-three/fiber";
import { CuboidCollider, RigidBody, useRapier } from "@pinkaphant/react-three-rapier";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import {
  compileKhrScene,
  exportKhrGlb,
} from "../../core/dist/index.js";
import * as r3fPkg from "../dist/index.js";
import { createElement, mount, parseKhrGlb, physics, Stepper } from "./helpers/r3f.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const fixturesDir = path.join(__dirname, "../../core/test/fixtures");

function toDataUri(bytes) {
  return `data:model/gltf-binary;base64,${Buffer.from(bytes).toString("base64")}`;
}

test("r3f 1: public barrel stays thin (declarative JSX components and readScene) and keeps dead/imperative helpers private", () => {
  assert.equal(typeof r3fPkg.KhrGlb, "function");
  assert.equal(typeof r3fPkg.KhrScene, "function");
  assert.equal(typeof r3fPkg.KhrCollider, "function");
  assert.equal(typeof r3fPkg.KhrJoint, "function");
  assert.equal(typeof r3fPkg.readScene, "function");
  assert.equal("resolveCollisionGroups" in r3fPkg, false, "dead 15-bit resolveCollisionGroups removed");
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

test("r3f 4: tapered capsule mounts a single native Parry TaperedCapsuleCollider with exact closed-form mass and CoM", async () => {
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
  assert.equal(body.numColliders(), 1);
  assert.equal(body.collider(0).shapeType(), RAPIER.ShapeType.TaperedCapsule);
  assert.ok(Math.abs(body.mass() - 0.34655557) < 1e-5, `exact WobbyToy mass=${body.mass()}`);
  assert.ok(Math.abs(body.localCom().y - -0.13553770) < 1e-5, `exact WobbyToy CoM.y=${body.localCom().y}`);
  await scene.unmount();
});

test("r3f 5: native TaperedCapsuleCollider and TaperedCylinderCollider are SO(2) rotationally symmetric across all azimuths in Rapier raycasts", async () => {
  const h = 0.5498, rb = 0.389, rt = 0.25;
  const fh = 1.0, frb = 0.4, frt = 0.2;
  const root = new THREE.Scene();
  const node = new THREE.Object3D();
  node.name = "RayTapered";
  const fnode = new THREE.Object3D();
  fnode.name = "RayFrustum";
  fnode.position.set(0, 5, 0);
  root.add(node, fnode);
  const asset = compileKhrScene(root, [
    {
      nodeName: "RayTapered",
      motion: { isKinematic: true },
      collider: { shape: { type: "capsule", height: h, radiusBottom: rb, radiusTop: rt } },
    },
    {
      nodeName: "RayFrustum",
      motion: { isKinematic: true },
      collider: { shape: { type: "cylinder", height: fh, radiusBottom: frb, radiusTop: frt } },
    },
  ]);
  let worldRef;
  function GrabWorld() {
    worldRef = useRapier().world;
    return null;
  }
  const scene = await mount(
    physics([createElement(Stepper), createElement(GrabWorld), createElement(r3fPkg.KhrScene, { asset })]),
  );
  await scene.advance(1);

  const sinT = (rb - rt) / h;
  const cosT = Math.sqrt(1 - sinT * sinT);
  const y1 = -h / 2 + rb * sinT, r1 = rb * cosT;
  const y2 = h / 2 + rt * sinT, r2 = rt * cosT;
  const exactRadiusAtY = (y) =>
    y <= y1 ? Math.sqrt(rb * rb - (y + h / 2) ** 2) : y >= y2 ? Math.sqrt(rt * rt - (y - h / 2) ** 2) : r1 + ((y - y1) / (y2 - y1)) * (r2 - r1);
  const castRadius = (y, phi) => {
    const dx = Math.cos(phi), dz = Math.sin(phi);
    const hit = worldRef.castRay(new RAPIER.Ray({ x: 2 * dx, y, z: 2 * dz }, { x: -dx, y: 0, z: -dz }), 4, true);
    assert.ok(hit);
    return 2 - hit.timeOfImpact;
  };
  for (const y of [-0.45, y1, 0.5 * (y1 + y2), y2, 0.42]) {
    const r0 = castRadius(y, 0);
    const rMid = castRadius(y, Math.PI / 24);
    assert.ok(Math.abs(r0 - rMid) < 1e-6, `SO(2) rotational invariance at y=${y}`);
    assert.ok(Math.abs(rMid - exactRadiusAtY(y)) < 1e-5);
  }
  for (const fy of [-0.35, 0, 0.35]) {
    const expectedFr = frb + ((fy + fh / 2) / fh) * (frt - frb);
    const r0 = castRadius(5 + fy, 0);
    const rMid = castRadius(5 + fy, Math.PI / 32);
    assert.ok(Math.abs(r0 - rMid) < 1e-6, `frustum SO(2) invariance at fy=${fy}`);
    assert.ok(Math.abs(rMid - expectedFr) < 1e-5, `exact frustum radius at fy=${fy}: ${rMid} vs ${expectedFr}`);
  }
  await scene.unmount();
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

  // Uniformly scaled body with rotated inertiaOrientation and explicit inertiaDiagonal
  const scaledRotInertiaQuat = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.55, -0.85, 0.4)).normalize();
  const scaledRotBody = new THREE.Object3D();
  scaledRotBody.name = "ScaledRotatedInertia";
  scaledRotBody.position.set(15, 0, 0);
  scaledRotBody.scale.set(2, 2, 2);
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
  assert.equal(jitterBody.numColliders(), 1, "1-ULP TRS uniform scale (<= 1e-6) mounts single native TaperedCapsuleCollider");

  const anisoBody = byName("AnisoTapered");
  assert.equal(anisoBody.numColliders(), 1, "2e-5 anisotropy (> 1e-6) routes to roundHull ConvexHullCollider");
  assert.ok(Math.abs(anisoBody.mass() - 0.3772) < 0.01, `Parry native ConvexHull mass=${anisoBody.mass()}`);

  const frustumBody = byName("Frustum");
  assert.equal(frustumBody.numColliders(), 1, "Frustum mounts single native TaperedCylinderCollider");
  const exactFrustumV = (Math.PI * 1.0 * (0.25 * 0.25 + 0.25 * 0.5 + 0.5 * 0.5)) / 3;
  assert.ok(Math.abs(frustumBody.mass() - exactFrustumV) < 1e-5, `Exact Parry TaperedCylinder volume: ${frustumBody.mass()} vs ${exactFrustumV}`);
  assert.ok(Math.abs(frustumBody.localCom().y - 3 / 28) < 1e-5, "Exact Parry frustum centerY = 3/28");

  // Verify offset child triaxial ellipsoid collider derives mass & CoM natively from Parry ConvexHull
  const ellBody = byName("EllipsoidBody");
  const exactEllV = (4 / 3) * Math.PI * 0.5 * 1.0 * 1.5;
  assert.ok(Math.abs(ellBody.mass() - exactEllV) / exactEllV < 0.02, "Parry native 32-gon triaxial ellipsoid volume");
  assert.ok(
    Math.hypot(ellBody.localCom().x - 1.2, ellBody.localCom().y - -0.4, ellBody.localCom().z - 0.8) < 1e-4,
    "offset child ellipsoid CoM in body frame",
  );

  // Box(1, 2, 3) with mass=12 has central principal inertia [12*(4+9)/12, 12*(1+9)/12, 12*(1+4)/12] = [13, 10, 5]
  const offAxisBody = byName("OffAxisComBox");
  const boxI = [offAxisBody.principalInertia().x, offAxisBody.principalInertia().y, offAxisBody.principalInertia().z].sort((a, b) => a - b);
  assert.ok(Math.abs(boxI[0] - 5) < 1e-4 && Math.abs(boxI[1] - 10) < 1e-4 && Math.abs(boxI[2] - 13) < 1e-4);

  // Verify uniform s^2 scaled explicit inertiaDiagonal + inertiaOrientation pass-through
  const srBody = byName("ScaledRotatedInertia");
  const srFrame = srBody.principalInertiaLocalFrame();
  const srDiag = srBody.principalInertia();
  assert.ok(Math.abs(srDiag.x - 12) < 1e-4 && Math.abs(srDiag.y - 20) < 1e-4 && Math.abs(srDiag.z - 28) < 1e-4);
  const qDot = Math.abs(
    srFrame.x * scaledRotInertiaQuat.x +
      srFrame.y * scaledRotInertiaQuat.y +
      srFrame.z * scaledRotInertiaQuat.z +
      srFrame.w * scaledRotInertiaQuat.w,
  );
  assert.ok(Math.abs(1 - qDot) < 1e-5, "rotated inertiaOrientation preserved");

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

test("r3f 8: native filter hooks isolate unnamed colliders from named collideWithSystems and notCollideWithSystems", async () => {
  const sceneRoot = new THREE.Scene();
  const makeBox = (name, x) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.5));
    m.name = name;
    m.position.set(x, 0, 0);
    sceneRoot.add(m);
    return m;
  };
  const sensorNode = makeBox("OnlyPlayerSensor", 0);
  const unnamedNode = makeBox("Unnamed", 0);
  const playerNode = makeBox("Player", 0);
  const excludedNode = makeBox("Excluded", 0);

  const asset = compileKhrScene(sceneRoot, [
    {
      node: sensorNode,
      trigger: {
        shape: { type: "box", size: [0.5, 0.5, 0.5] },
        collisionSystems: ["sensor"],
        collideWithSystems: ["player"],
      },
    },
    { node: unnamedNode, motion: { mass: 1 }, collider: { shape: { type: "box", size: [0.5, 0.5, 0.5] } } },
    {
      node: playerNode,
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [0.5, 0.5, 0.5] }, collisionSystems: ["player"] },
    },
    {
      node: excludedNode,
      motion: { mass: 1 },
      collider: {
        shape: { type: "box", size: [0.5, 0.5, 0.5] },
        collisionSystems: [],
        notCollideWithSystems: ["player"],
      },
    },
  ]);

  const entered = [];
  const scene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, {
        asset,
        onIntersectionEnter: (e) => entered.push(e.other.rigidBodyObject?.name),
      }),
    ]),
  );
  await scene.advance(3);
  assert.ok(entered.includes("Player"), `expected Player overlap, got ${JSON.stringify(entered)}`);
  assert.equal(entered.includes("Unnamed"), false, "unnamed collider must not trigger player-only sensor");
  assert.equal(entered.includes("Excluded"), false, "empty collisionSystems must not trigger player-only sensor");
  await scene.unmount();
});

test("r3f 9: kinematicVelocity bodies with non-zero KHR mass stay kinematic without throwing, and explicit inertiaDiagonal scales by s^2", async () => {
  const sceneRoot = new THREE.Scene();
  const platformNode = new THREE.Object3D();
  platformNode.name = "Platform";
  platformNode.position.set(4, 0, 0);
  sceneRoot.add(platformNode);

  const glb = await exportKhrGlb(sceneRoot, [
    {
      node: platformNode,
      motion: { isKinematic: true, mass: 250, linearVelocity: [0, 1.5, 0] },
      collider: { shape: { type: "box", size: [1, 0.2, 1] } },
    },
  ]);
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
  assert.ok(platform);
  assert.equal(platform.isKinematic(), true, "Platform stays kinematic despite KHR motion.mass");

  await scene.advance(30);
  assert.ok(platform.translation().y > 0.5, `kinematicVelocity platform moved upward (y=${platform.translation().y})`);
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

  // Verify native Rapier 0.21 setMotorMaxForce latch: holds closed under gentle nudge, pops open under crash impulse
  const latchRoot = new THREE.Scene();
  const postNode = new THREE.Object3D();
  postNode.name = "Post";
  const doorNode = new THREE.Object3D();
  doorNode.name = "LatchedDoor";
  const leafNode = new THREE.Object3D();
  leafNode.name = "DoorLeaf";
  leafNode.position.set(0.5, 0, 0);
  doorNode.add(leafNode);
  latchRoot.add(postNode, doorNode);

  const latchAsset = compileKhrScene(latchRoot, [
    { node: postNode, motion: { isKinematic: true }, collider: { shape: { type: "box", size: [0.1, 1, 0.1] } } },
    {
      node: doorNode,
      motion: { mass: 10, gravityFactor: 0 },
      joint: {
        connectedNodeName: "Post",
        kind: "revolute",
        axis: [0, 1, 0],
        limits: [0, 1.5],
        drive: { type: "angular", mode: "force", axis: 1, positionTarget: 0, stiffness: 5000, damping: 50, maxForce: 15 },
      },
    },
    { node: leafNode, collider: { shape: { type: "box", size: [1.0, 1.0, 0.05] } } },
  ]);

  let liveLatch;
  const latchView = await mount(
    physics(
      [createElement(Stepper), createElement(r3fPkg.KhrScene, { asset: latchAsset, onAsset: (v) => { liveLatch = v; } })],
      { gravity: [0, 0, 0] },
    ),
  );
  const doorBody = liveLatch.bodies.find((b) => b.object.name === "LatchedDoor").ref.current;
  // Gentle 0.15 N*m*s impulse: 15 N*m latch arrests and snaps door back near 0 rad
  doorBody.applyTorqueImpulse({ x: 0, y: 0.15, z: 0 }, true);
  await latchView.advance(45);
  const closedYaw = 2 * Math.asin(Math.abs(doorBody.rotation().y));
  assert.ok(closedYaw < 0.05, `15 N*m latch held door shut against weak nudge (yaw=${closedYaw})`);

  // Crash 25 N*m*s impulse: overwhelms 15 N*m maxForce cap and swings door wide open (> 1.0 rad)
  doorBody.applyTorqueImpulse({ x: 0, y: 25, z: 0 }, true);
  await latchView.advance(30);
  const poppedYaw = 2 * Math.asin(Math.abs(doorBody.rotation().y));
  assert.ok(poppedYaw > 1.0, `crash impulse popped 15 N*m maxForce latch wide open (yaw=${poppedYaw})`);
  await latchView.unmount();
});

test("r3f 10: <KhrScene /> mounts pre-parsed KhrParsedAsset directly, binds group ref, simulates finite and infinite KHR_implicit_shapes planes, and composable <KhrCollider /> + <KhrJoint /> bind onto external RigidBody refs", async () => {
  const root = new THREE.Scene();
  const finFloor = new THREE.Object3D();
  finFloor.name = "FinitePad";
  finFloor.position.y = 1; // Keep the halfspace from masking a missing finite pad.
  const infPlane = new THREE.Object3D();
  infPlane.name = "InfinitePlane";

  const ball = new THREE.Group();
  ball.name = "DropBall";
  ball.position.set(1.5, 2.0, -1.0);
  const farBall = new THREE.Group();
  farBall.name = "FarDropBall";
  farBall.position.set(50.0, 2.0, -50.0);
  root.add(finFloor, infPlane, ball, farBall);

  const glb = await exportKhrGlb(root, [
    {
      nodeName: "FinitePad",
      collider: { shape: { type: "plane", sizeX: 20, sizeZ: 20, doubleSided: false }, friction: 0.7, restitution: 0 },
    },
    {
      nodeName: "InfinitePlane",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false }, friction: 0.7, restitution: 0 },
    },
    {
      nodeName: "DropBall",
      motion: { mass: 5 },
      collider: { shape: { type: "sphere", radius: 0.3 }, restitution: 0 },
    },
    {
      nodeName: "FarDropBall",
      motion: { mass: 5 },
      collider: { shape: { type: "sphere", radius: 0.3 }, restitution: 0 },
    },
  ]);

  const asset = await parseKhrGlb(glb);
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
    assert.equal(warnings.length, 0, `infinite plane mounted cleanly without warnings (got: ${warnings.join("; ")})`);

    const ballRb = asset.bodies.find((b) => b.object.name === "DropBall")?.ref.current;
    const farBallRb = asset.bodies.find((b) => b.object.name === "FarDropBall")?.ref.current;
    assert.ok(ballRb && farBallRb);
    await scene.advance(90);
    assert.ok(Math.abs(ballRb.translation().y - 1.3) < 0.03, `ball landed on finite plane at y=${ballRb.translation().y}`);
    assert.ok(Math.abs(farBallRb.translation().y - 0.3) < 0.03, `far ball landed on infinite HalfSpaceCollider at y=${farBallRb.translation().y}`);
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

  const rigAsset = await parseKhrGlb(rigGlb);
  const chassisParsed = rigAsset.bodies.find((b) => b.object.name === "Chassis");
  const doorParsed = rigAsset.bodies.find((b) => b.object.name === "LeftDoor");
  const jointParsed = rigAsset.joints[0];
  const externalChassisRef = createRef();
  const liveColliders = new Set();

  function Controller() {
    useFrame((_, dt) => {
      externalChassisRef.current?.applyImpulse({ x: 0, y: 0, z: 20 * dt }, true);
    }, { priority: 1 });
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

  const asset = await parseKhrGlb(glb);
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

test("r3f 12: multi-instance <KhrScene /> isolates scene graphs, rigid-body refs, and joints; diagonal driven prismatic joint simulates in Rapier; collision filter slots reclaim across unmounts; KhrGlb exposes Drei preload", async () => {
  assert.equal(typeof r3fPkg.KhrGlb.preload, "function", "KhrGlb exposes Drei useGLTF.preload");
  assert.equal(typeof r3fPkg.KhrGlb.clear, "function", "KhrGlb exposes Drei useGLTF.clear");

  // 1. Multi-instance <KhrScene /> on a single shared KhrParsedAsset with a joint and diagonal prismatic axis
  const root = new THREE.Scene();
  const anchor = new THREE.Object3D();
  anchor.name = "Anchor";
  const slider = new THREE.Object3D();
  slider.name = "Slider";
  slider.position.set(0, 0.5, 0);
  root.add(anchor, slider);
  const sharedAsset = compileKhrScene(root, [
    {
      node: anchor,
      motion: { isKinematic: true },
      collider: { shape: { type: "box", size: [0.3, 0.3, 0.3] } },
    },
    {
      node: slider,
      motion: { mass: 2, gravityFactor: 0 },
      collider: { shape: { type: "box", size: [0.2, 0.2, 0.2] } },
      joint: {
        connectedNodeName: "Anchor",
        kind: "prismatic",
        axis: [1, 1, 0],
        limits: [-1, 1],
        drive: { type: "linear", mode: "force", axis: 0, positionTarget: 0.6, stiffness: 120, damping: 20 },
      },
    },
  ]);

  let instA = null;
  let instB = null;
  const view = await mount(
    physics(
      [
        createElement(Stepper),
        createElement(r3fPkg.KhrScene, {
          asset: sharedAsset,
          position: [-5, 0, 0],
          onAsset: (a) => {
            instA = a;
          },
        }),
        createElement(r3fPkg.KhrScene, {
          asset: sharedAsset,
          position: [5, 0, 0],
          onAsset: (b) => {
            instB = b;
          },
        }),
      ],
      { gravity: [0, 0, 0] },
    ),
  );

  assert.ok(instA && instB, "both <KhrScene /> instances fired onAsset");
  assert.notEqual(instA.scene, instB.scene, "isolated Three.js scene roots");
  assert.ok(instA.scene.parent && instB.scene.parent && instA.scene.parent !== instB.scene.parent, "neither scene reparented out");
  const sliderA = instA.bodies.find((b) => b.object.name === "Slider");
  const sliderB = instB.bodies.find((b) => b.object.name === "Slider");
  assert.notEqual(sliderA.object, sliderB.object, "isolated body Object3D clones");
  assert.notEqual(sliderA.ref.current, sliderB.ref.current, "isolated RapierRigidBody handles");
  assert.notEqual(instA.joints[0].ref.current, instB.joints[0].ref.current, "isolated Rapier ImpulseJoint handles");

  const startA = { ...sliderA.ref.current.translation() };
  const startB = { ...sliderB.ref.current.translation() };
  assert.ok(Math.abs(startA.x - -5) < 1e-4 && Math.abs(startB.x - 5) < 1e-4);

  // Advance physics: both sliders drive along diagonal [1, 1, 0] / sqrt(2) independently
  await view.advance(60);
  const endA = sliderA.ref.current.translation();
  const endB = sliderB.ref.current.translation();
  const dxA = endA.x - startA.x, dyA = endA.y - startA.y;
  const dxB = endB.x - startB.x, dyB = endB.y - startB.y;
  assert.ok(dxA > 0.25 && dyA > 0.25 && Math.abs(dxA - dyA) < 0.05, `instance A moved along [1,1,0]: (${dxA}, ${dyA})`);
  assert.ok(dxB > 0.25 && dyB > 0.25 && Math.abs(dxB - dyB) < 0.05, `instance B moved along [1,1,0]: (${dxB}, ${dyB})`);
  await view.unmount();

  // 2. Collision filter slot reclamation across sequential mount/unmount cycles (> 15 distinct named systems)
  const makeFilteredAsset = (prefix, count) => {
    const s = new THREE.Scene();
    const specs = [];
    for (let i = 0; i < count; i++) {
      const n = new THREE.Object3D();
      n.name = `${prefix}_B${i}`;
      n.position.set(i * 2, 0, 0);
      s.add(n);
      specs.push({
        node: n,
        motion: { isKinematic: true },
        collider: {
          shape: { type: "box", size: [0.5, 0.5, 0.5] },
          collisionSystems: [`${prefix}_sys_${i}`],
        },
      });
    }
    return compileKhrScene(s, specs);
  };
  const batch1 = makeFilteredAsset("Wave1", 10);
  const batch2 = makeFilteredAsset("Wave2", 10);
  const warnings = [];
  batch1.warn = (m) => warnings.push(String(m));
  batch2.warn = (m) => warnings.push(String(m));

  const slotScene = await mount(
    physics([createElement(r3fPkg.KhrScene, { key: "w1", asset: batch1 })]),
  );
  await slotScene.update(physics([]));
  await slotScene.update(physics([createElement(r3fPkg.KhrScene, { key: "w2", asset: batch2 })]));
  assert.equal(warnings.some((w) => w.includes("exhausted")), false, "slots reclaimed cleanly across unmounts");
  await slotScene.unmount();
});

test("r3f 13: <KhrGlb /> simulates all 11 official JointTypes.glb joints, and <KhrJoint /> drives 2-DOF gimbals with rotated body frames and in-place target updates", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "JointTypes.glb"));
  let jointAsset;
  let resolveJointAsset;
  const ready = new Promise((r) => {
    resolveJointAsset = r;
  });
  const glbScene = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, {
        src: toDataUri(bytes),
        onAsset: (v) => {
          jointAsset = v;
          resolveJointAsset(v);
        },
      }),
    ]),
  );
  await ready;
  assert.equal(jointAsset.joints.length, 11, "all 11 JointTypes.glb joints parsed");
  assert.ok(jointAsset.joints.every((j) => j.ref.current !== null), "all 11 Rapier ImpulseJoint handles live");
  await glbScene.advance(60);
  await glbScene.unmount();

  // 2-DOF gimbal with pre-rotated child body (90 deg Y offset) + dual-axis servo drives + in-place live update
  const qRotY90 = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
  const gimRoot = new THREE.Scene();
  const baseNode = new THREE.Group();
  baseNode.name = "GimbalBase";
  const armNode = new THREE.Group();
  armNode.name = "GimbalArm";
  armNode.position.set(0, 1, 0);
  armNode.quaternion.copy(qRotY90.clone().invert());
  gimRoot.add(baseNode, armNode);

  const asset = compileKhrScene(gimRoot, [
    { node: baseNode, motion: { isKinematic: true }, collider: { shape: { type: "box", size: [0.4, 0.4, 0.4] } } },
    {
      node: armNode,
      motion: { mass: 1, gravityFactor: 0 },
      collider: { shape: { type: "box", size: [0.3, 0.8, 0.3] } },
      joint: {
        connectedNode: baseNode,
        connectedFrame: { translation: [0, 0.5, 0], rotation: [0, 0, 0, 1] },
        frame: { translation: [0, -0.5, 0], rotation: qRotY90.toArray() },
        limits: [
          { linearAxes: [0, 1, 2], min: 0, max: 0 },
          { angularAxes: [1], min: 0, max: 0 },
          { angularAxes: [0], min: -0.6, max: 0.6 },
          { angularAxes: [2], min: -0.6, max: 0.6 },
        ],
        drives: [
          { type: "angular", axis: 0, mode: "acceleration", positionTarget: 0.35, stiffness: 250, damping: 35 },
          { type: "angular", axis: 2, mode: "acceleration", positionTarget: -0.25, stiffness: 250, damping: 35 },
        ],
      },
    },
  ]);

  let live;
  const rig = await mount(
    physics(
      [createElement(Stepper), createElement(r3fPkg.KhrScene, { asset, onAsset: (v) => { live = v; } })],
      { gravity: [0, 0, 0] },
    ),
  );
  const armBody = live.bodies.find((b) => b.object.name === "GimbalArm").ref.current;
  const liveLink = live.joints[0];
  const initialHandle = liveLink.ref.current.handle;

  await rig.advance(120);
  const readRotVec = () => {
    const r = armBody.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w).multiply(qRotY90).normalize();
    if (q.w < 0) q.set(-q.x, -q.y, -q.z, -q.w);
    const s = Math.hypot(q.x, q.y, q.z);
    const k = s > 1e-8 ? (2 * Math.atan2(s, q.w)) / s : 2;
    return new THREE.Vector3(q.x * k, q.y * k, q.z * k);
  };
  const rv1 = readRotVec();
  assert.ok(Math.abs(rv1.y) < 1e-4 && Math.abs(rv1.x - 0.35) < 0.02 && Math.abs(rv1.z - -0.25) < 0.02);

  // Scrub drive targets in-place and re-render: handle stays identical (zero joint recreation)
  liveLink.drives = [
    { type: "angular", axis: 0, mode: "acceleration", positionTarget: -0.3, stiffness: 250, damping: 35 },
    { type: "angular", axis: 2, mode: "acceleration", positionTarget: 0.2, stiffness: 250, damping: 35 },
  ];
  await rig.update(
    physics(
      [createElement(Stepper), createElement(r3fPkg.KhrScene, { asset, onAsset: () => {} })],
      { gravity: [0, 0, 0] },
    ),
  );
  assert.equal(liveLink.ref.current.handle, initialHandle, "in-place drive update preserved ImpulseJoint handle");
  await rig.advance(120);
  const rv2 = readRotVec();
  assert.ok(Math.abs(rv2.y) < 1e-4 && Math.abs(rv2.x - -0.3) < 0.02 && Math.abs(rv2.z - 0.2) < 0.02);
  await rig.unmount();
});

test("r3f 14: <KhrJoint /> link.ref.current exposes Rapier 0.21.2 forceImpulse, torqueImpulse, isEnabled, and setEnabled breakaway release", async () => {
  const root = new THREE.Group();
  const post = new THREE.Group();
  post.name = "Post";
  post.position.set(0, 4, 0);
  const door = new THREE.Group();
  door.name = "Door";
  door.position.set(0.5, 4, 0);
  root.add(post, door);

  const asset = compileKhrScene(root, [
    { node: post, motion: { isKinematic: true }, collider: { shape: { type: "box", size: [0.2, 0.2, 0.2] }, isTrigger: true } },
    {
      node: door,
      motion: { mass: 10 },
      collider: { shape: { type: "box", size: [0.5, 0.4, 0.1] }, isTrigger: true },
      joint: {
        connectedNode: post,
        connectedFrame: { translation: [0, 0, 0], rotation: [0, 0, 0, 1] },
        frame: { translation: [-0.5, 0, 0], rotation: [0, 0, 0, 1] },
        limits: [
          { linearAxes: [0, 1, 2], min: 0, max: 0 },
          { angularAxes: [0, 1], min: 0, max: 0 },
        ],
        drives: [
          { type: "angular", axis: 2, mode: "force", positionTarget: 0, stiffness: 8000, damping: 200, maxForce: 60 },
        ],
      },
    },
  ]);

  let live;
  const dt = 1 / 60;
  const rig = await mount(
    physics(
      [createElement(Stepper), createElement(r3fPkg.KhrScene, { asset, onAsset: (v) => { live = v; } })],
      { gravity: [0, -9.81, 0] },
    ),
  );
  await rig.advance(90);

  const doorBody = live.bodies.find((b) => b.object.name === "Door").ref.current;
  const joint = live.joints[0].ref.current;
  assert.equal(joint.isEnabled(), true);

  const fi = joint.forceImpulse();
  const ti = joint.torqueImpulse();
  const forceN = Math.hypot(fi.x, fi.y, fi.z) / dt;
  const torqueNm = Math.hypot(ti.x, ti.y, ti.z) / dt;
  assert.ok(Math.abs(forceN - 98.1) / 98.1 < 0.03, `forceN=${forceN}`);
  assert.ok(Math.abs(torqueNm - 49.05) / 49.05 < 0.03, `torqueNm=${torqueNm}`);

  const yBefore = doorBody.translation().y;
  joint.setEnabled(false);
  assert.equal(joint.isEnabled(), false);
  assert.deepEqual({ ...joint.forceImpulse() }, { x: 0, y: 0, z: 0 });
  assert.deepEqual({ ...joint.torqueImpulse() }, { x: 0, y: 0, z: 0 });

  await rig.advance(15);
  assert.ok(doorBody.translation().y < yBefore - 0.1, "disabled <KhrJoint /> released cantilevered door");
  await rig.unmount();
});

test("r3f 15: <KhrGlb /> emits zero R3F 10 state.gl WebGPU warnings, configures Draco/Meshopt/KTX2 across WebGPU & WebGL renderers, and runs extendLoader last", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "MotionProperties.glb"));
  const uriA = toDataUri(bytes);

  const warnings = [];
  const origWarn = console.warn;
  console.warn = (...args) => {
    warnings.push(args.map(String).join(" "));
  };

  try {
    r3fPkg.KhrGlb.clear(uriA);
    r3fPkg.KhrGlb.setDecoderPath("/custom/draco/");
    r3fPkg.KhrGlb.setKTX2TranscoderPath("/custom/basis/");

    let capturedLoader = null;
    let resolveAsset;
    const ready = new Promise((resolve) => {
      resolveAsset = resolve;
    });

    const rig = await mount(
      physics([
        createElement(Stepper),
        createElement(r3fPkg.KhrGlb, {
          src: uriA,
          ktx2: true,
          extendLoader: (loader) => {
            capturedLoader = loader;
          },
          onAsset: (a) => resolveAsset(a),
        }),
      ]),
    );
    await ready;

    assert.equal(
      warnings.some((w) => w.includes("Accessing state.gl")),
      false,
      `unexpected R3F 10 state.gl deprecation warning: ${warnings.join(" | ")}`,
    );
    assert.ok(capturedLoader?.dracoLoader, "extendLoader sees attached DRACOLoader");
    assert.equal(capturedLoader.dracoLoader.decoderPaths.wasm, "/custom/draco/draco_decoder.wasm");
    assert.ok(capturedLoader?.ktx2Loader, "extendLoader sees attached KTX2Loader");
    assert.equal(capturedLoader.ktx2Loader.transcoderPath, "/custom/basis/");
    assert.ok(capturedLoader?.meshoptDecoder, "extendLoader sees attached MeshoptDecoder");

    await rig.unmount();
    r3fPkg.KhrGlb.clear(uriA);
    r3fPkg.KhrGlb.disposeDecoders();

    // WebGPU renderer support detection via KhrGlb.preload options object
    const webgpuFeatures = [];
    const webgpuRenderer = {
      isWebGPURenderer: true,
      hasFeature: (feature) => {
        webgpuFeatures.push(feature);
        return feature === "texture-compression-bc";
      },
    };
    let preloadWebGpuKtx2 = null;
    r3fPkg.KhrGlb.preload(uriA, {
      draco: "/preload/draco/",
      ktx2: "/preload/basis/",
      renderer: webgpuRenderer,
      extendLoader: (loader) => {
        preloadWebGpuKtx2 = loader.ktx2Loader;
      },
    });
    assert.ok(webgpuFeatures.includes("texture-compression-bc"), "queried WebGPURenderer.hasFeature");
    assert.equal(preloadWebGpuKtx2?.transcoderPath, "/preload/basis/");
    assert.equal(preloadWebGpuKtx2?.workerConfig?.bptcSupported, true);
    assert.equal(preloadWebGpuKtx2?.workerConfig?.astcSupported, false);
    r3fPkg.KhrGlb.clear(uriA);
    r3fPkg.KhrGlb.disposeDecoders();

    // WebGL renderer support detection via KhrGlb.preload options object
    const webglExts = [];
    const webglRenderer = {
      extensions: {
        has: (ext) => {
          webglExts.push(ext);
          return ext === "EXT_texture_compression_bptc";
        },
        get: () => ({ getSupportedProfiles: () => [] }),
      },
    };
    let preloadWebGlKtx2 = null;
    r3fPkg.KhrGlb.preload(uriA, {
      ktx2: true,
      renderer: webglRenderer,
      extendLoader: (loader) => {
        preloadWebGlKtx2 = loader.ktx2Loader;
      },
    });
    assert.ok(webglExts.includes("EXT_texture_compression_bptc"), "queried WebGLRenderer.extensions.has");
    assert.equal(preloadWebGlKtx2?.workerConfig?.bptcSupported, true);
  } finally {
    console.warn = origWarn;
    r3fPkg.KhrGlb.clear(uriA);
    r3fPkg.KhrGlb.disposeDecoders();
    r3fPkg.KhrGlb.setDecoderPath("https://www.gstatic.com/draco/versioned/decoders/1.5.7/");
    r3fPkg.KhrGlb.setKTX2TranscoderPath("https://www.gstatic.com/basis-universal/versioned/2021-04-15-ba1c3e4/");
  }
});

test("r3f 16: more than 15 named collision systems all mount and filter accurately via native Rapier hooks", async () => {
  const scene = new THREE.Scene();
  const specs = Array.from({ length: 17 }, (_, i) => {
    const node = new THREE.Object3D();
    node.name = `n${i}`;
    node.position.x = i * 5;
    scene.add(node);
    return { node, collider: { shape: { type: "box", size: [1, 1, 1] }, collisionSystems: [`sys${i}`], collideWithSystems: [`sys${i}`] } };
  });
  const warnings = [];
  const origWarn = console.warn;
  console.warn = (...args) => warnings.push(args.join(" "));
  try {
    let live;
    const sim = await mount(
      physics([createElement(Stepper), createElement(r3fPkg.KhrScene, { asset: compileKhrScene(scene, specs), onAsset: (a) => (live = a) })]),
    );
    await sim.advance(2);
    const body = live.bodies[0].ref.current;
    assert.equal(body.numColliders(), 17, "all 17 named collision systems mount without hitting a 15-bit cap");
    assert.equal(warnings.filter((w) => w.includes("collision groups exhausted")).length, 0);
    await sim.unmount();
  } finally {
    console.warn = origWarn;
  }

  // Verify live Rapier contact filtering on systems beyond index 15 (matching collides, non-matching passes through).
  const makePair = (x, otherSys) => {
    const s = new THREE.Scene();
    const floor = new THREE.Object3D();
    floor.name = "floor";
    floor.position.set(x, 0, 0);
    s.add(floor);
    const ball = new THREE.Object3D();
    ball.name = "ball";
    ball.position.set(x, 2, 0);
    s.add(ball);
    return compileKhrScene(s, [
      { node: floor, collider: { shape: { type: "box", size: [4, 0.5, 4] }, collisionSystems: ["sys_20"] } },
      { node: ball, motion: { mass: 1 }, collider: { shape: { type: "sphere", radius: 0.4 }, collisionSystems: [otherSys], collideWithSystems: ["sys_20"] } },
    ]);
  };
  const makeBlockedPair = () => {
    const s = new THREE.Scene();
    const floor = new THREE.Object3D();
    floor.name = "floor";
    floor.position.set(10, 0, 0);
    s.add(floor);
    const ball = new THREE.Object3D();
    ball.name = "ball";
    ball.position.set(10, 2, 0);
    s.add(ball);
    return compileKhrScene(s, [
      { node: floor, collider: { shape: { type: "box", size: [4, 0.5, 4] }, collisionSystems: ["sys_20"], collideWithSystems: ["sys_21"] } },
      { node: ball, motion: { mass: 1 }, collider: { shape: { type: "sphere", radius: 0.4 }, collisionSystems: ["sys_22"], collideWithSystems: ["sys_20"] } },
    ]);
  };
  let hitAsset;
  let passAsset;
  const filterSim = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrScene, { asset: makePair(0, "sys_21"), onAsset: (a) => (hitAsset = a) }),
      createElement(r3fPkg.KhrScene, { asset: makeBlockedPair(), onAsset: (a) => (passAsset = a) }),
    ]),
  );
  await filterSim.advance(90);
  const hitY = hitAsset.bodies.find((b) => b.object.name === "ball").ref.current.translation().y;
  const passY = passAsset.bodies.find((b) => b.object.name === "ball").ref.current.translation().y;
  assert.ok(hitY > 0.5 && hitY < 0.8, `matching systems beyond bit 15 should land on floor, got y=${hitY}`);
  assert.ok(passY < -2, `non-matching systems beyond bit 15 should pass through floor, got y=${passY}`);
  await filterSim.unmount();
});

test("r3f 17: extendLoader plugins apply only to the asset that asked for them", async () => {
  const uri = async (name) => {
    const scene = new THREE.Scene();
    const node = new THREE.Object3D();
    node.name = name;
    scene.add(node);
    return toDataUri(new Uint8Array(await exportKhrGlb(scene)));
  };
  const parsedNames = [];
  const extendLoader = (loader) =>
    loader.register(() => ({
      name: "TEST_plugin",
      afterRoot(gltf) {
        parsedNames.push(gltf.scene.children[0].name);
        return null;
      },
    }));
  const settle = () => new Promise((r) => setTimeout(r, 100));
  const [a, b, c] = await Promise.all(["A", "B", "C"].map(uri));
  // A and B load concurrently, C afterwards.
  r3fPkg.KhrGlb.preload(a, { draco: false, extendLoader });
  r3fPkg.KhrGlb.preload(b, { draco: false });
  await settle();
  r3fPkg.KhrGlb.preload(c, { draco: false });
  await settle();
  assert.deepEqual(parsedNames, ["A"]);
  for (const src of [a, b, c]) r3fPkg.KhrGlb.clear(src);
});

test("r3f 18: a scaled parent group scales joint anchors, slider travel, and center of mass", async () => {
  const run = async (scale) => {
    const scene = new THREE.Scene();
    const add = (name, x, y) => {
      const node = new THREE.Object3D();
      node.name = name;
      node.position.set(x, y, 0);
      scene.add(node);
      return node;
    };
    const post = add("Post", 0, 0);
    const welded = add("Welded", 0, 1);
    const slider = add("Slider", 3, 0);
    const weighted = add("Weighted", 6, 0);
    const collider = { shape: { type: "box", size: [0.1, 0.1, 0.1] } };
    const asset = compileKhrScene(scene, [
      { node: post, collider },
      { node: welded, motion: { mass: 1 }, collider, joint: { connectedNode: post, kind: "fixed" } },
      {
        node: slider,
        motion: { mass: 1 },
        collider,
        joint: {
          connectedNode: post,
          kind: "prismatic",
          axis: [0, 1, 0],
          limits: [0, 1],
          drive: { mode: "acceleration", positionTarget: 0.5, stiffness: 200, damping: 30 },
        },
      },
      { node: weighted, motion: { mass: 2, centerOfMass: [0.25, 0, 0], inertiaDiagonal: [1, 1, 1] }, collider },
    ]);
    let live;
    const sim = await mount(
      physics(
        [
          createElement(Stepper),
          createElement("group", { scale }, createElement(r3fPkg.KhrScene, { asset, onAsset: (a) => (live = a) })),
        ],
        { gravity: [0, 0, 0] },
      ),
    );
    await sim.advance(180);
    const body = (name) => live.bodies.find((b) => b.object.name === name).ref.current;
    const w = body("Welded").translation();
    const s = body("Slider").translation();
    const result = [w.x, w.y, s.x, Math.abs(s.y), body("Weighted").localCom().x];
    await sim.unmount();
    return result;
  };
  for (const scale of [1, 2]) {
    const got = await run(scale);
    [0, 1, 3, 0.5, 0.25].forEach((expected, i) =>
      assert.ok(Math.abs(got[i] - expected * scale) < 0.01 * scale, `scale ${scale} value ${i}: expected ${expected * scale}, got ${got[i]}`),
    );
  }
});

test("r3f 19: scalar motion.mass < baseMass scales mass down accurately in Rapier WASM instead of clamping to unit-density volume", async () => {
  const root = new THREE.Scene();
  const lightBox = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 2)); // volume = 8 m^3 -> unit-density baseMass = 8
  lightBox.name = "LightBox";
  root.add(lightBox);

  const asset = compileKhrScene(root, [
    {
      node: lightBox,
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [2, 2, 2] } },
    },
  ]);

  let live;
  const sim = await mount(
    physics([createElement(Stepper), createElement(r3fPkg.KhrScene, { asset, onAsset: (a) => (live = a) })]),
  );
  await sim.advance(1);
  const rb = live.bodies.find((b) => b.object.name === "LightBox")?.ref.current;
  assert.ok(rb);
  assert.ok(Math.abs(rb.mass() - 2) < 1e-4, `Expected mass=2, got ${rb.mass()}`);
  // Solid 2x2x2 cube of mass 2 has principal inertia I = m*(a^2+b^2)/12 = 2*8/12 = 4/3
  const inertia = rb.principalInertia();
  assert.ok(Math.abs(inertia.x - 4 / 3) < 1e-3, `Expected I_x=4/3, got ${inertia.x}`);
  await sim.unmount();
});

test("r3f 20: inverted cone uses native TaperedCylinderCollider without frame flip, and filter removal / density remount keep ActiveHooks and contacts accurate", async () => {
  // 1. Inverted cone (radiusBottom=0, radiusTop=0.5, height=1.0) keeps identity rotationWrtParent and exact mass/CoM/raycast
  const coneRoot = new THREE.Scene();
  const invConeNode = new THREE.Object3D();
  invConeNode.name = "InvertedCone";
  coneRoot.add(invConeNode);
  const coneAsset = compileKhrScene(coneRoot, [
    {
      node: invConeNode,
      motion: {},
      collider: { shape: { type: "cylinder", height: 1.0, radiusBottom: 0, radiusTop: 0.5 } },
    },
  ]);

  let liveCone;
  let coneWorld;
  function GrabConeWorld() {
    coneWorld = useRapier().world;
    return null;
  }
  const coneSim = await mount(
    physics(
      [createElement(Stepper), createElement(GrabConeWorld), createElement(r3fPkg.KhrScene, { asset: coneAsset, onAsset: (a) => (liveCone = a) })],
      { gravity: [0, 0, 0] },
    ),
  );
  await coneSim.advance(1);
  const coneRb = liveCone.bodies[0].ref.current;
  const coneCol = coneRb.collider(0);
  assert.equal(coneCol.shapeType(), RAPIER.ShapeType.TaperedCylinder);
  const rot = coneCol.rotationWrtParent();
  assert.ok(Math.abs(rot.x) < 1e-6 && Math.abs(rot.y) < 1e-6 && Math.abs(rot.z) < 1e-6 && Math.abs(Math.abs(rot.w) - 1) < 1e-6, "no 180-deg X flip on inverted cone frame");
  const exactVol = (Math.PI * 0.5 * 0.5 * 1.0) / 3;
  assert.ok(Math.abs(coneRb.mass() - exactVol) < 1e-5, `mass=${coneRb.mass()} vs ${exactVol}`);
  assert.ok(Math.abs(coneRb.localCom().y - 0.25) < 1e-5, `comY=${coneRb.localCom().y}`);
  const hitTop = coneWorld.castRayAndGetNormal(new RAPIER.Ray({ x: 0, y: 2, z: 0 }, { x: 0, y: -1, z: 0 }), 4, true);
  assert.ok(hitTop && Math.abs(2 - hitTop.timeOfImpact - 0.5) < 1e-5 && hitTop.normal.y > 0.999);
  const hitMid = coneWorld.castRayAndGetNormal(new RAPIER.Ray({ x: 2, y: 0, z: 0 }, { x: -1, y: 0, z: 0 }), 4, true);
  assert.ok(hitMid && Math.abs(2 - hitMid.timeOfImpact - 0.25) < 1e-5, `mid radius=${hitMid && 2 - hitMid.timeOfImpact}`);
  await coneSim.unmount();

  // 2. Removing collisionFilter clears KhrFilterHooks bits without dropping contacts; density remount keeps filter active and balances onCollider(null)
  const filterRoot = new THREE.Scene();
  const floorNode = new THREE.Object3D();
  floorNode.name = "FilterFloor";
  filterRoot.add(floorNode);
  const filteredFloorAsset = compileKhrScene(filterRoot, [
    {
      node: floorNode,
      collider: {
        shape: { type: "box", size: [6, 0.5, 6] },
        collisionSystems: ["ground"],
        collideWithSystems: ["other"],
      },
    },
  ]);
  const unfilteredFloorAsset = compileKhrScene(filterRoot, [
    {
      node: floorNode,
      collider: {
        shape: { type: "box", size: [6, 0.5, 6] },
      },
    },
  ]);
  const filterItem = filteredFloorAsset.bodies[0].colliders[0];
  const unfilteredItem = unfilteredFloorAsset.bodies[0].colliders[0];
  const ballRoot = new THREE.Scene();
  const ballNode = new THREE.Object3D();
  ballNode.name = "DropBall";
  ballNode.position.set(0, 2, 0);
  ballRoot.add(ballNode);
  const ballAsset = compileKhrScene(ballRoot, [
    {
      node: ballNode,
      motion: { mass: 1 },
      collider: { shape: { type: "sphere", radius: 0.3 }, collisionSystems: ["hero"] },
    },
  ]);

  const seenHandles = [];
  const nullCalls = [];
  let activeFloorCol = null;
  let liveBall;
  const renderFilterSim = (item, asset, density) =>
    physics([
      createElement(Stepper),
      createElement(
        RigidBody,
        { type: "fixed", colliders: false },
        createElement(r3fPkg.KhrCollider, {
          item,
          asset,
          density,
          onCollider: (c) => {
            if (c) {
              activeFloorCol = c;
              seenHandles.push(c.handle);
            } else {
              activeFloorCol = null;
              nullCalls.push(true);
            }
          },
        }),
      ),
      createElement(r3fPkg.KhrScene, { asset: ballAsset, onAsset: (a) => (liveBall = a) }),
    ]);

  const filterSim = await mount(renderFilterSim(filterItem, filteredFloorAsset, 1));
  await filterSim.advance(1);
  const hookMask = RAPIER.ActiveHooks.FILTER_CONTACT_PAIRS | RAPIER.ActiveHooks.FILTER_INTERSECTION_PAIRS;
  assert.equal(activeFloorCol.activeHooks() & hookMask, hookMask, "filter hooks enabled on mount");

  // Remount via density change: old handle detached cleanly, new handle still has filter hooks active
  await filterSim.update(renderFilterSim(filterItem, filteredFloorAsset, 2));
  await filterSim.advance(1);
  assert.equal(seenHandles.length, 2, "density change mounted replacement collider");
  assert.equal(nullCalls.length, 1, "old collider reported null once on density remount");
  assert.equal(activeFloorCol.activeHooks() & hookMask, hookMask, "filter hooks preserved after density remount");

  // Remove collisionFilter dynamically: hook bits cleared so collider does NOT become a ghost under KhrFilterHooks
  await filterSim.update(renderFilterSim(unfilteredItem, unfilteredFloorAsset, 2));
  await filterSim.advance(90);
  assert.equal(activeFloorCol.activeHooks() & hookMask, 0, "filter hook bits cleared when collisionFilter removed");
  const ballY = liveBall.bodies[0].ref.current.translation().y;
  assert.ok(ballY > 0.45 && ballY < 0.7, `unfiltered floor still supports ball after filter removal (y=${ballY})`);

  await filterSim.unmount();
  assert.equal(nullCalls.length, 2, "onCollider(null) fired exactly once on final unmount");
});

async function mountGlb(glb, props = {}) {
  let resolve;
  const ready = new Promise((r) => (resolve = r));
  const view = await mount(
    physics([
      createElement(Stepper),
      createElement(r3fPkg.KhrGlb, { ...props, src: toDataUri(glb), onAsset: resolve }),
    ], { gravity: [0, 0, 0] }),
  );
  return { view, asset: await ready };
}

async function mountScaledInertia(scale, motion) {
  const root = new THREE.Scene();
  const node = new THREE.Object3D();
  node.name = "ScaledInertiaBody";
  node.scale.set(...scale);
  root.add(node);
  const glb = await exportKhrGlb(root, [
    { nodeName: node.name, motion, collider: { shape: { type: "box", size: [1, 1, 1] } } },
  ]);
  const { view, asset } = await mountGlb(glb);
  return { view, body: asset.bodies[0].ref.current };
}

// Local-space inertia tensor diagonal from Rapier's principal inertia + principal frame.
function tensorDiagonal(body) {
  const p = body.principalInertia();
  const f = body.principalInertiaLocalFrame();
  const m = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(f.x, f.y, f.z, f.w))).elements;
  const pv = [p.x, p.y, p.z];
  // three.js Matrix3.elements is column-major: R[i][k] = m[k * 3 + i]
  return [0, 1, 2].map((i) => [0, 1, 2].reduce((acc, k) => acc + m[k * 3 + i] ** 2 * pv[k], 0));
}

const peerName = "@pinkaphant/rapier3d-simd-compat";
const rapierPath = fs.realpathSync(createRequire(import.meta.url).resolve(peerName));
const peerVersion = JSON.parse(fs.readFileSync(path.resolve(path.dirname(rapierPath), "../package.json"), "utf8")).version;

test("r3f 20b: CAD, R3F and the React wrapper resolve one Rapier build", () => {
  for (const consumer of ["@khr3/cad", "@khr3/r3f", "@pinkaphant/react-three-rapier"]) {
    const resolved = createRequire(import.meta.resolve(consumer)).resolve(peerName);
    assert.equal(fs.realpathSync(resolved), rapierPath, consumer);
  }
  if (peerVersion === "0.21.5") assert.equal(RAPIER.version(), "0.21.5");
});

if (peerVersion === "0.21.4" && typeof RAPIER.scaleMassProperties !== "function") {
  test("r3f 21: 0.21.4 rejects non-uniform authored inertia with the missing capability named", async () => {
    // The published 0.21.4 peer must reject this operation explicitly. Never substitute averaged inertia.
    const root = new THREE.Scene();
    const node = new THREE.Object3D();
    node.name = "UnsupportedScale";
    node.scale.set(2, 1, 1);
    root.add(node);
    const asset = compileKhrScene(root, [{
      node, motion: { mass: 1, inertiaDiagonal: [1, 1, 1] }, collider: { shape: { type: "box", size: [1, 1, 1] } },
    }]);
    await assert.rejects(mount(physics([createElement(r3fPkg.KhrScene, { asset })])), /requires Rapier WASM with scaleMassProperties/);
  });
} else {
  test("r3f 21: non-uniform and reflected fixed-mass scaling uses the native Rapier API", async () => {
    assert.equal(typeof RAPIER.scaleMassProperties, "function");
    // 1. Fixed-mass cube [1,1,1] scaled [2,1,1] -> [1, 2.5, 2.5]; reflected [-2,1,1] gives the same tensor.
    for (const scale of [[2, 1, 1], [-2, 1, 1]]) {
      const { view, body } = await mountScaledInertia(scale, { mass: 1, inertiaDiagonal: [1, 1, 1] });
      const diag = tensorDiagonal(body);
      console.log(`cube [1,1,1] scale ${JSON.stringify(scale)}: mass ${body.mass()}, inertia tensor diag ${JSON.stringify(diag)}`);
      assert.ok(Math.abs(body.mass() - 1) < 1e-6, `mass ${body.mass()}`);
      assertNear3(diag, [1, 2.5, 2.5], `scaled cube inertia ${JSON.stringify(scale)}`);
      await view.unmount();
    }
    // Rz(45°) with moments [3,5,6] has Cxx=Cyy=3, Cxy=1, Czz=1.
    // Scaling X by ±2 gives Ixx=4, Iyy=13, Ixy=∓2. Probe the first column of inverse inertia.
    for (const sign of [1, -1]) {
      const { view, body } = await mountScaledInertia([sign * 2, 1, 1], {
        mass: 1, inertiaDiagonal: [3, 5, 6], inertiaOrientation: [0, 0, Math.sin(Math.PI / 8), Math.cos(Math.PI / 8)],
      });
      try {
        assertNear3(tensorDiagonal(body), [4, 13, 15], "rotated asymmetric body");
        body.applyTorqueImpulse({ x: 1, y: 0, z: 0 }, true);
        const w = body.angvel();
        assertNear3([w.x, w.y, w.z], [13 / 48, sign * 2 / 48, 0], "off-diagonal response", 1e-5);
      } finally {
        await view.unmount();
      }
    }
  });
}

test("r3f 21b: locked principal axes turn with the body and scale exact free moments", async (t) => {
  // 2. inertia [0,2,4] scaled [1,2,1], X locked: authored values kept, lock in the body frame.
  //    Iyy' = 1^2 C_x + 1^2 C_z = Iyy exactly (the unknown C_x cancels) -> 2.
  //    Izz' = 1^2 C_x + 2^2 C_y depends on the unknown C_x -> authored 4 kept, warned.
  {
    const warns = [];
    const warn = t.mock.method(console, "warn", (...a) => { warns.push(a.join(" ")); });
    const { view, body } = await mountScaledInertia([1, 2, 1], { mass: 1, inertiaDiagonal: [0, 2, 4] });
    warn.mock.restore();
    const diag = tensorDiagonal(body);
    body.applyTorqueImpulse({ x: 1, y: 0, z: 0 }, true);
    const wx = body.angvel();
    body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    body.applyTorqueImpulse({ x: 0, y: 1, z: 0 }, true);
    const wy = body.angvel();
    body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    body.applyTorqueImpulse({ x: 0, y: 0, z: 1 }, true);
    const wz = body.angvel();
    console.log(`[0,2,4] scale [1,2,1]: principal ${JSON.stringify(body.principalInertia())}, tensor diag ${JSON.stringify(diag)}, angvel after X/Y/Z torque ${JSON.stringify([wx, wy, wz])}, warnings ${JSON.stringify(warns)}`);
    assert.equal(wx.x, 0, `locked X axis rotated: ${wx.x}`);
    assert.ok(Math.abs(wx.y) < 1e-7 && Math.abs(wx.z) < 1e-7, `X torque leaked: ${JSON.stringify(wx)}`);
    assert.ok(Math.abs(diag[1] - 2) < 1e-5, `Iyy ${diag[1]} vs exact 2`);
    assert.ok(Math.abs(diag[2] - 4) < 1e-5, `Izz ${diag[2]} vs authored 4`);
    assert.ok(Math.abs(wy.y - 0.5) < 1e-5 && Math.abs(wz.z - 0.25) < 1e-5, `free axes: ${JSON.stringify([wy, wz])}`);
    assert.ok(warns.some((w) => w.includes("axis z")), `expected a warning for the inexact Z axis: ${JSON.stringify(warns)}`);
    // The lock is in the body frame: turn the body 90 deg about Y, so body X points along world -Z.
    body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    body.setRotation({ x: 0, y: Math.SQRT1_2, z: 0, w: Math.SQRT1_2 }, true);
    body.applyTorqueImpulse({ x: 0, y: 0, z: 1 }, true);
    const wBodyX = body.angvel();
    body.setAngvel({ x: 0, y: 0, z: 0 }, true);
    body.applyTorqueImpulse({ x: 1, y: 0, z: 0 }, true);
    const wBodyZ = body.angvel();
    console.log(`rotated 90 deg about Y: angvel after world-Z (body X) torque ${JSON.stringify(wBodyX)}, after world-X (body Z) torque ${JSON.stringify(wBodyZ)}`);
    assert.ok(Math.hypot(wBodyX.x, wBodyX.y, wBodyX.z) < 1e-6, `locked body X rotated after turning: ${JSON.stringify(wBodyX)}`);
    assert.ok(Math.abs(wBodyZ.x - 0.25) < 1e-5, `body Z free after turning (1/4): ${JSON.stringify(wBodyZ)}`);
  }

  // 3. inertia [0,2,4] under uniform scale [2,2,2], X locked: every free axis is exact, 4x each.
  {
    const { view, body } = await mountScaledInertia([2, 2, 2], { mass: 1, inertiaDiagonal: [0, 2, 4] });
    const diag = tensorDiagonal(body);
    console.log(`[0,2,4] uniform scale [2,2,2]: tensor diag ${JSON.stringify(diag)}`);
    assert.ok(Math.abs(diag[0]) < 1e-6 && Math.abs(diag[1] - 8) < 1e-4 && Math.abs(diag[2] - 16) < 1e-4, `uniform scale x4: ${JSON.stringify(diag)}`);
    await view.unmount();
  }
});

test("r3f 22: 11 kg mixed-density assembly keeps CoM X -0.4090909 and Iyy 2.7424242 when mounted", async () => {
  const cadPkg = await import("../../cad/dist/index.js");
  const b = cadPkg.createKhrAsset("MixedMassTest", { rapier: RAPIER });
  b.addBody("Core", {
    motion: { mass: 11 },
    density: 1000,
    parts: [{ shape: { type: "box", size: [1, 1, 1] }, position: [-0.5, 0, 0] }],
    colliders: [{ shape: { type: "box", size: [1, 1, 1] }, localPosition: [0.5, 0, 0], density: 100 }],
  });
  const { view, asset: live } = await mountGlb(await b.toGlb());
  const body = live.bodies.find((x) => x.object.name === "Core").ref.current;
  const com = body.localCom();
  const diag = tensorDiagonal(body);
  console.log(`mounted: mass ${body.mass()}, localCom ${JSON.stringify(com)}, tensor diag ${JSON.stringify(diag)}`);
  assert.ok(Math.abs(body.mass() - 11) < 1e-4, `mass ${body.mass()}`);
  assert.ok(Math.abs(com.x - -0.4090909) < 1e-6, `CoM X ${com.x}`);
  assert.ok(Math.abs(diag[1] - 2.7424242) < 1e-5, `Iyy ${diag[1]}`);
  body.applyTorqueImpulse({ x: 0, y: 1, z: 0 }, true);
  assert.ok(Math.abs(body.angvel().y - 1 / 2.7424242) < 1e-5);
  await view.unmount();
});

function assertNear3(actual, expected, label, eps = 1e-4) {
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) <= eps, `${label}: expected ${expected}, got ${actual}`));
}

test("r3f 23: borderRadius mounts Parry round shapes (RoundCuboid, RoundCylinder, RoundCone, RoundConvexHull) with Parry round mass", async () => {
  const root = new THREE.Scene();
  const names = ["RBox", "RCyl", "RCone", "RHullBody"];
  for (const [i, n] of names.entries()) {
    const o = new THREE.Object3D();
    o.name = n;
    o.position.set(i * 3, 0, 0);
    root.add(o);
  }
  const hullMesh = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshBasicMaterial());
  hullMesh.name = "RHull";
  root.getObjectByName("RHullBody").add(hullMesh);
  const glb = await exportKhrGlb(root, [
    { nodeName: "RBox", motion: { mass: 1 }, collider: { shape: { type: "box", size: [2, 1, 1], borderRadius: 0.1 } } },
    { nodeName: "RCyl", motion: { mass: 1 }, collider: { shape: { type: "cylinder", height: 1, radiusTop: 0.5, radiusBottom: 0.5, borderRadius: 0.1 } } },
    { nodeName: "RCone", motion: { mass: 1 }, collider: { shape: { type: "cylinder", height: 1, radiusTop: 0, radiusBottom: 0.5, borderRadius: 0.05 } } },
    { nodeName: "RHullBody", motion: { mass: 1 } },
    { nodeName: "RHull", collider: { meshNodeName: "RHull", convexHull: true, borderRadius: 0.1 } },
  ]);
  let asset;
  let resolve;
  const ready = new Promise((r) => (resolve = r));
  const view = await mount(
    physics([createElement(r3fPkg.KhrGlb, { src: toDataUri(glb), onAsset: (v) => { asset = v; resolve(v); } })], { gravity: [0, 0, 0] }),
  );
  await ready;
  const body = (n) => asset.bodies.find((b) => b.object.name === n).ref.current;
  const col = (n) => body(n).collider(0);
  const ST = RAPIER.ShapeType;
  const rows = names.map((n) => {
    const c = col(n);
    return { n, type: ST[c.shape.type], border: c.shape.borderRadius, mass: body(n).mass(), inertia: body(n).principalInertia() };
  });
  for (const r of rows) console.log(`${r.n}: ${r.type} borderRadius=${r.border} mass=${r.mass} principalInertia=${JSON.stringify(r.inertia)}`);
  assert.equal(col("RBox").shape.type, ST.RoundCuboid);
  assert.deepEqual([col("RBox").shape.halfExtents.x, col("RBox").shape.halfExtents.y, col("RBox").shape.halfExtents.z].map((v) => +v.toFixed(6)), [0.9, 0.4, 0.4]);
  assert.ok(Math.abs(col("RBox").shape.borderRadius - 0.1) < 1e-7);
  assert.equal(col("RCyl").shape.type, ST.RoundCylinder);
  assert.ok(Math.abs(col("RCyl").shape.halfHeight - 0.4) < 1e-6 && Math.abs(col("RCyl").shape.radius - 0.4) < 1e-6);
  assert.equal(col("RCone").shape.type, ST.RoundCone);
  assert.equal(col("RHullBody").shape.type, ST.RoundConvexPolyhedron);
  for (const r of rows) assert.ok(Math.abs(r.mass - 1) < 1e-4, `${r.n} mass ${r.mass}`);

  // Rounded box keeps the authored outer size: its density-1 mass equals Parry's round-cuboid volume,
  // (core + faces + edges + corners) = 1.8*0.8*0.8 + 2*0.1*(1.8*0.8 + 1.8*0.8 + 0.8*0.8) + pi*0.01*(1.8+0.8+0.8) + 4/3*pi*0.001.
  const probe = col("RBox");
  probe.setDensity(1);
  const expectedVol = 1.8 * 0.8 * 0.8 + 2 * 0.1 * (1.8 * 0.8 * 2 + 0.8 * 0.8) + Math.PI * 0.01 * (1.8 + 0.8 + 0.8) + (4 / 3) * Math.PI * 0.001;
  console.log(`round cuboid density-1 mass ${probe.mass()} vs analytic volume ${expectedVol}`);
  assert.ok(Math.abs(probe.mass() - expectedVol) < 1e-4, `${probe.mass()} vs ${expectedVol}`);
  await view.unmount();
});

test("r3f 24: glTF LINES / LINE_STRIP / single-triangle / POINTS mesh colliders mount Parry Segment, Polyline, Triangle, RoundTriangle, Voxels", async () => {
  const root = new THREE.Scene();
  const mk = (name, obj, x) => {
    const holder = new THREE.Object3D();
    holder.name = name;
    holder.position.set(x, 0, 0);
    obj.name = name + "Geo";
    holder.add(obj);
    root.add(holder);
  };
  const g = (arr) => new THREE.BufferGeometry().setAttribute("position", new THREE.Float32BufferAttribute(arr, 3));
  const mat = new THREE.LineBasicMaterial();
  mk("Seg", new THREE.LineSegments(g([0, 0, 0, 1, 0, 0]), mat), 0);
  mk("Poly", new THREE.Line(g([0, 0, 0, 1, 0, 0, 1, 1, 0, 2, 1, 0]), mat), 3);
  mk("Tri", new THREE.Mesh(g([0, 0, 0, 1, 0, 0, 0, 0, 1]), new THREE.MeshBasicMaterial()), 6);
  mk("RTri", new THREE.Mesh(g([0, 0, 0, 1, 0, 0, 0, 0, 1]), new THREE.MeshBasicMaterial()), 9);
  mk("Vox", new THREE.Points(g([0, 0, 0, 0.5, 0, 0, 0, 0.5, 0]), new THREE.PointsMaterial()), 12);
  const glb = await exportKhrGlb(root, [
    { nodeName: "Seg", collider: { meshNodeName: "SegGeo", convexHull: false } },
    { nodeName: "Poly", collider: { meshNodeName: "PolyGeo", convexHull: false } },
    { nodeName: "Tri", collider: { meshNodeName: "TriGeo", convexHull: false } },
    { nodeName: "RTri", collider: { meshNodeName: "RTriGeo", convexHull: false, borderRadius: 0.05 } },
    { nodeName: "Vox", collider: { meshNodeName: "VoxGeo", convexHull: false, voxelSize: 0.5 } },
  ]);
  let worldRef;
  function GrabWorld() {
    worldRef = useRapier().world;
    return null;
  }
  let resolve;
  const ready = new Promise((r) => (resolve = r));
  const view = await mount(
    physics([createElement(Stepper), createElement(GrabWorld), createElement(r3fPkg.KhrGlb, { src: toDataUri(glb), onAsset: (v) => resolve(v) })], { gravity: [0, 0, 0] }),
  );
  await ready;
  await view.advance(1);
  const ST = RAPIER.ShapeType;
  const byName = new Map();
  worldRef.forEachCollider((c) => {
    const p = c.translation();
    byName.set(Math.round(p.x / 3), c);
  });
  const got = [0, 1, 2, 3, 4].map((k) => byName.get(k));
  const names = ["Seg", "Poly", "Tri", "RTri", "Vox"];
  got.forEach((c, k) => console.log(`${names[k]}: ${c ? ST[c.shape.type] : "MISSING"}${c?.shape.borderRadius ? ` borderRadius=${c.shape.borderRadius}` : ""}`));
  assert.equal(got[0]?.shape.type, ST.Segment);
  assert.equal(got[1]?.shape.type, ST.Polyline);
  assert.equal(got[2]?.shape.type, ST.Triangle);
  assert.equal(got[3]?.shape.type, ST.RoundTriangle);
  assert.ok(Math.abs(got[3].shape.borderRadius - 0.05) < 1e-7);
  assert.equal(got[4]?.shape.type, ST.Voxels);
  // Segment endpoints in the collider frame and a downward ray hitting the polyline's raised run.
  const sa = got[0].shape.a, sb = got[0].shape.b;
  console.log(`segment a=${JSON.stringify(sa)} b=${JSON.stringify(sb)}`);
  assert.deepEqual([sa.x, sb.x], [0, 1]);
  const hit = worldRef.castRay(new RAPIER.Ray({ x: 12, y: 2, z: 0 }, { x: 0, y: -1, z: 0 }), 5, true);
  console.log(`ray onto voxels: toi=${hit?.timeOfImpact}`);
  // A 0.5-wide voxel centered at y=0.5 ends at 0.75. The ray starts at y=2.
  assert.ok(hit && Math.abs(hit.timeOfImpact - 1.25) < 1e-5, `voxel center y=0.5 -> toi 1.25, got ${hit?.timeOfImpact}`);
  await view.unmount();
});

test("r3f 24b: LINE_LOOP closes the final edge and LINE_STRIP leaves the same edge open", async () => {
  for (const loop of [true, false]) {
    const root = new THREE.Scene();
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute([0,0,0, 1,0,0, 1,1,0, 0,1,0], 3));
    const line = loop ? new THREE.LineLoop(g) : new THREE.Line(g);
    line.name = loop ? "Loop" : "Strip";
    root.add(line);
    const { view, asset } = await mountGlb(await exportKhrGlb(root, [{
      node: line, collider: { meshNode: line, convexHull: false },
    }]));
    try {
      await view.advance(1);
      const col = asset.bodies[0].ref.current.collider(0);
      const expected = loop ? [0,1, 1,2, 2,3, 3,0] : [0,1, 1,2, 2,3];
      assert.deepEqual(Array.from(col.shape.indices), expected);
      // Enter the square at X=0 and exit at X=1. Only the loop has the left edge.
      const ray = new RAPIER.Ray({ x: -1, y: 0.5, z: 0 }, { x: 1, y: 0, z: 0 });
      // The native TOI-only path misses zero-thickness polyline bounds for parallel rays.
      const hit = col.castRayAndGetNormal(ray, 3, true)?.timeOfImpact;
      // An oblique ray crosses only the closing edge. Exercise the TOI-only path too.
      const diagonal = new RAPIER.Ray({ x: -1, y: 0.5, z: 1 }, { x: 1, y: 0, z: -1 });
      const toi = col.castRay(diagonal, 3, true);
      assert.ok(loop ? Math.abs(toi - 1) < 1e-5 : toi === -1, line.name + " oblique TOI " + toi);
      console.log(line.name, "ray TOI", hit);
      assert.ok(Math.abs(hit - (loop ? 1 : 2)) < 1e-5, line.name + " ray TOI " + hit);
    } finally {
      await view.unmount();
    }
  }
});

test("r3f 24c: POINTS are voxel centers at unit, non-dyadic and anisotropic scales", async () => {
  const results = [];
  for (const [sx, sy, sz] of [[1, 1, 1], [0.3, 0.3, 0.3], [0.6, 0.3, 0.8]]) {
    const root = new THREE.Scene();
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute([0,0,0, 0,0.5,0, 1,1.5,0], 3));
    const points = new THREE.Points(g);
    points.name = "Voxels";
    points.scale.set(sx, sy, sz);
    root.add(points);
    const { view, asset } = await mountGlb(await exportKhrGlb(root, [{
      node: points, collider: { meshNode: points, convexHull: false, voxelSize: 0.5 },
    }]));
    try {
      await view.advance(1);
      const col = asset.bodies[0].ref.current.collider(0);
      for (const [x, y] of [[0, 0.5], [1, 1.5]]) {
        const from = { x: (x + 0.1) * sx, y: 3, z: 0.1 * sz };
        const t = col.castRay(new RAPIER.Ray(from, { x: 0, y: -1, z: 0 }), 4, true);
        const expected = (y + 0.25) * sy;
        results.push({ sy, y, expected, actual: from.y - t });
      }
    } finally {
      await view.unmount();
    }
  }
  for (const r of results) console.log("voxel", JSON.stringify(r));
  for (const r of results) assert.ok(Math.abs(r.expected - r.actual) < 1e-5, JSON.stringify(r));
});

test("r3f 25: extras.khr3.compound mounts a Parry Compound of per-primitive hulls; extras.khr3.heightfield mounts a Parry HeightField from a grid mesh", async () => {
  const root = new THREE.Scene();
  const comp = new THREE.Object3D();
  comp.name = "Comp";
  // One glTF mesh with two primitives (a multi-material geometry exports one primitive per group).
  const ga = new THREE.BoxGeometry(1, 1, 1).translate(-1, 0, 0).toNonIndexed();
  const gb = new THREE.BoxGeometry(1, 2, 1).translate(1, 0, 0).toNonIndexed();
  const merged = new THREE.BufferGeometry();
  merged.setAttribute("position", new THREE.Float32BufferAttribute([...ga.attributes.position.array, ...gb.attributes.position.array], 3));
  merged.addGroup(0, ga.attributes.position.count, 0);
  merged.addGroup(ga.attributes.position.count, gb.attributes.position.count, 1);
  const partsGroup = new THREE.Mesh(merged, [new THREE.MeshBasicMaterial(), new THREE.MeshBasicMaterial({ color: 0xff0000 })]);
  partsGroup.name = "CompGeo";
  comp.add(partsGroup);
  root.add(comp);

  const terrain = new THREE.Object3D();
  terrain.name = "Terrain";
  terrain.position.set(10, 0, 0);
  const grid = new THREE.PlaneGeometry(4, 2, 4, 2); // 5 x 3 vertices
  grid.rotateX(-Math.PI / 2);
  const pos = grid.attributes.position;
  for (let i = 0; i < pos.count; i++) pos.setY(i, 0.25 * pos.getX(i) + 0.5 * pos.getZ(i) * pos.getZ(i)); // y = x/4 + z^2/2
  const tMesh = new THREE.Mesh(grid, new THREE.MeshBasicMaterial());
  tMesh.name = "TerrainGeo";
  terrain.add(tMesh);
  root.add(terrain);

  const glb = await exportKhrGlb(root, [
    { nodeName: "Comp", motion: { gravityFactor: 0 }, collider: { meshNodeName: "CompGeo", convexHull: true, compound: true } },
    { nodeName: "Terrain", collider: { meshNodeName: "TerrainGeo", convexHull: false, heightfield: true } },
  ]);
  let worldRef;
  function GrabWorld() {
    worldRef = useRapier().world;
    return null;
  }
  let asset;
  let resolve;
  const ready = new Promise((r) => (resolve = r));
  const view = await mount(
    physics([createElement(Stepper), createElement(GrabWorld), createElement(r3fPkg.KhrGlb, { src: toDataUri(glb), onAsset: (v) => { asset = v; resolve(v); } })], { gravity: [0, 0, 0] }),
  );
  await ready;
  await view.advance(1);
  const ST = RAPIER.ShapeType;
  const compBody = asset.bodies.find((x) => x.object.name === "Comp").ref.current;
  const cc = compBody.collider(0);
  console.log(`Comp: ${ST[cc.shape.type]} parts=${cc.shape.shapes?.length} [${cc.shape.shapes?.map((p) => ST[p.type]).join(", ")}] numColliders=${compBody.numColliders()} mass=${compBody.mass()} localCom=${JSON.stringify(compBody.localCom())}`);
  assert.equal(compBody.numColliders(), 1);
  assert.equal(cc.shape.type, ST.Compound);
  assert.equal(cc.shape.shapes.length, 2);
  assert.ok(Math.abs(compBody.mass() - 3) < 1e-4, `density-1 mass of 1 + 2 m^3 hulls: ${compBody.mass()}`);
  assert.ok(Math.abs(compBody.localCom().x - (-1 * 1 + 1 * 2) / 3) < 1e-5, `CoM x ${compBody.localCom().x}`);

  let hfCol;
  worldRef.forEachCollider((c) => {
    if (c.shape.type === ST.HeightField) hfCol = c;
  });
  assert.ok(hfCol, "HeightField collider mounted");
  const hs = hfCol.shape;
  console.log(`Terrain: ${ST[hs.type]} nrows=${hs.nrows} ncols=${hs.ncols} scale=${JSON.stringify(hs.scale)} at ${JSON.stringify(hfCol.translation())}`);
  assert.equal(hs.nrows, 2);
  assert.equal(hs.ncols, 4);
  const probes = [];
  for (const [x, z] of [[-2, -1], [1, 0], [2, 1], [0, -1], [-1, 1]]) {
    const hit = worldRef.castRay(new RAPIER.Ray({ x: 10 + x, y: 5, z }, { x: 0, y: -1, z: 0 }), 10, true);
    const y = 5 - (hit?.timeOfImpact ?? NaN);
    const expected = 0.25 * x + 0.5 * z * z;
    probes.push(`(${x},${z}) y=${y.toFixed(6)} expected ${expected}`);
    assert.ok(Math.abs(y - expected) < 1e-5, `height at (${x},${z}): ${y} vs ${expected}`);
  }
  console.log(`Terrain ray probes: ${probes.join("; ")}`);
  await view.unmount();
});

test("r3f 26: a rotated principal lock survives GLB, uniform scaling and reflection without freezing free axes", async () => {
  for (const [degrees, size, sign] of [[0, 1, 1], [45, 1, 1], [90, 1, 1], [45, 2, 1], [45, 2, -1]]) {
    const a = degrees * Math.PI / 180;
    const { view, body } = await mountScaledInertia([sign * size, size, size], {
      mass: 1, inertiaDiagonal: [0, 2, 4], inertiaOrientation: [0, 0, Math.sin(a / 2), Math.cos(a / 2)],
    });
    try {
      const axis = { x: sign * Math.cos(a), y: Math.sin(a), z: 0 };
      body.applyTorqueImpulse(axis, true);
      await view.advance(1);
      const w = body.angvel();
      assert.ok(Math.hypot(w.x, w.y, w.z) < 1e-5, `lock at ${degrees}°, scale ${sign * size}: ${JSON.stringify(w)}`);
      body.applyTorqueImpulse({ x: 0, y: 0, z: 1 }, true);
      assert.ok(Math.abs(body.angvel().z - 1 / (4 * size ** 2)) < 1e-5, "free z response follows inverse squared size");
    } finally {
      await view.unmount();
    }
  }
});

test("r3f 27: indexed CAD meshes reach native convexMesh, roundConvexMesh and convexDecomposition before the first step", async () => {
  const { createKhrAsset } = await import("../../cad/dist/index.js");
  const vertices = new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1]);
  const indices = new Uint32Array([0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]);
  const b = createKhrAsset("Indexed", { rapier: RAPIER });
  const names = ["Mesh", "RoundMesh", "Decomposed"];
  for (const [i, name] of names.entries()) {
    const type = i === 2 ? "convexDecomposition" : "convexMesh";
    const shape = { type, vertices, indices, ...(i === 1 ? { borderRadius: 0.05 } : {}) };
    b.addBody(name, { position: [i * 3, 0, 0], motion: "dynamic", density: 3, colliders: [{ shape }] });
  }
  const glb = await b.toGlb();
  const { view, asset } = await mountGlb(glb);
  try {
    for (const [i, name] of names.entries()) {
      const entry = asset.bodies.find(x => x.object.name === name);
      const geo = entry.colliders[0].data.geometry;
      assert.equal(geo.extras.khr3.meshMode, i === 2 ? "convexDecomposition" : "convexMesh");
      const body = entry.ref.current;
      assert.equal(body.numColliders(), 1);
      const col = body.collider(0);
      assert.ok(Math.abs(body.mass() - entry.motion.mass) < 1e-5);
      assert.ok(Math.abs(col.density() - 3) < 1e-5);
      if (i === 2) {
        assert.equal(col.shape.type, RAPIER.ShapeType.Compound);
        assert.ok(col.shape.shapes.length > 0);
      } else {
        assert.equal(col.shape.type, i === 1 ? RAPIER.ShapeType.RoundConvexPolyhedron : RAPIER.ShapeType.ConvexPolyhedron);
        assert.deepEqual(col.shape.indices, indices);
        assert.deepEqual(col.shape.vertices, vertices);
        if (i === 1) assert.ok(Math.abs(col.shape.borderRadius - 0.05) < 1e-7);
        else assert.ok(Math.abs(body.mass() - 0.5) < 1e-5);
      }
    }
    // Rapier propagates each body's initial world transform to its children on the first step.
    await view.advance(1);
    for (const [i, name] of names.entries()) {
      const body = asset.bodies.find(x => x.object.name === name).ref.current;
      assert.equal(body.numColliders(), 1);
      const ray = new RAPIER.Ray({ x: i * 3 + 0.1, y: 2, z: 0.1 }, { x: 0, y: -1, z: 0 });
      const hit = body.collider(0).castRay(ray, 3, true);
      const expected = i === 1 ? 1.2 - Math.sqrt(3) * 0.05 : 1.2;
      assert.ok(Math.abs(hit - expected) < 1e-5, `${name} ray hit at ${hit}, expected ${expected}`);
    }
  } finally {
    await view.unmount();
  }
});

test("r3f 28: density-derived rounded CAD mass survives GLB and matches the live collider", async () => {
  const { createKhrAsset } = await import("../../cad/dist/index.js");
  for (const [borderRadius, expected] of [[0, 2], [0.1, 1.9670029878616333]]) {
    const b = createKhrAsset("MassCheck", { rapier: RAPIER });
    const shape = { type: "box", size: [2, 1, 1], borderRadius };
    b.addBody("Core", { motion: "dynamic", density: 1, parts: [{ shape }] });
    const compiled = b.compile().bodies[0].motion.mass;
    assert.ok(Math.abs(compiled - expected) < 1e-5);
    const { view, asset } = await mountGlb(await b.toGlb());
    try {
      const body = asset.bodies[0].ref.current;
      assert.ok(Math.abs(body.mass() - expected) < 1e-5);
      assert.ok(Math.abs(body.collider(0).density() - 1) < 1e-6);
      assert.equal(body.collider(0).shape.type, borderRadius ? RAPIER.ShapeType.RoundCuboid : RAPIER.ShapeType.Cuboid);
    } finally {
      await view.unmount();
    }
  }
});

test("r3f 29: anisotropic rounding produces a diagnostic without mounting an approximation", async (t) => {
  const root = new THREE.Scene();
  const node = new THREE.Object3D();
  node.name = "Distorted";
  node.scale.set(1, 2, 1);
  root.add(node);
  const glb = await exportKhrGlb(root, [{
    node, motion: { mass: 1 }, collider: { shape: { type: "box", size: [2, 1, 1], borderRadius: 0.1 } },
  }]);
  const warn = t.mock.method(console, "warn", () => {});
  const { view, asset } = await mountGlb(glb);
  try {
    assert.equal(asset.bodies[0].ref.current.numColliders(), 0);
    assert.ok(warn.mock.calls.some(c => c.arguments.join(" ").includes("borderRadius requires uniform absolute scale")));
  } finally {
    await view.unmount();
  }
});

test("r3f 30: a decomposed mesh emits a live collision event and supports a falling ball", async () => {
  const { createKhrAsset } = await import("../../cad/dist/index.js");
  const b = createKhrAsset("Contact", { rapier: RAPIER });
  const vertices = new Float32Array([
    -1, -1, -1,  1, -1, -1,  1, 0, -1, -1, 0, -1,
    -1, -1,  1,  1, -1,  1,  1, 0,  1, -1, 0,  1,
  ]);
  const indices = new Uint32Array([
    0,2,1, 0,3,2, 4,5,6, 4,6,7, 0,1,5, 0,5,4,
    3,7,6, 3,6,2, 0,4,7, 0,7,3, 1,2,6, 1,6,5,
  ]);
  b.addBody("Floor", { motion: "fixed", colliders: [{ shape: { type: "convexDecomposition", vertices, indices } }] });
  b.addBody("Ball", { motion: "dynamic", position: [0, 1, 0], parts: [{ shape: { type: "sphere", radius: 0.2 } }] });
  const contacts = [];
  const asset = await parseKhrGlb(await b.toGlb());
  let live;
  const view = await mount(physics([createElement(Stepper), createElement(r3fPkg.KhrScene, {
    asset, onAsset: a => { live = a; }, onCollisionEnter: e => contacts.push(e.target.collider.shape.type),
  })]));
  try {
    await view.advance(120);
    assert.ok(contacts.includes(RAPIER.ShapeType.Compound), "compound collision callback");
    const y = live.bodies.find(x => x.object.name === "Ball").ref.current.translation().y;
    assert.ok(Math.abs(y - 0.2) < 0.01, `ball resting at ${y}`);
  } finally {
    await view.unmount();
  }
});

test("bundle assembly mounts a live editable hinge and restores the source graph on release", async () => {
  const { KhrAssembly } = await import("@khr3/r3f/assembly");
  const { compileKhrBundle, disposeKhrBundle } = await import("@khr3/core/bundle");
  const root = new THREE.Group(), base = new THREE.Group(), leaf = new THREE.Group();
  base.name = "base";
  leaf.name = "leaf";
  leaf.position.set(1,2,0);
  root.add(base,leaf);
  const collider = {shape:{type:"box",size:[0.1,1,0.6]}};
  const bundle = compileKhrBundle(root,[
    {node:base, motion:{isKinematic:true},collider},
    {node:leaf, motion:{mass:2},collider,joint:{
      connectedNode:base,kind:"revolute",axis:[0,1,0],limits:[-1,1],
    }},
  ]);
  const part = bundle.bodies.find(b=>b.nodeName === "leaf");
  part.colliders[0].density = 800;
  part.centerOfMass = [0, 0.1, 0];
  part.inertiaDiagonal = [0.12,0.09,0.14];
  const ref = createRef();
  const scene = await mount(physics([createElement(Stepper),createElement(KhrAssembly,{bundle,ref})]));
  try {
    await scene.advance(2);
    const body = ref.current.getBody("leaf");
    assert.ok(Math.abs(body.mass()-2)<1e-5);
    assert.ok(Math.abs(body.localCom().y-0.1)<1e-5);
    assert.ok(Math.abs(body.principalInertia().y-0.09)<1e-5);
    body.applyTorqueImpulse({x:0,y:0.1,z:0},true);
    await scene.advance(36);
    assert.ok(Math.abs(body.rotation().y)>0.03);
    assert.ok(Math.abs(body.translation().y-2)<1e-4);
  } finally {
    await scene.unmount();
    assert.equal(leaf.parent,root);
    disposeKhrBundle(bundle);
  }
});

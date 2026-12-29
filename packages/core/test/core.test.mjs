import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  bakeKhrClearance,
  compileKhrScene,
  createHeadlessTexturePlugin,
  disposeSceneResources,
  ensureHeadlessFileReader,
  exportKhrGlb,
  extractColliderBuffers,
  hideColliderOnly,
  loadKhrGlb,
  parseGlbJson,
  readScene,
  validateGlbHeader,
  validateKhrGlb,
} from "../dist/index.js";

ensureHeadlessFileReader();

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const fixturesDir = path.join(__dirname, "fixtures");

const OFFICIAL_FIXTURES = [
  "ShapeTypes.glb",
  "JointTypes.glb",
  "Triggers.glb",
  "Filtering.glb",
  "Materials_Friction.glb",
  "MotionProperties.glb",
];

async function parseGltfHeadless(bytes) {
  const loader = new GLTFLoader();
  loader.register(createHeadlessTexturePlugin());
  const ab = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
  return loader.parseAsync(ab, "");
}

test("core 1: zero React or Rapier imports anywhere in @khr3/core", () => {
  const pkg = JSON.parse(fs.readFileSync(path.join(__dirname, "../package.json"), "utf8"));
  assert.equal(pkg.dependencies, undefined);
  assert.deepEqual(Object.keys(pkg.peerDependencies ?? {}), ["three"]);
  const distDir = path.join(__dirname, "../dist");
  for (const file of fs.readdirSync(distDir)) {
    if (!file.endsWith(".js")) continue;
    const code = fs.readFileSync(path.join(distDir, file), "utf8");
    assert.ok(!code.includes('"@react-three/'), `${file} must not import @react-three/*`);
    assert.ok(!code.includes('"react"'), `${file} must not import react`);
    assert.ok(!code.includes("rapier"), `${file} must not reference rapier`);
  }
});

test("core 2: official Khronos glTF_Physics GLB fixtures validate and parse cleanly via loadKhrGlb and readScene", async () => {
  for (const name of OFFICIAL_FIXTURES) {
    const bytes = fs.readFileSync(path.join(fixturesDir, name));
    const report = validateKhrGlb(bytes);
    assert.equal(report.valid, true, `${name} validation issues: ${report.issues.join("; ")}`);

    const asset = await loadKhrGlb(bytes);
    assert.ok(asset.bodies.length > 0, `${name} has rigid bodies`);
    for (const body of asset.bodies) {
      for (const col of body.colliders) {
        const buf = extractColliderBuffers(col, asset);
        assert.notEqual(typeof buf, "string", `${name} collider ${col.name} extraction error: ${buf}`);
      }
    }
  }
});

test("core 3: exportKhrGlb preserves scene/node userData and spec extras end-to-end through loadKhrGlb and readScene", async () => {
  const scene = new THREE.Scene();
  scene.userData = { biome: "archipelago", seed: 42 };

  const base = new THREE.Mesh(new THREE.BoxGeometry(2, 0.2, 2));
  base.name = "Base";
  base.userData = { surfaceTag: "asphalt" };
  scene.add(base);

  const arm = new THREE.Mesh(new THREE.BoxGeometry(1, 0.2, 0.2));
  arm.name = "Arm";
  arm.position.set(0.5, 0.5, 0);
  arm.userData = { ecctrl: { radius: 0.33, springK: 24000 }, sockets: ["door_l"] };

  const childSocket = new THREE.Object3D();
  childSocket.name = "wheel_fl";
  childSocket.userData = { ecctrl: { steer: true, drive: true, travel: 0.22 } };
  arm.add(childSocket);
  scene.add(arm);

  const glb = await exportKhrGlb(
    scene,
    [
      {
        nodeName: "Base",
        motion: { isKinematic: true },
        collider: { shape: { type: "box", size: [2, 0.2, 2] }, friction: 0.8 },
      },
      {
        nodeName: "Arm",
        motion: { mass: 5 },
        collider: { shape: { type: "box", size: [1, 0.2, 0.2] }, friction: 0.5 },
        extras: { customSpecExtra: "preserved" },
        joint: {
          kind: "revolute",
          connectedNodeName: "Base",
          axis: [0, 0, 1],
          limits: [-Math.PI / 4, Math.PI / 4],
          drives: [{ mode: "acceleration", type: "angular", axis: 2, velocityTarget: 1.5, damping: 2 }],
        },
      },
    ],
    { customSceneExtra: "world-ok" },
  );

  const valid = validateKhrGlb(glb);
  assert.equal(valid.valid, true, valid.issues.join("; "));
  const reloaded = await loadKhrGlb(new Uint8Array(glb));
  assert.equal(reloaded.bodies.length, 2);
  assert.equal(reloaded.joints.length, 1);
  assert.equal(reloaded.scene.userData.biome, "archipelago");
  assert.equal(reloaded.scene.userData.customSceneExtra, "world-ok");

  const armBody = reloaded.bodies.find((b) => b.object.name === "Arm");
  assert.equal(armBody.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(armBody.object.userData.ecctrl, { radius: 0.33, springK: 24000 });
  assert.deepEqual(armBody.object.getObjectByName("wheel_fl")?.userData.ecctrl, {
    steer: true,
    drive: true,
    travel: 0.22,
  });

  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "roundtrip.glb");
  assert.equal(parsed.scene.userData.biome, "archipelago");
  assert.equal(parsed.scene.userData.customSceneExtra, "world-ok");
  const parsedArm = parsed.bodies.find((b) => b.object.name === "Arm");
  assert.equal(parsedArm.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(parsedArm.object.getObjectByName("wheel_fl")?.userData.ecctrl, {
    steer: true,
    drive: true,
    travel: 0.22,
  });
});

test("core 5: Kolmo pickup.glb preserves all 9 bodies, 8 hinge joints, scene tune/ikSockets extras, and 4 wheel ecctrl userData structs", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "pickup.glb"));
  const report = validateKhrGlb(bytes);
  assert.equal(report.valid, true, report.issues.join("; "));

  const loaded = await loadKhrGlb(bytes);
  assert.equal(loaded.bodies.length, 9);
  assert.equal(loaded.joints.length, 8);
  assert.ok(loaded.scene.userData.tune, "scene.userData.tune preserved");
  assert.ok(loaded.scene.userData.ikSockets, "scene.userData.ikSockets preserved");
  assert.ok(loaded.scene.userData.ikSocketPoses, "scene.userData.ikSocketPoses preserved");

  const chassis = loaded.bodies.find((b) => b.object.name === "Chassis");
  assert.ok(chassis);
  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj =
      loaded.scene.getObjectByName(wheelName) ??
      loaded.bodies.map((b) => b.object.getObjectByName(wheelName)).find(Boolean);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in loadKhrGlb`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
    assert.ok(wheelObj.userData.ecctrl.radius > 0 && wheelObj.userData.ecctrl.travel > 0);
  }
});

test("core 7: parseGlbJson accepts non-zero byteOffset Buffer slices and extractColliderBuffers preserves outward winding under mirrored negative scale", async () => {
  const raw = fs.readFileSync(path.join(fixturesDir, "JointTypes.glb"));
  const padded = new Uint8Array(raw.byteLength + 24);
  padded.set(raw, 12);
  const slice = padded.subarray(12, 12 + raw.byteLength);
  assert.ok(validateGlbHeader(slice) > 0);
  const doc = parseGlbJson(slice);
  assert.equal(doc.asset?.version, "2.0");
  const dvSlice = new DataView(padded.buffer, 12, raw.byteLength);
  assert.equal(validateKhrGlb(dvSlice).valid, true);
  const loadedSlice = await loadKhrGlb(dvSlice);
  assert.ok(loadedSlice.bodies.length > 0);

  // Build a mirrored (-1, 1, 1) mesh node with a trimesh collider and verify outward normal does not flip inside-out
  const scene = new THREE.Scene();
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 2));
  mesh.name = "MirroredDoor";
  scene.add(mesh);
  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "MirroredDoor",
      motion: { mass: 10 },
      collider: { meshNodeName: "MirroredDoor", convexHull: false },
    },
  ]);
  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "mirrored.glb");
  const col = parsed.bodies.find((b) => b.object.name === "MirroredDoor")?.colliders[0];
  assert.ok(col);
  col.scale.set(-1, 1, 1);
  const buf = extractColliderBuffers(col, parsed);
  assert.ok(buf && typeof buf !== "string");

  // Every face normal (v1 - v0) x (v2 - v0) of the centered box must point outward (dot(centroid, normal) > 0)
  const { points, indices } = buf;
  for (let i = 0; i < indices.length; i += 3) {
    const i0 = indices[i] * 3, i1 = indices[i + 1] * 3, i2 = indices[i + 2] * 3;
    const ax = points[i0], ay = points[i0 + 1], az = points[i0 + 2];
    const bx = points[i1], by = points[i1 + 1], bz = points[i1 + 2];
    const cx = points[i2], cy = points[i2 + 1], cz = points[i2 + 2];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const mx = (ax + bx + cx) / 3, my = (ay + by + cy) / 3, mz = (az + bz + cz) / 3;
    assert.ok(mx * nx + my * ny + mz * nz > 0, `Triangle ${i / 3} inverted under mirrored negative scale`);
  }
});

test("core 8: bakeKhrClearance extracts resting solid and swept clearance envelopes directly from a KHR_physics_rigid_bodies GLB", async () => {
  // Base body: y in [0, 1.36] (center y = 0.68, height = 1.36)
  // Hinged top lid: y in [1.36, 1.44] (resting closed height = 1.44 m), hinged at back-bottom (y = 1.36, z = -dz/2).
  // With dz = sqrt(0.24^2 - 0.08^2) ≈ 0.226274 m, radial corner distance R = 0.24 m => max swept top Y = 1.36 + 0.24 = 1.60 m.
  const scene = new THREE.Scene();
  const base = new THREE.Group();
  base.name = "CabinetBase";
  base.position.set(0, 0.68, 0);
  scene.add(base);

  const lid = new THREE.Group();
  lid.name = "HingedTop";
  lid.position.set(0, 1.40, 0);
  scene.add(lid);

  const dz = Math.sqrt(0.24 * 0.24 - 0.08 * 0.08);
  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "CabinetBase",
      collider: { shape: { type: "box", size: [0.60, 1.36, 0.50] } },
    },
    {
      nodeName: "HingedTop",
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.60, 0.08, dz] } },
      joint: {
        connectedNodeName: "CabinetBase",
        kind: "revolute",
        axis: [-1, 0, 0],
        frame: { translation: [0, -0.04, -dz * 0.5] },
        limits: [0, 1.35],
      },
    },
  ]);

  const bundle = await loadKhrGlb(glb);
  const baked = bakeKhrClearance(bundle);
  assert.equal(baked.solid.length, 2);
  assert.ok(baked.clearance.length >= 4);

  const maxBoxTopY = (boxes) => {
    let maxY = -Infinity;
    for (const b of boxes) {
      const q = b.rotation ? new THREE.Quaternion(...b.rotation) : new THREE.Quaternion();
      const ax0 = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
      const ax1 = new THREE.Vector3(0, 1, 0).applyQuaternion(q);
      const ax2 = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const ry = 0.5 * (b.size[0] * Math.abs(ax0.y) + b.size[1] * Math.abs(ax1.y) + b.size[2] * Math.abs(ax2.y));
      maxY = Math.max(maxY, b.center[1] + ry);
    }
    return maxY;
  };

  const restingTop = maxBoxTopY(baked.solid);
  const sweptTop = maxBoxTopY(baked.clearance);
  assert.ok(Math.abs(restingTop - 1.44) < 1e-4, `Expected 1.44 m resting height, got ${restingTop}`);
  assert.ok(sweptTop >= 1.599 && sweptTop <= 1.608, `Expected ~1.60 m swept height, got ${sweptTop}`);
});

test("core 9: bakeKhrClearance guards unbounded limits, avoids s^2 double-scaling, and guarantees zero-gap revolute & prismatic sweeps", async () => {
  const pointInClearanceBox = (pt, box) => {
    const q = box.rotation ? new THREE.Quaternion(...box.rotation) : new THREE.Quaternion();
    const rel = pt.clone().sub(new THREE.Vector3(...box.center)).applyQuaternion(q.clone().invert());
    return (
      Math.abs(rel.x) <= box.size[0] * 0.5 + 1e-5 &&
      Math.abs(rel.y) <= box.size[1] * 0.5 + 1e-5 &&
      Math.abs(rel.z) <= box.size[2] * 0.5 + 1e-5
    );
  };

  // 1. Uniformly scaled node (scale = 2) must scale size once (2x), never double-scale (4x)
  const scaledScene = new THREE.Scene();
  const scaledNode = new THREE.Group();
  scaledNode.name = "ScaledBlock";
  scaledNode.scale.set(2, 2, 2);
  scaledScene.add(scaledNode);
  const scaledGlb = await exportKhrGlb(scaledScene, [
    { nodeName: "ScaledBlock", collider: { shape: { type: "box", size: [0.5, 0.5, 0.5] } } },
  ]);
  const scaledBundle = await loadKhrGlb(scaledGlb);
  const scaledBaked = bakeKhrClearance(scaledBundle);
  assert.equal(scaledBaked.solid.length, 1);
  assert.ok(Math.abs(scaledBaked.solid[0].size[0] - 1.0) < 1e-4, `Expected 1.0 m (2x), got ${scaledBaked.solid[0].size[0]}`);

  // 2. Thin 0.04 m x 1.0 m hinged door leaf: every point on the swept arc [0, pi/2] lies inside baked clearance (zero gaps!)
  const doorScene = new THREE.Scene();
  const frame = new THREE.Group();
  frame.name = "DoorFrame";
  doorScene.add(frame);
  const leaf = new THREE.Group();
  leaf.name = "ThinDoorLeaf";
  leaf.position.set(0.5, 1.0, 0);
  doorScene.add(leaf);
  const doorGlb = await exportKhrGlb(doorScene, [
    { nodeName: "DoorFrame", collider: { shape: { type: "box", size: [0.1, 2.0, 0.1] } } },
    {
      nodeName: "ThinDoorLeaf",
      motion: { mass: 5 },
      collider: { shape: { type: "box", size: [1.0, 2.0, 0.04] } },
      joint: {
        connectedNodeName: "DoorFrame",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [-0.5, 0, 0] },
        limits: [0, Math.PI / 2],
      },
    },
  ]);
  const doorBundle = await loadKhrGlb(doorGlb);
  const doorBaked = bakeKhrClearance(doorBundle, { maxAngleStepRad: Math.PI / 12 });
  for (let i = 0; i <= 40; i++) {
    const q = (Math.PI / 2) * (i / 40);
    // Outer edge tip at radius R = 1.0 m from hinge (0, 1, 0) rotated around +Y by q: (cos q, 1, -sin q)
    const tip = new THREE.Vector3(Math.cos(q), 1.0, -Math.sin(q));
    assert.ok(
      doorBaked.clearance.some((b) => pointInClearanceBox(tip, b)),
      `Swept gap detected at angle q = ${q.toFixed(3)} rad`,
    );
  }

  // 3. Thin 0.04 m prismatic drawer front sliding 0.60 m has ZERO gaps even with coarse 0.5 m slide steps
  const drawerScene = new THREE.Scene();
  const body = new THREE.Group();
  body.name = "Cabinet";
  drawerScene.add(body);
  const front = new THREE.Group();
  front.name = "DrawerFront";
  front.position.set(0, 0.5, 0);
  drawerScene.add(front);
  const drawerGlb = await exportKhrGlb(drawerScene, [
    { nodeName: "Cabinet", collider: { shape: { type: "box", size: [0.6, 0.8, 0.5] } } },
    {
      nodeName: "DrawerFront",
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.56, 0.20, 0.04] } },
      joint: {
        connectedNodeName: "Cabinet",
        kind: "prismatic",
        axis: [0, 0, 1],
        limits: [0, 0.60],
      },
    },
  ]);
  const drawerBundle = await loadKhrGlb(drawerGlb);
  const drawerBaked = bakeKhrClearance(drawerBundle, { maxSlideStepMeters: 0.5 });
  for (let i = 0; i <= 24; i++) {
    const z = 0.60 * (i / 24);
    const pt = new THREE.Vector3(0, 0.5, z);
    assert.ok(
      drawerBaked.clearance.some((b) => pointInClearanceBox(pt, b)),
      `Prismatic gap detected at z = ${z.toFixed(3)} m`,
    );
  }

  // 4. Unbounded / one-sided limit [0, Infinity] does not hang or throw
  const infBundle = {
    ...drawerBundle,
    joints: drawerBundle.joints.map((j) => ({ ...j, bounds: [0, Infinity] })),
  };
  const infBaked = bakeKhrClearance(infBundle);
  assert.equal(infBaked.solid.length, 2);
  assert.equal(infBaked.clearance.length, 0);

  // 5. Reversed joint authored on static base pointing to dynamic child is handled via tree-oriented body.joint
  const revScene = new THREE.Scene();
  const revBase = new THREE.Group();
  revBase.name = "RevBase";
  revScene.add(revBase);
  const revArm = new THREE.Group();
  revArm.name = "RevArm";
  revArm.position.set(0.5, 0, 0);
  revScene.add(revArm);
  // Author joint on RevBase (static) connected to RevArm (dynamic) -> orientTree flips it onto RevArm.joint!
  const revGlb = await exportKhrGlb(revScene, [
    {
      nodeName: "RevBase",
      collider: { shape: { type: "box", size: [0.1, 0.1, 0.1] } },
      joint: {
        connectedNodeName: "RevArm",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [0, 0, 0] },
        limits: [0, Math.PI / 2],
      },
    },
    {
      nodeName: "RevArm",
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [1.0, 0.1, 0.1] } },
    },
  ]);
  const revBundle = await loadKhrGlb(revGlb);
  const revBaked = bakeKhrClearance(revBundle);
  assert.ok(revBaked.clearance.length >= 6);
  // Swept arm must move from +X toward +Z (since joint axis on parent->child was reversed by orientTree)
  const sweptZ = revBaked.clearance.map((b) => Math.abs(b.center[2]));
  assert.ok(Math.max(...sweptZ) > 0.35, `Expected reversed joint arm to sweep into Z, got max |z| = ${Math.max(...sweptZ)}`);
});

test("core 10: exportKhrGlb and validateKhrGlb reject self-connected joints", async () => {
  const scene = new THREE.Scene();
  const body = new THREE.Object3D();
  body.name = "SelfBody";
  scene.add(body);
  await assert.rejects(
    () =>
      exportKhrGlb(scene, [
        {
          nodeName: "SelfBody",
          motion: { mass: 1 },
          collider: { shape: { type: "box", size: [1, 1, 1] } },
          joint: { connectedNodeName: "SelfBody", kind: "fixed" },
        },
      ]),
    /cannot connect to itself/,
  );
});

test("core 11: bakeKhrClearance preserves reversed parent->child sweep parity, extractColliderBuffers preserves shared buffers & trimesh winding, and antipodal [0, -1, 0] axis round-trips cleanly", async () => {
  // Asymmetric limits [0, pi/2] authored on static Base connected to dynamic Arm along +Y:
  // Reversing (anchor1<->anchor2, frame1<->frame2, axis -> -axis) keeps limits [0, pi/2] identical in sign
  // because R(-axis, +q) = R(+axis, -q), so sweeping +q in [0, pi/2] around -Y moves +X to (0, 0, +0.5) (+Z, not -Z).
  const revScene = new THREE.Scene();
  const revBase = new THREE.Group();
  revBase.name = "AsymBase";
  revScene.add(revBase);
  const revArm = new THREE.Group();
  revArm.name = "AsymArm";
  revArm.position.set(0.5, 0, 0);
  revScene.add(revArm);

  const glb = await exportKhrGlb(revScene, [
    {
      nodeName: "AsymBase",
      collider: { shape: { type: "box", size: [0.1, 0.1, 0.1] } },
      joint: {
        connectedNodeName: "AsymArm",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [0, 0, 0] },
        limits: [0, Math.PI / 2],
        drive: { mode: "acceleration", positionTarget: 0.5, velocityTarget: 1.2, stiffness: 50, damping: 5 },
      },
    },
    {
      nodeName: "AsymArm",
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [1.0, 0.1, 0.1] } },
    },
  ]);

  const bundle = await loadKhrGlb(glb);
  assert.equal(bundle.joints.length, 1);
  assert.deepEqual(bundle.joints[0].bounds, [0, Math.PI / 2]);
  const baked = bakeKhrClearance(bundle);
  assert.ok(Math.max(...baked.clearance.map((b) => b.center[2])) > 0.35, "sweeps into +Z");
  assert.ok(Math.min(...baked.clearance.map((b) => b.center[2])) > -0.1, "never sweeps backward into -Z");

  // Shared mesh referenced by two differently scaled nodes must not double-mutate vertices, and negative scale flips trimesh winding
  const sharedScene = new THREE.Scene();
  const sharedGeo = new THREE.BoxGeometry(1, 1, 1);
  const m1 = new THREE.Mesh(sharedGeo);
  m1.name = "SharedA";
  m1.scale.set(2, 2, 2);
  const m2 = new THREE.Mesh(sharedGeo);
  m2.name = "SharedB";
  m2.scale.set(-3, 3, 3);
  sharedScene.add(m1, m2);
  const sharedGlb = await exportKhrGlb(sharedScene, [
    { nodeName: "SharedA", motion: { mass: 1 }, collider: { meshNodeName: "SharedA", convexHull: false } },
    { nodeName: "SharedB", motion: { mass: 1 }, collider: { meshNodeName: "SharedB", convexHull: false } },
  ]);
  const sharedBundle = await loadKhrGlb(sharedGlb);
  const colA = sharedBundle.bodies.find((b) => b.object.name === "SharedA").colliders[0];
  const colB = sharedBundle.bodies.find((b) => b.object.name === "SharedB").colliders[0];
  const bufA = extractColliderBuffers(colA, sharedBundle);
  const bufB = extractColliderBuffers(colB, sharedBundle);
  assert.ok(bufA && typeof bufA !== "string");
  assert.ok(bufB && typeof bufB !== "string");
  const maxAbsA = Math.max(...bufA.points.map(Math.abs));
  const maxAbsB = Math.max(...bufB.points.map(Math.abs));
  assert.ok(Math.abs(maxAbsA - 1.0) < 1e-5, `SharedA scaled once to half-extent 1.0, got ${maxAbsA}`);
  assert.ok(Math.abs(maxAbsB - 1.5) < 1e-5, `SharedB scaled once to half-extent 1.5, got ${maxAbsB}`);
  const pts = bufB.points;
  const idx = bufB.indices;
  for (let i = 0; i < idx.length; i += 3) {
    const i0 = idx[i] * 3, i1 = idx[i + 1] * 3, i2 = idx[i + 2] * 3;
    const ax = pts[i0], ay = pts[i0 + 1], az = pts[i0 + 2];
    const ux = pts[i1] - ax, uy = pts[i1 + 1] - ay, uz = pts[i1 + 2] - az;
    const vx = pts[i2] - ax, vy = pts[i2 + 1] - ay, vz = pts[i2 + 2] - az;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const mx = (ax + pts[i1] + pts[i2]) / 3, my = (ay + pts[i1 + 1] + pts[i2 + 1]) / 3, mz = (az + pts[i1 + 2] + pts[i2 + 2]) / 3;
    assert.ok(mx * nx + my * ny + mz * nz > 0, `Mirrored trimesh triangle ${i / 3} inverted in loadKhrGlb`);
  }

  // Verify antipodal [0, -1, 0] joint axis round-trips cleanly
  const mat = new THREE.MeshStandardMaterial({ color: 0x2878c8 });
  const antipodalScene = new THREE.Scene();
  const frame = new THREE.Group();
  frame.name = "Frame";
  const sash = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.04), mat);
  sash.name = "Sash";
  antipodalScene.add(frame, sash);
  const antipodalGlb = await exportKhrGlb(antipodalScene, [
    { nodeName: "Frame", collider: { shape: { type: "box", size: [0.6, 1.0, 0.1] } } },
    {
      nodeName: "Sash",
      motion: { mass: 3 },
      collider: { shape: { type: "box", size: [0.5, 0.5, 0.04] } },
      joint: {
        connectedNodeName: "Frame",
        kind: "prismatic",
        axis: [0, -1, 0],
        limits: [0, 0.35],
        drive: { mode: "acceleration", positionTarget: 0.2, stiffness: 80, damping: 10 },
      },
    },
  ]);
  assert.equal(validateKhrGlb(antipodalGlb).valid, true);
  const antipodalBundle = await loadKhrGlb(antipodalGlb);
  assert.equal(antipodalBundle.joints.length, 1);
  const sashJoint = antipodalBundle.joints[0];
  const worldAxis = new THREE.Vector3().setComponent(sashJoint.axis % 3, 1).applyQuaternion(sashJoint.a.quaternion);
  assert.ok(Math.abs(worldAxis.x) < 1e-6 && Math.abs(worldAxis.y - -1) < 1e-6 && Math.abs(worldAxis.z) < 1e-6);
  const antipodalBaked = bakeKhrClearance(antipodalBundle);
  assert.ok(Math.min(...antipodalBaked.clearance.map((b) => b.center[1])) < -0.15, "antipodal [0, -1, 0] sweeps downward into -Y");
});

test("core 12: AnimationClip round-trip, hideColliderOnly in readScene, and KHR_implicit_shapes infinite vs finite plane contract", async () => {
  const scene = new THREE.Scene();
  const actor = new THREE.Group();
  actor.name = "AnimatedActor";
  const visual = new THREE.Mesh(new THREE.BoxGeometry(0.6, 1.6, 0.4));
  visual.name = "VisualMesh";
  const proxy = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.7, 0.5));
  proxy.name = "ColliderProxy";
  proxy.userData.khrColliderOnly = true;
  hideColliderOnly(proxy);
  assert.equal(proxy.material.visible, false);
  assert.equal(proxy.visible, true);
  actor.add(visual, proxy);
  scene.add(actor);

  const groundInf = new THREE.Object3D();
  groundInf.name = "InfiniteGround";
  const groundFin = new THREE.Object3D();
  groundFin.name = "FinitePad";
  scene.add(groundInf, groundFin);

  const walkClip = new THREE.AnimationClip("Walk", 1.0, [
    new THREE.VectorKeyframeTrack("AnimatedActor.position", [0, 0.5, 1.0], [0, 0, 0, 0, 0.2, 0.5, 0, 0, 1.0]),
  ]);
  const spinClip = new THREE.AnimationClip("Spin", 0.5, [
    new THREE.QuaternionKeyframeTrack(
      "VisualMesh.quaternion",
      [0, 0.5],
      [0, 0, 0, 1, 0, Math.SQRT1_2, 0, Math.SQRT1_2],
    ),
  ]);
  scene.animations = [walkClip, spinClip];

  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "InfiniteGround",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false }, friction: 0.8 },
    },
    {
      nodeName: "FinitePad",
      collider: { shape: { type: "plane", sizeX: 10, sizeZ: 6, doubleSided: true }, friction: 0.6 },
    },
    {
      nodeName: "AnimatedActor",
      motion: { mass: 75 },
    },
    {
      nodeName: "ColliderProxy",
      collider: { meshNodeName: "ColliderProxy", convexHull: true },
    },
  ]);

  assert.equal(validateKhrGlb(glb).valid, true);

  // 1) Verify direct loadKhrGlb preserves animations, hides khrColliderOnly, and extracts plane buffers properly
  const loaded = await loadKhrGlb(glb);
  assert.equal(loaded.animations.length, 2, "loadKhrGlb preserves AnimationClip[] on asset.animations");
  assert.equal(loaded.scene.animations.length, 2, "loadKhrGlb populates asset.scene.animations");
  assert.deepEqual(
    loaded.animations.map((c) => c.name).sort(),
    ["Spin", "Walk"],
  );

  // 2) Verify readScene directly (as called by <KhrGlb /> via useLoader(GLTFLoader)) ALSO hides khrColliderOnly & preserves animations
  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "actor.glb");
  assert.equal(parsed.animations.length, 2, "readScene preserves gltf.animations");
  const parsedActor = parsed.bodies.find((b) => b.object.name === "AnimatedActor");
  assert.ok(parsedActor);
  const parsedProxy = parsedActor.object.getObjectByName("ColliderProxy");
  const parsedVisual = parsedActor.object.getObjectByName("VisualMesh");
  assert.ok(parsedProxy && parsedVisual);
  assert.equal(parsedProxy.material.visible, false, "readScene automatically hides khrColliderOnly mesh materials");
  assert.equal(parsedProxy.visible, true, "khrColliderOnly node stays visible for GLTFExporter round-trips");
  assert.equal(parsedVisual.material.visible, true, "visual mesh material remains visible");

  // Sample animation clip on cloned dynamic body (LoopOnce + clampWhenFinished so t=0.5 holds final keyframe instead of wrapping to 0)
  const mixer = new THREE.AnimationMixer(parsedActor.object);
  const spinAction = mixer.clipAction(parsed.animations.find((c) => c.name === "Spin"));
  spinAction.setLoop(THREE.LoopOnce, 1);
  spinAction.clampWhenFinished = true;
  spinAction.play();
  mixer.update(0.5);
  assert.ok(Math.abs(parsedVisual.quaternion.y - Math.SQRT1_2) < 1e-4, "Spin AnimationClip drives cloned VisualMesh");

  // 3) Verify KHR_implicit_shapes plane extraction: infinite (0, 0) -> "infinite plane"; finite (10, 6) -> quad
  const fixedBody = parsed.bodies.find((b) => !b.motion);
  assert.ok(fixedBody);
  const infCol = fixedBody.colliders.find((c) => c.name === "InfiniteGround");
  const finCol = fixedBody.colliders.find((c) => c.name === "FinitePad");
  assert.ok(infCol && finCol);
  assert.equal(extractColliderBuffers(infCol, parsed), "infinite plane");
  const finBuf = extractColliderBuffers(finCol, parsed);
  assert.ok(finBuf && typeof finBuf !== "string", "finite plane returns quad trimesh buffers");
  assert.equal(finBuf.points.length, 12);
  assert.equal(finBuf.indices.length, 12, "doubleSided finite plane emits 4 triangles (12 indices)");

  const mutatedShapes = [
    { type: "plane", plane: { sizeX: 4, sizeZ: 0, doubleSided: false } },
    { type: "plane", plane: { sizeX: -1, sizeZ: 2, doubleSided: false } },
  ];
  const mockAsset = { ...parsed, shapes: mutatedShapes };
  assert.equal(
    extractColliderBuffers({ ...infCol, data: { geometry: { shape: 0 } } }, mockAsset),
    "infinite plane",
  );
  assert.equal(
    extractColliderBuffers({ ...infCol, data: { geometry: { shape: 1 } } }, mockAsset),
    "infinite plane",
  );
});

test("core 13: exportKhrGlb and compileKhrScene resolve direct Object3D pointers across duplicate and empty node names, restore userData, and strip __khrNodeId", async () => {
  const scene = new THREE.Scene();

  const dupA = new THREE.Mesh(new THREE.BoxGeometry(1, 0.4, 1));
  dupA.name = "DupPart";
  dupA.position.set(-1.5, 0, 0);
  const frozenUserData = Object.freeze({ side: "left" });
  dupA.userData = frozenUserData;

  const dupB = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.6, 0.6));
  dupB.name = "DupPart";
  dupB.position.set(1.5, 0, 0);
  dupB.userData = {};

  // Unnamed rigid body with unnamed mesh collider child and unnamed mesh trigger child
  const unnamedArm = new THREE.Group();
  unnamedArm.name = "";
  unnamedArm.position.set(-1.5, 0.8, 0);

  const unnamedHull = new THREE.Mesh(new THREE.BoxGeometry(0.4, 1.2, 0.4));
  unnamedHull.name = "";
  unnamedHull.userData = { khrColliderOnly: true };
  unnamedArm.add(unnamedHull);

  const unnamedTrigMesh = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.5));
  unnamedTrigMesh.name = "";
  unnamedTrigMesh.position.set(0, 0.7, 0);
  unnamedArm.add(unnamedTrigMesh);

  scene.add(dupA, dupB, unnamedArm);

  const specs = [
    {
      node: dupA,
      motion: { isKinematic: true },
      collider: { shape: { type: "box", size: [1, 0.4, 1] }, friction: 0.7 },
    },
    {
      node: dupB,
      nodeName: "DupPart",
      motion: { mass: 4 },
      collider: { meshNode: dupB, convexHull: true },
    },
    {
      node: unnamedArm,
      motion: { mass: 2.5 },
      collider: { meshNode: unnamedHull, convexHull: true, restitution: 0.2 },
      trigger: { meshNode: unnamedTrigMesh, convexHull: true, collisionSystems: ["sensor"] },
      joint: {
        connectedNode: dupA,
        kind: "revolute",
        axis: [0, 0, 1],
        limits: [-Math.PI / 3, Math.PI / 3],
      },
    },
  ];

  const glb = await exportKhrGlb(scene, specs);

  // 1. Live userData references and keys are completely untouched / restored
  assert.equal(dupA.userData, frozenUserData);
  assert.deepEqual(dupB.userData, {});
  assert.equal("__khrNodeId" in dupB.userData, false);
  assert.equal("__khrNodeId" in unnamedArm.userData, false);
  assert.equal("__khrNodeId" in unnamedHull.userData, false);
  assert.equal("__khrNodeId" in unnamedTrigMesh.userData, false);

  // 2. Raw GLB JSON validates and contains zero __khrNodeId anywhere (and empty extras are deleted)
  assert.equal(validateKhrGlb(glb).valid, true);
  const rawJson = parseGlbJson(glb);
  assert.equal(JSON.stringify(rawJson).includes("__khrNodeId"), false, "no __khrNodeId leaked into GLB JSON");
  const rawDupNodes = (rawJson.nodes ?? []).filter((n) => n.name === "DupPart");
  assert.equal(rawDupNodes.length, 2);
  assert.deepEqual(rawDupNodes[0].extras, { side: "left" });
  assert.equal(rawDupNodes[1].extras, undefined, "empty node.extras deleted after stripping __khrNodeId");

  // 3. Both loadKhrGlb and compileKhrScene produce 3 dynamic/kinematic bodies, 1 joint, and matching colliders/triggers
  const loaded = await loadKhrGlb(glb);
  const compiled = compileKhrScene(scene, specs);
  for (const asset of [loaded, compiled]) {
    assert.equal(asset.bodies.length, 3);
    assert.equal(asset.joints.length, 1);
    const armBody = asset.bodies.find((b) => b.motion?.mass === 2.5);
    assert.ok(armBody);
    assert.equal(armBody.colliders.length, 2);
    const solidCol = armBody.colliders.find((c) => !c.sensor);
    const sensorCol = armBody.colliders.find((c) => c.sensor);
    assert.ok(solidCol && sensorCol);
    const solidBuf = extractColliderBuffers(solidCol, asset);
    const sensorBuf = extractColliderBuffers(sensorCol, asset);
    assert.ok(solidBuf && typeof solidBuf !== "string" && solidBuf.points.length === 72);
    assert.ok(sensorBuf && typeof sensorBuf !== "string" && sensorBuf.points.length === 72);
  }

  // 4. Error invariants hold identically across exportKhrGlb and compileKhrScene
  await assert.rejects(
    () => exportKhrGlb(scene, [{ nodeName: "DupPart", motion: { mass: 1 } }]),
    /ambiguous duplicate scene node "DupPart"/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ nodeName: "DupPart", motion: { mass: 1 } }]),
    /ambiguous duplicate scene node "DupPart"/,
  );

  const detached = new THREE.Object3D();
  detached.name = "Detached";
  await assert.rejects(() => exportKhrGlb(scene, [{ node: detached, motion: { mass: 1 } }]), /missing scene node/);
  assert.throws(() => compileKhrScene(scene, [{ node: detached, motion: { mass: 1 } }]), /missing scene node/);

  await assert.rejects(
    () => exportKhrGlb(scene, [{ node: dupA, joint: { connectedNode: dupA, kind: "fixed" } }]),
    /cannot connect to itself/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ node: dupA, joint: { connectedNode: dupA, kind: "fixed" } }]),
    /cannot connect to itself/,
  );

  await assert.rejects(
    () => exportKhrGlb(scene, [{ node: dupA, motion: { mass: 1 } }, { node: dupA, motion: { mass: 2 } }]),
    /duplicate spec/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ node: dupA, motion: { mass: 1 } }, { node: dupA, motion: { mass: 2 } }]),
    /duplicate spec/,
  );
});

test("core 14: compileKhrScene matches loadKhrGlb(await exportKhrGlb(root, specs, sceneExtras)) 1:1 across bodies, colliders, triggers, joints, animations, and extractColliderBuffers", async () => {
  const scene = new THREE.Scene();
  scene.name = "CanonicalParityScene";
  scene.userData = { world: "archipelago", version: 3 };

  const base = new THREE.Group();
  base.name = "Base";
  base.position.set(0, 0.5, 0);
  const basePad = new THREE.Object3D();
  basePad.name = "FinitePad";
  basePad.position.set(0, -0.5, 0);
  base.add(basePad);
  scene.add(base);

  const chassis = new THREE.Group();
  chassis.name = "Chassis";
  chassis.position.set(0, 1.2, 0.4);
  chassis.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 6);
  chassis.userData = { role: "chassis" };

  const capsuleCol = new THREE.Object3D();
  capsuleCol.name = "ChassisCapsule";
  capsuleCol.position.set(0.2, 0.1, -0.15);
  capsuleCol.quaternion.setFromAxisAngle(new THREE.Vector3(1, 0, 0), 0.3);
  chassis.add(capsuleCol);

  const hullProxy = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.3, 1.4));
  hullProxy.name = "ChassisHull";
  hullProxy.position.set(0, -0.1, 0);
  hullProxy.userData = { khrColliderOnly: true };
  chassis.add(hullProxy);
  scene.add(chassis);

  const mirroredTrim = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.4, 0.6));
  mirroredTrim.name = "MirroredTrim";
  mirroredTrim.scale.set(-1.5, 1.0, 1.2);
  scene.add(mirroredTrim);

  const arm = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.15, 0.15));
  arm.name = "HingedArm";
  arm.position.set(0.45, 1.5, 0.4);
  scene.add(arm);

  const slider = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.2, 0.2));
  slider.name = "Slider";
  slider.position.set(0, 0.8, 0);
  scene.add(slider);

  const zone = new THREE.Object3D();
  zone.name = "TriggerZone";
  zone.position.set(0, 2.0, 0);
  scene.add(zone);

  scene.animations = [
    new THREE.AnimationClip("Pulse", 0.8, [
      new THREE.VectorKeyframeTrack("Base.position", [0, 0.8], [0, 0.5, 0, 0, 0.6, 0]),
    ]),
  ];

  const specs = [
    {
      node: base,
      nodeName: "Base",
      collider: {
        shape: { type: "box", size: [2, 1, 2] },
        staticFriction: 0.9,
        dynamicFriction: 0.7,
        restitution: 0.1,
        frictionCombine: "maximum",
        restitutionCombine: "minimum",
        collisionSystems: ["static"],
        collideWithSystems: ["dynamic", "sensor"],
      },
    },
    {
      node: basePad,
      collider: { shape: { type: "plane", sizeX: 8, sizeZ: 6, doubleSided: true } },
    },
    {
      node: chassis,
      motion: {
        mass: 18,
        centerOfMass: [0, -0.05, 0.1],
        inertiaDiagonal: [2.4, 3.8, 1.9],
        inertiaOrientation: [0, 0, 0, 1],
        linearVelocity: [0.5, 0, -0.25],
        angularVelocity: [0, 0.2, 0],
        gravityFactor: 0.95,
      },
      extras: { specTag: "primary" },
    },
    {
      node: capsuleCol,
      collider: {
        shape: { type: "capsule", height: 0.6, radiusBottom: 0.25, radiusTop: 0.15 },
        friction: 0.5,
        collisionSystems: ["dynamic"],
      },
    },
    {
      node: hullProxy,
      collider: { meshNode: hullProxy, convexHull: true, friction: 0.6 },
    },
    {
      node: mirroredTrim,
      motion: { mass: 4 },
      collider: { meshNode: mirroredTrim, convexHull: false },
    },
    {
      node: arm,
      motion: { mass: 3 },
      collider: { shape: { type: "box", size: [0.9, 0.15, 0.15] } },
      joint: {
        connectedNode: chassis,
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [-0.45, 0, 0] },
        limits: [-Math.PI / 4, Math.PI / 2],
        enableCollision: true,
        drive: { mode: "acceleration", positionTarget: 0.25, stiffness: 60, damping: 8 },
      },
    },
    {
      node: slider,
      motion: { mass: 1.5 },
      collider: { shape: { type: "box", size: [0.2, 0.2, 0.2] } },
      joint: {
        connectedNode: base,
        kind: "prismatic",
        axis: [0, -1, 0],
        limits: [0, 0.4],
        drive: { mode: "force", velocityTarget: 0.5, damping: 4 },
      },
    },
    {
      node: zone,
      trigger: {
        shape: { type: "sphere", radius: 0.75 },
        collisionSystems: ["sensor"],
        notCollideWithSystems: ["static"],
      },
    },
  ];
  const sceneExtras = { buildStamp: "in-memory-parity" };

  const baseChildCountBefore = base.children.length;
  const chassisChildCountBefore = chassis.children.length;

  const compiled = compileKhrScene(scene, specs, sceneExtras);
  assert.equal(base.children.length, baseChildCountBefore, "compileKhrScene must not mutate root children");
  assert.equal(chassis.children.length, chassisChildCountBefore, "compileKhrScene must not attach joint nodes to live root");
  assert.equal(chassis.userData.specTag, undefined, "compileKhrScene must not mutate live node userData");
  assert.equal(scene.userData.buildStamp, undefined, "compileKhrScene must not mutate live scene userData");

  const reloaded = await loadKhrGlb(await exportKhrGlb(scene, specs, sceneExtras));

  const assertNearArr = (a, b, tol = 1e-5) => {
    assert.equal(a.length, b.length);
    for (let i = 0; i < a.length; i++) {
      assert.ok(Math.abs(a[i] - b[i]) <= tol, `index ${i}: ${a[i]} vs ${b[i]}`);
    }
  };
  const assertQuatEquiv = (q1, q2, tol = 1e-5) => {
    const dot = Math.abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w);
    assert.ok(Math.abs(1 - dot) <= tol, `quaternion mismatch: ${q1.toArray()} vs ${q2.toArray()}`);
  };

  assert.deepEqual(compiled.scene.userData, reloaded.scene.userData);
  assert.deepEqual(compiled.physics, reloaded.physics);
  assert.deepEqual(compiled.shapes, reloaded.shapes);
  assert.equal(compiled.animations.length, reloaded.animations.length);
  assert.equal(compiled.bodies.length, reloaded.bodies.length);
  assert.equal(compiled.joints.length, reloaded.joints.length);

  for (let i = 0; i < compiled.bodies.length; i++) {
    const cb = compiled.bodies[i];
    const rb = reloaded.bodies[i];
    assert.equal(cb.object.name, rb.object.name);
    assert.deepEqual(cb.motion, rb.motion);
    assertNearArr(cb.position.toArray(), rb.position.toArray());
    assertQuatEquiv(cb.rotation, rb.rotation);
    assertNearArr(cb.scale.toArray(), rb.scale.toArray());
    assert.equal(cb.colliders.length, rb.colliders.length);

    if (cb.object.name === "Chassis") {
      assert.equal(cb.object.userData.role, "chassis");
      assert.equal(cb.object.userData.specTag, "primary");
      const proxy = cb.object.getObjectByName("ChassisHull");
      assert.ok(proxy);
      assert.equal(proxy.material.visible, false, "compileKhrScene hides khrColliderOnly mesh material");
      assert.equal(proxy.visible, true);
    }

    for (let k = 0; k < cb.colliders.length; k++) {
      const cc = cb.colliders[k];
      const rc = rb.colliders[k];
      assert.equal(cc.name, rc.name);
      assert.equal(cc.sensor, rc.sensor);
      assert.deepEqual(cc.data, rc.data);
      assertNearArr(cc.position.toArray(), rc.position.toArray());
      assertQuatEquiv(cc.quaternion, rc.quaternion);
      assertNearArr(cc.scale.toArray(), rc.scale.toArray());

      const cBuf = extractColliderBuffers(cc, compiled);
      const rBuf = extractColliderBuffers(rc, reloaded);
      if (rBuf === undefined || typeof rBuf === "string") {
        assert.equal(cBuf, rBuf);
      } else {
        assert.ok(cBuf && typeof cBuf !== "string");
        assertNearArr(cBuf.points, rBuf.points, 1e-5);
        assert.deepEqual([...cBuf.indices], [...rBuf.indices]);
      }
    }
  }

  for (let i = 0; i < compiled.joints.length; i++) {
    const cj = compiled.joints[i];
    const rj = reloaded.joints[i];
    assert.equal(cj.first.object.name, rj.first.object.name);
    assert.equal(cj.second.object.name, rj.second.object.name);
    assert.equal(cj.contacts, rj.contacts);
    assert.equal(cj.spherical, rj.spherical);
    assert.equal(cj.axis, rj.axis);
    assert.deepEqual(cj.bounds, rj.bounds);
    assert.deepEqual(cj.drives, rj.drives);
    assertNearArr(cj.a.position.toArray(), rj.a.position.toArray());
    assertQuatEquiv(cj.a.quaternion, rj.a.quaternion);
    assertNearArr(cj.b.position.toArray(), rj.b.position.toArray());
    assertQuatEquiv(cj.b.quaternion, rj.b.quaternion);
  }

  const bakedCompiled = bakeKhrClearance(compiled);
  const bakedReloaded = bakeKhrClearance(reloaded);
  assert.equal(bakedCompiled.solid.length, bakedReloaded.solid.length);
  assert.equal(bakedCompiled.clearance.length, bakedReloaded.clearance.length);
});

test("core 15: multi-axis serial bakeKhrClearance covers full 2D reachable envelope and readScene preserves authored maxForce drives", async () => {
  const scene = new THREE.Scene();
  const base = new THREE.Group();
  base.name = "Base";
  base.position.set(0, 0, -2);
  const carriage = new THREE.Group();
  carriage.name = "Carriage";
  carriage.position.set(0, 0, -1);
  const tip = new THREE.Group();
  tip.name = "Tip";
  tip.position.set(0, 0, 0);
  scene.add(base, carriage, tip);

  const specs = [
    { node: base, collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } } },
    {
      node: carriage,
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } },
      joint: {
        connectedNode: base,
        kind: "prismatic",
        axis: [1, 0, 0],
        limits: [0, 1],
        drive: { mode: "force", positionTarget: 0.5, stiffness: 40, damping: 8, maxForce: 10 },
      },
    },
    {
      node: tip,
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } },
      joint: {
        connectedNode: carriage,
        kind: "prismatic",
        axis: [0, 1, 0],
        limits: [0, 1],
      },
    },
  ];

  const insideBox = (box, xyz) =>
    new THREE.Vector3(...xyz)
      .sub(new THREE.Vector3(...box.center))
      .applyQuaternion(new THREE.Quaternion(...(box.rotation ?? [0, 0, 0, 1])).invert())
      .toArray()
      .every((n, i) => Math.abs(n) <= box.size[i] / 2 + 1e-6);

  for (const asset of [compileKhrScene(scene, specs), await loadKhrGlb(await exportKhrGlb(scene, specs))]) {
    assert.equal(asset.joints[0].drives.length, 1);
    assert.equal(asset.joints[0].drives[0].maxForce, 10);
    for (const maxSlideStepMeters of [0.5, 0.01]) {
      const boxes = bakeKhrClearance(asset, { maxSlideStepMeters });
      const all = [...boxes.solid, ...boxes.clearance];
      assert.equal(all.some((b) => insideBox(b, [0, 0.5, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [0.25, 0.5, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [0.75, 0.85, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [1.2, 0.5, 0])), false);
    }
  }
});

test("core 16: matrixAutoUpdate=false parity, empty trimesh guard, and disposeSceneResources", async () => {
  // 1. compileKhrScene serializes decomposed matrix when matrixAutoUpdate === false
  const root = new THREE.Scene();
  const manual = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
  manual.name = "ManualBody";
  manual.matrixAutoUpdate = false;
  manual.matrix.compose(
    new THREE.Vector3(4, 5, 6),
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI * 0.5),
    new THREE.Vector3(1, 1, 1),
  );
  root.add(manual);

  const specs = [{ node: manual, motion: { mass: 10 }, collider: { shape: { type: "box", size: [1, 1, 1] } } }];
  const inMem = compileKhrScene(root, specs);
  const roundTrip = await loadKhrGlb(await exportKhrGlb(root, specs));
  assert.deepEqual(
    inMem.bodies[0].position.toArray().map((v) => Math.round(v * 1e5) / 1e5),
    [4, 5, 6],
  );
  assert.ok(inMem.bodies[0].rotation.angleTo(roundTrip.bodies[0].rotation) < 1e-5);

  // 2. extractColliderBuffers rejects zero-index trimesh instead of passing empty Uint32Array(0)
  const emptyIdxGeo = new THREE.BufferGeometry();
  emptyIdxGeo.setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0, 1, 0, 0, 0, 1, 0], 3));
  emptyIdxGeo.setIndex([]);
  const emptyMesh = new THREE.Mesh(emptyIdxGeo);
  const emptyScene = new THREE.Scene();
  emptyScene.add(emptyMesh);
  const fakeAsset = { scene: emptyScene, nodes: new Map([[0, { source: emptyMesh }]]), meshes: new Map() };
  const bufErr = extractColliderBuffers(
    { scale: new THREE.Vector3(1, 1, 1), data: { geometry: { node: 0, convexHull: false } } },
    fakeAsset,
  );
  assert.equal(bufErr, "empty collider trimesh");

  // 4. disposeSceneResources disposes detached dynamic body meshes while preserving HIDDEN_COLLIDER_MATERIAL singleton
  const colOnlyMesh = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.5));
  colOnlyMesh.name = "HiddenCol";
  colOnlyMesh.userData.khrColliderOnly = true;
  hideColliderOnly(colOnlyMesh);
  manual.add(colOnlyMesh);
  const assetWithHidden = compileKhrScene(root, specs);
  let bodyGeoDisposed = false;
  let hiddenMatDisposed = false;
  const detachedMesh = assetWithHidden.bodies[0].object;
  detachedMesh.geometry.addEventListener("dispose", () => {
    bodyGeoDisposed = true;
  });
  const hiddenMat = assetWithHidden.bodies[0].object.getObjectByName("HiddenCol").material;
  const origDispose = hiddenMat.dispose;
  hiddenMat.dispose = () => {
    hiddenMatDisposed = true;
  };
  try {
    disposeSceneResources(assetWithHidden);
  } finally {
    hiddenMat.dispose = origDispose;
  }
  assert.equal(bodyGeoDisposed, true, "detached dynamic body geometry must be disposed");
  assert.equal(hiddenMatDisposed, false, "shared HIDDEN_COLLIDER_MATERIAL singleton must survive disposeSceneResources");
  manual.geometry.dispose();
  colOnlyMesh.geometry.dispose();
  emptyIdxGeo.dispose();
});

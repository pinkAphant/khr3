import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  createHeadlessTexturePlugin,
  decomposeTaperedCapsule,
  ensureHeadlessFileReader,
  exportKhrGlb,
  extractColliderBuffers,
  loadKhrGlb,
  readScene,
  taperedCapsuleMassProperties,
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

    const bundle = await loadKhrGlb(bytes, { dracoDecoderPath: false, ktx2TranscoderPath: false });
    assert.ok(bundle.bodies.length > 0, `${name} has rigid bodies`);

    const gltf = await parseGltfHeadless(bytes);
    const parsed = readScene(gltf, name);
    assert.ok(parsed.bodies.length > 0, `${name} readScene produced bodies`);
    for (const body of parsed.bodies) {
      for (const col of body.colliders) {
        const buf = extractColliderBuffers(col, parsed);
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
  const reloaded = await loadKhrGlb(new Uint8Array(glb), { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(reloaded.bodies.length, 2);
  assert.equal(reloaded.joints.length, 1);
  assert.equal(reloaded.scene.userData.biome, "archipelago");
  assert.equal(reloaded.scene.userData.customSceneExtra, "world-ok");

  const armBody = reloaded.bodies.find((b) => b.nodeName === "Arm");
  assert.equal(armBody.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(armBody.object.userData.ecctrl, { radius: 0.33, springK: 24000 });
  assert.deepEqual(reloaded.scene.getObjectByName("wheel_fl")?.userData.ecctrl, {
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

test("core 4: closed-form taperedCapsuleMassProperties and Ball + RoundCone geometry satisfy alpha === theta tangent closure", () => {
  const mp = taperedCapsuleMassProperties(0.5498, 0.389, 0.25);
  assert.ok(Math.abs(mp.volume - 0.34655557) < 1e-6);
  assert.ok(Math.abs(mp.centerY - -0.1355377) < 1e-6);
  assert.ok(Math.abs(mp.iyy / mp.volume - 0.05592663) < 1e-6);
  assert.ok(Math.abs(mp.ixx / mp.volume - 0.10291255) < 1e-6);

  const parts = decomposeTaperedCapsule(0.5498, 0.389, 0.25);
  assert.equal(parts.kind, "tapered");
  const sinT = (0.389 - 0.25) / 0.5498;
  const tanT = sinT / Math.sqrt(1 - sinT * sinT);
  const tanAlpha = parts.cone.baseRadius / (2 * parts.cone.halfHeight);
  assert.ok(Math.abs(tanAlpha - tanT) < 1e-15, "core cone half-angle equals exact outer tangent angle");
});

test("core 5: Kolmo pickup.glb preserves all 9 bodies, 8 hinge joints, scene tune/ikSockets extras, and 4 wheel ecctrl userData structs", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "pickup.glb"));
  const report = validateKhrGlb(bytes);
  assert.equal(report.valid, true, report.issues.join("; "));

  const loaded = await loadKhrGlb(bytes, { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(loaded.bodies.length, 9);
  assert.equal(loaded.joints.length, 8);
  assert.ok(loaded.scene.userData.tune, "scene.userData.tune preserved");
  assert.ok(loaded.scene.userData.ikSockets, "scene.userData.ikSockets preserved");
  assert.ok(loaded.scene.userData.ikSocketPoses, "scene.userData.ikSocketPoses preserved");

  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj = loaded.scene.getObjectByName(wheelName);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in loadKhrGlb`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
    assert.ok(wheelObj.userData.ecctrl.radius > 0 && wheelObj.userData.ecctrl.travel > 0);
  }

  const gltf = await parseGltfHeadless(bytes);
  const parsed = readScene(gltf, "pickup.glb");
  assert.equal(parsed.bodies.length, 9);
  assert.equal(parsed.joints.length, 8);
  assert.ok(parsed.scene.userData.tune, "readScene preserves scene.userData.tune");
  assert.ok(parsed.scene.userData.ikSockets, "readScene preserves scene.userData.ikSockets");
  const chassis = parsed.bodies.find((b) => b.object.name === "Chassis");
  assert.ok(chassis);
  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj = parsed.scene.getObjectByName(wheelName);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in readScene`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
  }
});

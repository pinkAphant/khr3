import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import * as corePkg from "../dist/index.js";
import {
  compileKhrScene,
  createKhrExporterPlugin,
  createKhrLoaderPlugin,
  disposeSceneResources,
  exportKhrGlb,
  extractColliderBuffers,
  readScene,
} from "../dist/index.js";

globalThis.FileReader ??= class TestFileReader extends EventTarget {
  result = null;
  onloadend = null;
  readAsArrayBuffer(blob) {
    blob.arrayBuffer().then((b) => {
      this.result = b;
      this.onloadend?.({ target: this });
      this.dispatchEvent(new Event("loadend"));
    });
  }
};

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
  loader.register(createKhrLoaderPlugin({ headlessTextures: true }));
  const ab =
    bytes instanceof ArrayBuffer
      ? bytes
      : bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
  return loader.parseAsync(ab, "");
}

async function loadKhrGlb(bytes) {
  return (await parseGltfHeadless(bytes)).userData.khr;
}

test("core 1: thin public barrel and zero React or Rapier imports anywhere in @khr3/core", () => {
  const pkg = JSON.parse(fs.readFileSync(path.join(__dirname, "../package.json"), "utf8"));
  assert.equal(pkg.dependencies, undefined);
  assert.deepEqual(Object.keys(pkg.peerDependencies ?? {}), ["three"]);
  assert.deepEqual(
    Object.keys(corePkg).sort(),
    [
      "KhrValidationError",
      "compileKhrJointLimits",
      "compileKhrScene",
      "createKhrExporterPlugin",
      "createKhrLoaderPlugin",
      "disposeSceneResources",
      "exportKhrGlb",
      "extractColliderBuffers",
      "readScene",
    ],
  );
  const distDir = path.join(__dirname, "../dist");
  for (const file of fs.readdirSync(distDir)) {
    if (!file.endsWith(".js")) continue;
    const code = fs.readFileSync(path.join(distDir, file), "utf8");
    assert.ok(!code.includes('"@react-three/'), `${file} must not import @react-three/*`);
    assert.ok(!code.includes('"react"'), `${file} must not import react`);
    assert.ok(!code.includes("rapier"), `${file} must not reference rapier`);
  }
});

test("core 2: official Khronos glTF_Physics GLB fixtures parse cleanly via loadKhrGlb and readScene", async () => {
  for (const name of OFFICIAL_FIXTURES) {
    const bytes = fs.readFileSync(path.join(fixturesDir, name));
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

test("core 7: loadKhrGlb accepts non-zero byteOffset slices and extractColliderBuffers preserves outward winding under mirrored negative scale", async () => {
  const raw = fs.readFileSync(path.join(fixturesDir, "JointTypes.glb"));
  const padded = new Uint8Array(raw.byteLength + 24);
  padded.set(raw, 12);
  const slice = padded.subarray(12, 12 + raw.byteLength);
  const loadedUint8 = await loadKhrGlb(slice);
  assert.equal(loadedUint8.joints.length, 11);
  const dvSlice = new DataView(padded.buffer, 12, raw.byteLength);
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

test("core 10: exportKhrGlb and compileKhrScene reject self-connected joints", async () => {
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

test("core 11: reversed parent->child joint bounds, shared buffer scaling & mirrored trimesh winding, and antipodal [0, -1, 0] axis round-trip cleanly", async () => {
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
  const antipodalBundle = await loadKhrGlb(antipodalGlb);
  assert.equal(antipodalBundle.joints.length, 1);
  const sashJoint = antipodalBundle.joints[0];
  const worldAxis = new THREE.Vector3().setComponent(sashJoint.axis % 3, 1).applyQuaternion(sashJoint.a.quaternion);
  assert.ok(Math.abs(worldAxis.x) < 1e-6 && Math.abs(worldAxis.y - -1) < 1e-6 && Math.abs(worldAxis.z) < 1e-6);
});

test("core 12: AnimationClip round-trip and KHR_implicit_shapes infinite vs finite plane contract", async () => {
  const scene = new THREE.Scene();
  const actor = new THREE.Group();
  actor.name = "AnimatedActor";
  const visual = new THREE.Mesh(new THREE.BoxGeometry(0.6, 1.6, 0.4));
  visual.name = "VisualMesh";
  const proxy = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.7, 0.5));
  proxy.name = "ColliderProxy";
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

  // 1) Verify direct loadKhrGlb preserves animations and extracts plane buffers properly
  const loaded = await loadKhrGlb(glb);
  assert.equal(loaded.animations.length, 2, "loadKhrGlb preserves AnimationClip[] on asset.animations");
  assert.equal(loaded.scene.animations.length, 2, "loadKhrGlb populates asset.scene.animations");
  assert.deepEqual(
    loaded.animations.map((c) => c.name).sort(),
    ["Spin", "Walk"],
  );

  // 2) Verify readScene directly (as called by <KhrGlb /> via useLoader(GLTFLoader)) preserves animations
  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "actor.glb");
  assert.equal(parsed.animations.length, 2, "readScene preserves gltf.animations");
  const parsedActor = parsed.bodies.find((b) => b.object.name === "AnimatedActor");
  assert.ok(parsedActor);
  const parsedVisual = parsedActor.object.getObjectByName("VisualMesh");
  assert.ok(parsedVisual);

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

  // 2. Both loadKhrGlb and compileKhrScene produce 3 dynamic/kinematic bodies, 1 joint, and matching colliders/triggers,
  //    and raw GLTFLoader parser.json contains zero __khrNodeId anywhere (with empty extras omitted)
  const loaded = await loadKhrGlb(glb);
  const rawJson = loaded.parser.json;
  assert.equal(JSON.stringify(rawJson).includes("__khrNodeId"), false, "no __khrNodeId leaked into GLB JSON");
  const rawDupNodes = (rawJson.nodes ?? []).filter((n) => n.name === "DupPart");
  assert.equal(rawDupNodes.length, 2);
  assert.deepEqual(rawDupNodes[0].extras, { side: "left" });
  assert.equal(rawDupNodes[1].extras, undefined, "empty node.extras omitted");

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
});

test("core 15: readScene and compileKhrScene preserve authored maxForce drives", async () => {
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

  for (const asset of [compileKhrScene(scene, specs), await loadKhrGlb(await exportKhrGlb(scene, specs))]) {
    assert.equal(asset.joints[0].drives.length, 1);
    assert.equal(asset.joints[0].drives[0].maxForce, 10);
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

  // 3. disposeSceneResources disposes detached dynamic body geometries and materials
  const assetToDispose = compileKhrScene(root, specs);
  let bodyGeoDisposed = false;
  let bodyMatDisposed = false;
  const detachedMesh = assetToDispose.bodies[0].object;
  detachedMesh.geometry.addEventListener("dispose", () => {
    bodyGeoDisposed = true;
  });
  const origDispose = detachedMesh.material.dispose;
  detachedMesh.material.dispose = () => {
    bodyMatDisposed = true;
  };
  try {
    disposeSceneResources(assetToDispose);
  } finally {
    detachedMesh.material.dispose = origDispose;
  }
  assert.equal(bodyGeoDisposed, true, "detached dynamic body geometry must be disposed");
  assert.equal(bodyMatDisposed, true, "detached dynamic body material must be disposed");
  manual.geometry.dispose();
  emptyIdxGeo.dispose();
});

test("core 17: native GLTFExporter.register(createKhrExporterPlugin) + GLTFLoader.register(createKhrLoaderPlugin) round-trip cleanly", async () => {
  const { GLTFExporter } = await import("three/addons/exporters/GLTFExporter.js");

  const scene = new THREE.Scene();
  const shapes = [
    { name: "BoxPart", pos: [-4, 1, 0], shape: { type: "box", size: [0.8, 0.5, 1.2] } },
    { name: "SpherePart", pos: [-2, 1, 0], shape: { type: "sphere", radius: 0.45 } },
    { name: "CylinderPart", pos: [0, 1, 0], shape: { type: "cylinder", height: 0.9, radiusBottom: 0.35, radiusTop: 0.2 } },
    { name: "CapsulePart", pos: [2, 1, 0], shape: { type: "capsule", height: 0.5498, radiusBottom: 0.389, radiusTop: 0.25 } },
    { name: "PlanePart", pos: [0, 0, 0], shape: { type: "plane", sizeX: 12, sizeZ: 8, doubleSided: true } },
  ];

  const specs = [];
  for (const entry of shapes) {
    const node = new THREE.Object3D();
    node.name = entry.name;
    node.position.set(...entry.pos);
    scene.add(node);
    specs.push({
      node,
      ...(entry.shape.type === "plane" ? {} : { motion: { mass: 2 } }),
      collider: { shape: entry.shape, friction: 0.6 },
    });
  }

  const exporter = new GLTFExporter();
  exporter.register(createKhrExporterPlugin(scene, specs, { authoredBy: "plugin-test" }));
  const glb = await exporter.parseAsync(scene, { binary: true });
  assert.ok(glb instanceof ArrayBuffer);

  const loader = new GLTFLoader();
  loader.register(createKhrLoaderPlugin({ src: "plugin-test.glb" }));
  const gltf = await loader.parseAsync(glb, "");
  const asset = gltf.userData.khr;
  assert.ok(asset, "createKhrLoaderPlugin attaches parsed KhrParsedAsset on gltf.userData.khr");
  assert.equal(asset.scene.userData.authoredBy, "plugin-test");
  assert.equal(asset.shapes.length, 5, "all 5 KHR_implicit_shapes interned");
  assert.equal(asset.bodies.length, 5, "4 dynamic shape bodies + 1 fixed plane body");
});

test("core 18: official JointTypes.glb parses all 11 joints with zero warnings, holonomic 6-DOF KHR limits/drives preserve independent rotated frames, and userData.gltfExtensions round-trips via Three includeCustomExtensions", async () => {
  const warnings = [];
  const origWarn = console.warn;
  console.warn = (msg) => warnings.push(String(msg));
  let jointAsset;
  try {
    jointAsset = await loadKhrGlb(fs.readFileSync(path.join(fixturesDir, "JointTypes.glb")));
  } finally {
    console.warn = origWarn;
  }
  assert.equal(jointAsset.joints.length, 11, "all 11 official Khronos JointTypes.glb joints parsed");
  assert.equal(warnings.length, 0, `expected zero JointTypes.glb warnings, got: ${warnings.join(" | ")}`);

  const boxLinear = jointAsset.joints.find((j) => j.index === 26);
  assert.equal(boxLinear.lockedAxes, 0);
  assert.deepEqual(boxLinear.axisBounds.slice(0, 3), [[-0.25, 0.25], [-0.25, 0.25], [-0.25, 0.25]]);

  const gimbal = jointAsset.joints.find((j) => j.index === 38);
  assert.equal(gimbal.lockedAxes, 0b010111);
  assert.ok(Math.abs(gimbal.axisBounds[3][0] - -Math.PI / 4) < 1e-6);
  assert.ok(Math.abs(gimbal.axisBounds[5][1] - Math.PI / 4) < 1e-6);

  // Pre-rotated parent & differently-rotated child with native KHR 6-DOF limits[] & multi-axis drives[]
  const scene = new THREE.Scene();
  const bracket = new THREE.Group();
  bracket.name = "TiltedBracket";
  bracket.position.set(1, 2, -0.5);
  bracket.quaternion.setFromEuler(new THREE.Euler(0.35, -0.6, 0.25));
  const knuckle = new THREE.Group();
  knuckle.name = "RotatedKnuckle";
  knuckle.position.set(1.4, 2.2, -0.3);
  knuckle.quaternion.setFromEuler(new THREE.Euler(-0.5, 0.8, -0.4));
  scene.add(bracket, knuckle);

  const qA = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.15, 0.25, -0.1)).normalize();
  const qB = new THREE.Quaternion().setFromEuler(new THREE.Euler(-0.2, 0.4, 0.3)).normalize();
  const specs = [
    { node: bracket, motion: { isKinematic: true }, collider: { shape: { type: "box", size: [0.3, 0.3, 0.3] } } },
    {
      node: knuckle,
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.2, 0.4, 0.2] } },
      joint: {
        connectedNode: bracket,
        connectedFrame: { translation: [0.2, 0.1, 0], rotation: qA.toArray() },
        frame: { translation: [0, -0.2, 0], rotation: qB.toArray() },
        limits: [
          { linearAxes: [0, 1, 2], min: 0, max: 0 },
          { angularAxes: [1], min: 0, max: 0 },
          { angularAxes: [0], min: -0.6, max: 0.6 },
          { angularAxes: [2], min: -0.5, max: 0.5 },
        ],
        drives: [
          { type: "angular", axis: 0, mode: "acceleration", positionTarget: 0.3, stiffness: 100, damping: 12 },
          { type: "angular", axis: 2, mode: "force", positionTarget: -0.2, stiffness: 80, damping: 10, maxForce: 25 },
        ],
      },
    },
  ];
  for (const asset of [compileKhrScene(scene, specs), await loadKhrGlb(await exportKhrGlb(scene, specs))]) {
    assert.equal(asset.joints.length, 1);
    const j = asset.joints[0];
    assert.equal(j.lockedAxes, 0b010111);
    assert.equal(j.drives.length, 2);
    assert.ok(1 - Math.abs(j.a.quaternion.dot(qA)) < 1e-5);
    assert.ok(1 - Math.abs(j.b.quaternion.dot(qB)) < 1e-5);
  }

  // Native Three.js userData.gltfExtensions round-trip through exportKhrGlb(scene) with zero specs
  const directScene = new THREE.Scene();
  directScene.userData.gltfExtensions = {
    KHR_implicit_shapes: { shapes: [{ type: "box", box: { size: [1, 2, 3] } }] },
    KHR_physics_rigid_bodies: { physicsMaterials: [{ dynamicFriction: 0.5, restitution: 0.2 }] },
  };
  const directBody = new THREE.Mesh(new THREE.BoxGeometry(1, 2, 3));
  directBody.name = "DirectExtBox";
  directBody.userData = {
    tag: "kept-extra",
    gltfExtensions: {
      KHR_physics_rigid_bodies: {
        motion: { mass: 9 },
        collider: { geometry: { shape: 0 }, physicsMaterial: 0 },
      },
    },
  };
  directScene.add(directBody);
  const reExported = await loadKhrGlb(await exportKhrGlb(directScene));
  assert.equal(reExported.bodies.length, 1);
  assert.equal(reExported.bodies[0].motion?.mass, 9);
  assert.equal(reExported.bodies[0].object.userData.tag, "kept-extra");
  assert.equal(reExported.shapes?.length, 1);
});

test("core 19: compileKhrScene throws on non-JSON-serializable extras and preserves nested node snapshots", () => {
  const circular = {};
  circular.self = circular;
  const circScene = new THREE.Scene();
  const circNode = new THREE.Object3D();
  circNode.name = "Circular";
  circNode.userData = { bad: circular };
  circScene.add(circNode);
  assert.throws(() => compileKhrScene(circScene), TypeError);

  const bigScene = new THREE.Scene();
  const bigNode = new THREE.Object3D();
  bigNode.name = "BigIntNode";
  bigNode.userData = { id: 123n };
  bigScene.add(bigNode);
  assert.throws(() => compileKhrScene(bigScene), TypeError);

  // Nested gltfExtensions key survives cloning inside nodeDef.extensions while top-level is stripped from extras
  const extScene = new THREE.Scene();
  const extNode = new THREE.Object3D();
  extNode.name = "ExtNode";
  extNode.userData = {
    label: "ok",
    gltfExtensions: {
      EXT_custom: { gltfExtensions: { inner: true }, count: 2 },
    },
  };
  extScene.add(extNode);
  const compiledExt = compileKhrScene(extScene);
  const foundExt = compiledExt.scene.getObjectByName("ExtNode");
  assert.ok(foundExt);
  assert.equal(foundExt.userData.label, "ok");
  assert.equal(foundExt.userData.gltfExtensions, undefined);
  assert.deepEqual(compiledExt.parser.json.nodes[0].extensions, {
    EXT_custom: { gltfExtensions: { inner: true }, count: 2 },
  });

  // Dynamic parent + child mesh collider snapshots remain intact without O(N^2) per-node clones
  const nestedScene = new THREE.Scene();
  const parent = new THREE.Group();
  parent.name = "ParentBody";
  parent.position.set(1, 2, 3);
  const child = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
  child.name = "ChildCollider";
  child.position.set(0.5, 0, 0);
  parent.add(child);
  nestedScene.add(parent);
  const compiledNested = compileKhrScene(nestedScene, [
    { node: parent, motion: { mass: 5 } },
    { node: child, collider: { meshNode: child, convexHull: false } },
  ]);
  const col = compiledNested.bodies.find((b) => b.object.name === "ParentBody")?.colliders[0];
  assert.ok(col);
  const sourceNode = compiledNested.nodes.get(col.index)?.source;
  assert.ok(sourceNode);
  assert.notEqual(sourceNode, col.node);
  assert.equal(sourceNode.position.x, 0.5);
  assert.equal(compiledNested.bodies.find((b) => b.object.name === "ParentBody")?.object.position.x, 0);
  const buffers = extractColliderBuffers(col, compiledNested);
  assert.ok(buffers && typeof buffers !== "string" && buffers.points.length > 0 && buffers.indices.length > 0);
});

test("core 20: specs append to raw root KHR tables instead of re-pointing authored nodes", async () => {
  const build = () => {
    const scene = new THREE.Scene();
    scene.userData.gltfExtensions = {
      KHR_implicit_shapes: { shapes: [{ type: "sphere", sphere: { radius: 9 } }] },
      KHR_physics_rigid_bodies: { physicsMaterials: [{ dynamicFriction: 0.9 }], collisionFilters: [{ collisionSystems: ["raw"] }] },
    };
    const raw = new THREE.Object3D();
    raw.name = "Raw";
    raw.userData.gltfExtensions = {
      KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 }, physicsMaterial: 0, collisionFilter: 0 } },
    };
    const added = new THREE.Object3D();
    added.name = "Added";
    scene.add(raw, added);
    const specs = [
      { node: added, collider: { shape: { type: "box", size: [1, 2, 3] }, dynamicFriction: 0.1, collisionSystems: ["added"] } },
    ];
    return { scene, specs };
  };
  const a = build();
  const b = build();
  for (const asset of [compileKhrScene(a.scene, a.specs), await loadKhrGlb(await exportKhrGlb(b.scene, b.specs))]) {
    const resolve = (name) => {
      const { data } = asset.bodies.flatMap((body) => body.colliders).find((c) => c.name === name);
      return [
        asset.shapes[data.geometry.shape].type,
        asset.physics.physicsMaterials[data.physicsMaterial].dynamicFriction,
        asset.physics.collisionFilters[data.collisionFilter].collisionSystems[0],
      ];
    };
    assert.deepEqual(resolve("Raw"), ["sphere", 0.9, "raw"]);
    assert.deepEqual(resolve("Added"), ["box", 0.1, "added"]);
  }
});

test("core 21: extractColliderBuffers stops at child glTF nodes, revolute/prismatic reject KHR limits[], and zero-component scale is skipped", async () => {
  const scene = new THREE.Scene();
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
  chassis.name = "Chassis";
  const door = new THREE.Mesh(new THREE.BoxGeometry(4, 4, 4));
  door.name = "ChildDoor";
  door.position.set(10, 0, 0);
  chassis.add(door);
  const flatNode = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
  flatNode.name = "FlatZeroScale";
  flatNode.scale.set(0, 1, 1);
  scene.add(chassis, flatNode);

  const asset = compileKhrScene(scene, [
    { node: chassis, motion: { mass: 10 }, collider: { meshNode: chassis, convexHull: false } },
    { node: flatNode, collider: { shape: { type: "box", size: [1, 1, 1] } } },
  ]);
  const chassisCol = asset.bodies.find((b) => b.object.name === "Chassis")?.colliders[0];
  assert.ok(chassisCol);
  const buf = extractColliderBuffers(chassisCol, asset);
  assert.ok(buf && typeof buf !== "string");
  for (let i = 0; i < buf.points.length; i += 3) {
    assert.ok(Math.abs(buf.points[i]) <= 0.501, `ChildDoor vertex leaked into Chassis collider: x=${buf.points[i]}`);
  }
  assert.equal(
    asset.bodies.flatMap((b) => b.colliders).some((c) => c.name === "FlatZeroScale"),
    false,
    "Zero-component scale node must not emit a degenerate collider",
  );

  const jScene = new THREE.Scene();
  const a = new THREE.Object3D();
  const b = new THREE.Object3D();
  jScene.add(a, b);
  assert.throws(
    () =>
      compileKhrScene(jScene, [
        { node: a, collider: { shape: { type: "box", size: [1, 1, 1] } } },
        {
          node: b,
          motion: { mass: 1 },
          collider: { shape: { type: "box", size: [1, 1, 1] } },
          joint: { kind: "revolute", connectedNode: a, limits: [{ angularAxes: [0], min: -1, max: 1 }] },
        },
      ]),
    /expects \[min, max\] tuple limits/,
  );
});

test("core 22: compileKhrJointLimits treats stiffness: Infinity as hard lock and compiles point-target soft limits into springDrives", () => {
  const scene = new THREE.Scene();
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(1, 0.5, 1));
  chassis.name = "Chassis";
  const wheel = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.4, 0.4));
  wheel.name = "Wheel";
  wheel.position.set(0, -0.5, 0);
  scene.add(chassis, wheel);

  const asset = compileKhrScene(scene, [
    { node: chassis, motion: { mass: 10 }, collider: { shape: { type: "box", size: [1, 0.5, 1] } } },
    {
      node: wheel,
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.4, 0.4, 0.4] } },
      joint: {
        connectedNode: chassis,
        kind: "generic",
        limits: [
          { linearAxes: [0, 2], min: 0, max: 0, stiffness: Infinity, damping: 0 },
          { angularAxes: [0, 1, 2], min: 0, max: 0 },
          { linearAxes: [1], min: 0, max: 0, stiffness: 500, damping: 20 },
        ],
      },
    },
  ]);

  assert.equal(asset.joints.length, 1);
  assert.equal(asset.joints[0].lockedAxes, 0b111101);
  assert.equal(asset.joints[0].drives.length, 1);
  assert.deepEqual(asset.joints[0].drives[0], {
    type: "linear",
    axis: 1,
    mode: "force",
    positionTarget: 0,
    velocityTarget: 0,
    stiffness: 500,
    damping: 20,
  });

  const bandScene = new THREE.Scene();
  const b1 = new THREE.Object3D();
  const b2 = new THREE.Object3D();
  bandScene.add(b1, b2);
  const warnings = [];
  const origWarn = console.warn;
  console.warn = (...args) => warnings.push(args.join(" "));
  try {
    const bandAsset = compileKhrScene(bandScene, [
      { node: b1, collider: { shape: { type: "box", size: [1, 1, 1] } } },
      {
        node: b2,
        motion: { mass: 1 },
        collider: { shape: { type: "box", size: [1, 1, 1] } },
        joint: {
          connectedNode: b1,
          kind: "generic",
          limits: [{ linearAxes: [1], min: -0.2, max: 0.2, stiffness: 500, damping: 20 }],
        },
      },
    ]);
    assert.equal(bandAsset.joints.length, 0);
  } finally {
    console.warn = origWarn;
  }
  assert.ok(warnings.some((w) => w.includes("soft limits")), `expected soft limits warning, got ${JSON.stringify(warnings)}`);
});

test("core 23: indexed convex GLB preserves triangle order and reverses winding on reflection", async () => {
  const root = new THREE.Scene();
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute([0,0,0, 1,0,0, 0,1,0, 0,0,1], 3));
  geometry.setIndex([0,2,1, 0,1,3, 0,3,2, 1,2,3]);
  const mesh = new THREE.Mesh(geometry, new THREE.MeshBasicMaterial());
  mesh.name = "Tetra";
  mesh.scale.set(-2, 1, 1);
  root.add(mesh);
  const collider = { meshNode: mesh, meshMode: "convexMesh", convexHull: true };
  const asset = await loadKhrGlb(await exportKhrGlb(root, [{ node: mesh, collider }]));
  const item = asset.bodies[0].colliders[0];
  assert.deepEqual(item.data.geometry.extras, { khr3: { meshMode: "convexMesh" } });
  const buffers = extractColliderBuffers(item, asset);
  assert.deepEqual(Array.from(buffers.indices), [0,1,2, 0,3,1, 0,2,3, 1,3,2]);
  assert.equal(buffers.points[3], -2);
  for (const bad of [{ compound: true }, { convexHull: false }, { meshMode: "convexDecomposition" }]) {
    assert.throws(() => compileKhrScene(root, [{ node: mesh, collider: { ...collider, ...bad } }]), /incompatible/);
  }
  mesh.geometry = geometry.toNonIndexed();
  const unindexed = compileKhrScene(root, [{ node: mesh, collider }]);
  assert.match(extractColliderBuffers(unindexed.bodies[0].colliders[0], unindexed), /indexed triangles/);
});

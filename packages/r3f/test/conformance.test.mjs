// Conformance: every official glTF_Physics model, loaded by the GLTFLoader plugin, mounted by
// <KhrGlb /> in Rapier, and checked against its own JSON, the spec and the model's README.
// Six samples are the .glb files in packages/core/test/fixtures. glTF_Physics-9dc61cb.tar.gz holds the
// other three and all of tests/, unmodified. Both match
// https://github.com/eoineoineoin/glTF_Physics commit 9dc61cb3474ff9a51f58d3592f79d5c9e572056a.
import test, { after, before } from "node:test";
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import fs from "node:fs";
import http from "node:http";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { act } from "react";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { useRapier } from "@pinkaphant/react-three-rapier";
import { AnimationMixer, LoopOnce, Quaternion, Texture, Vector3 } from "three";
import { compileDeclarative } from "../../cad/dist/declarative.js";
import { packJsonToGlb, parseGlbJson, readGlb } from "../../core/dist/glb.js";
import { KhrGlb } from "../dist/index.js";
import { createElement, mount, physics, Stepper } from "./helpers/r3f.mjs";

const root = fs.mkdtempSync(path.join(os.tmpdir(), "glTF_Physics-"));
execFileSync("tar", ["-xzf", "glTF_Physics-9dc61cb.tar.gz", "-C", root], { cwd: path.dirname(fileURLToPath(import.meta.url)) });
const fixtures = fileURLToPath(new URL("../../core/test/fixtures/", import.meta.url));
const locate = (name) => {
  const fixture = path.join(fixtures, path.basename(name));
  return name.endsWith(".glb") && fs.existsSync(fixture) ? fixture : path.join(root, name);
};
const sampleFile = (name) => (fs.existsSync(path.join(fixtures, `${name}.glb`)) ? `samples/${name}/${name}.glb` : `samples/${name}/${name}.gltf`);
const KEY = "KHR_physics_rigid_bodies";
const SAMPLES = ["Filtering", "JointTypes", "Materials_Friction", "Materials_Restitution", "MotionProperties",
  "Robot_skinned", "ShapeTypes", "Triggers", "WaterWheel"];

let server, origin;
/** GLBs built by a test, served beside the pinned files. */
const built = new Map();
before(async () => {
  server = http.createServer((req, res) => {
    const name = decodeURIComponent(req.url.slice(1)), file = locate(name);
    if (built.has(name)) return res.end(new Uint8Array(built.get(name)));
    if (!fs.existsSync(file)) return res.writeHead(404).end();
    res.end(fs.readFileSync(file));
  });
  await new Promise((done) => server.listen(0, "127.0.0.1", done));
  origin = `http://127.0.0.1:${server.address().port}/`;
});
after(() => {
  server.close();
  fs.rmSync(root, { recursive: true });
});

const near = (actual, expected, tolerance, label) =>
  assert.ok(Math.abs(actual - expected) <= tolerance, `${label}: ${actual}, expected ${expected} ± ${tolerance}`);
const rot = (body) => new Quaternion().copy(body.rotation());
const physicsOf = (node) => node.extensions?.[KEY] ?? {};

/** Mount a model. `json` is the raw file, so expectations never pass through khr3's own decoder. */
async function open(file) {
  const json = built.has(file) ? parseGlbJson(built.get(file)) : file.endsWith(".glb") ? parseGlbJson(fs.readFileSync(locate(file))) : JSON.parse(fs.readFileSync(locate(file), "utf8"));
  const parents = new Map(json.nodes.flatMap((n, i) => (n.children ?? []).map((c) => [c, i])));
  const motionOwner = (i) => {
    for (let at = i; at !== undefined; at = parents.get(at)) if (physicsOf(json.nodes[at]).motion) return at;
    return undefined;
  };
  const warnings = [], events = [];
  const warn = console.warn, error = console.error;
  console.warn = console.error = (...args) => warnings.push(args.join(" "));
  const restore = () => { console.warn = warn; console.error = error; };
  let world, loaded;
  const Probe = () => ((world = useRapier().world), null);
  const ready = new Promise((done) => (loaded = done));
  const handlers = Object.fromEntries(["onIntersectionEnter", "onIntersectionExit"].map((name) => [name, (e) =>
    events.push({ name, trigger: e.target.colliderObject?.name, other: e.other.rigidBodyObject?.name })]));
  const view = await mount(physics([
    createElement(Stepper),
    createElement(Probe),
    createElement(KhrGlb, {
      src: origin + file,
      onAsset: loaded,
      ...handlers,
      // Node has no image decoder. Physics never reads textures.
      extendLoader: (loader) => loader.register(() => ({ name: "no-textures", loadTexture: async () => new Texture() })),
    }),
  ]));
  let asset;
  const settle = async () => act(async () => {
    asset = await Promise.race([ready, new Promise((_, fail) =>
      setTimeout(() => fail(Error(`${file} did not mount: ${warnings.join(" | ")}`)), 10_000).unref())]);
  });
  await settle().catch(async (reason) => { await view.unmount(); restore(); throw reason; });
  const entry = (i) => asset.nodes.get(i);
  const body = (i) => entry(i).owner.ref.current;
  const collider = (i) => entry(i).owner.ref.current.collider(entry(i).owner.colliders.findIndex((c) => c.index === i));
  const named = (name) => json.nodes.findIndex((n) => n.name === name);
  /** World pose of a node as rendered, so a body that moves without its visuals fails too. */
  const pose = (i) => {
    const { node } = entry(i);
    return { p: node.getWorldPosition(new Vector3()), q: node.getWorldQuaternion(new Quaternion()) };
  };
  return {
    json, asset, world, warnings, events, body, collider, named, pose, motionOwner,
    advance: view.advance,
    close: async () => { await view.unmount(); restore(); },
  };
}

const RULE = { average: "Average", minimum: "Min", maximum: "Max", multiply: "Multiply" };

/** Every body, collider, trigger and joint in the file exists in Rapier with the authored values. */
function checkMounted(m) {
  const { json, world, asset } = m;
  const tables = json.extensions?.[KEY] ?? {};
  const shapes = json.extensions?.KHR_implicit_shapes?.shapes ?? [];
  const nodes = json.nodes.map((n, i) => ({ i, name: n.name ?? `node ${i}`, ...physicsOf(n) }));
  const dynamic = nodes.filter((n) => n.motion);
  const solids = nodes.filter((n) => n.collider), sensors = nodes.filter((n) => n.trigger?.geometry);
  const joints = nodes.filter((n) => n.joint);

  let moving = 0, solidCount = 0, sensorCount = 0;
  world.bodies.forEach((b) => { if (!b.isFixed()) moving++; });
  world.colliders.forEach((c) => (c.isSensor() ? sensorCount++ : solidCount++));
  // An animated static collider needs a body that moves with it.
  const animated = new Set((json.animations ?? []).flatMap(({ channels }) => channels.map(({ target }) => target.node)));
  // Parts of a compound trigger already have a body, the trigger's.
  const parts = new Set(nodes.flatMap((n) => n.trigger?.nodes ?? []));
  const carried = nodes.filter((n) => !n.motion && animated.has(n.i) && !parts.has(n.i) && m.motionOwner(n.i) === undefined);
  assert.equal(moving, dynamic.length + carried.length, "bodies with motion");
  // A file that mixes combine modes may mount a massless copy of a collider for a second rule.
  const modes = (key) => new Set((tables.physicsMaterials ?? []).map((material) => material[key]).filter(Boolean)).size;
  if (modes("frictionCombine") < 2 && modes("restitutionCombine") < 2) assert.equal(solidCount, solids.length, "colliders");
  else assert.ok(solidCount >= solids.length, "colliders");
  assert.equal(sensorCount, sensors.length, "triggers");
  assert.equal(asset.joints.length, joints.length, "joints");
  assert.ok(asset.joints.every((j) => j.ref.current), "every joint is live");

  for (const { i, name, motion } of dynamic) {
    const b = m.body(i);
    if (animated.has(i)) {
      assert.ok(b.isKinematic(), `${name} follows its animation`);
      continue;
    }
    assert.equal(b.isKinematic(), motion.isKinematic === true, `${name} isKinematic`);
    near(b.gravityScale(), motion.gravityFactor ?? 1, 1e-6, `${name} gravityFactor`);
    if (!motion.isKinematic && motion.mass) near(b.mass(), motion.mass, 1e-4 * motion.mass, `${name} mass`);
    for (const [key, read] of [["linearVelocity", b.linvel()], ["angularVelocity", b.angvel()]]) {
      const want = new Vector3(...(motion[key] ?? [0, 0, 0])).applyQuaternion(rot(b));
      assert.ok(want.distanceTo(read) < 1e-4, `${name} ${key} starts in node space`);
    }
    const { scale } = m.asset.nodes.get(i).owner;
    if (motion.centerOfMass && !motion.isKinematic) {
      const want = new Vector3(...motion.centerOfMass).multiply(scale);
      assert.ok(want.distanceTo(b.localCom()) < 1e-4, `${name} centerOfMass`);
    }
  }
  const byNode = new Map();
  for (const owner of asset.bodies) {
    const b = owner.ref.current;
    owner.colliders.forEach((item, k) => byNode.set(`${item.index}:${item.sensor}`, b.collider(k)));
  }
  for (const { i, name, collider } of solids) {
    const c = byNode.get(`${i}:false`);
    assert.ok(c, `${name} collider`);
    const material = tables.physicsMaterials?.[collider.physicsMaterial];
    if (material) {
      near(c.friction(), material.dynamicFriction ?? 0.6, 1e-6, `${name} friction`);
      near(c.restitution(), material.restitution ?? 0, 1e-6, `${name} restitution`);
      for (const [key, got] of [["frictionCombine", c.frictionCombineRule()], ["restitutionCombine", c.restitutionCombineRule()]]) {
        assert.equal(got, RAPIER.CoefficientCombineRule[RULE[material[key] ?? "average"]], `${name} ${key}`);
      }
    }
    const shape = shapes[collider.geometry.shape];
    if (shape?.type === "box") {
      const want = new Vector3(...(shape.box?.size ?? [1, 1, 1])).multiply(m.asset.nodes.get(i).node.getWorldScale(new Vector3())).multiplyScalar(0.5);
      want.set(...want.toArray().map(Math.abs)).subScalar(shape.extras?.khr3?.borderRadius ?? 0);
      assert.ok(want.distanceTo(c.halfExtents()) < 1e-4, `${name} box size`);
    }
  }
}

/** Signed joint coordinates from the spec's "Joint Limit Metrics" appendix. */
function metrics(m, i) {
  const { connectedNode, joint } = physicsOf(m.json.nodes[i]).joint;
  const a = m.pose(i), b = m.pose(connectedNode);
  const inv = a.q.clone().invert();
  const linear = b.p.sub(a.p).applyQuaternion(inv).toArray();
  const q = inv.multiply(b.q);
  if (q.w < 0) q.set(-q.x, -q.y, -q.z, -q.w);
  const v = [q.x, q.y, q.z];
  const wrap = (x) => Math.atan2(Math.sin(x), Math.cos(x));
  const angular = v.map((x) => wrap(2 * Math.atan2(x, q.w)));
  // Past a half turn about a hinge, atan2 magnifies the tiny error on its locked axes. Limits use asin.
  const limited = v.map((x) => 2 * Math.asin(Math.max(-1, Math.min(1, x))));
  return {
    definition: m.json.extensions[KEY].physicsJoints[joint], linear, angular,
    of({ linearAxes, angularAxes }) {
      const axes = linearAxes ?? angularAxes, values = linearAxes ? linear : limited;
      if (axes.length === 1) return values[axes[0]];
      if (linearAxes) return Math.hypot(...axes.map((x) => linear[x]));
      if (axes.length === 3) return 2 * Math.acos(Math.min(1, q.w));
      const free = [0, 1, 2].find((x) => !axes.includes(x));
      const e = new Vector3().setComponent(free, 1);
      return e.angleTo(e.clone().applyQuaternion(q));
    },
  };
}

/** Hard limits hold within solver tolerance. Soft limits may be exceeded, by at most `soft`. */
function checkLimits(m, { linear = 0.02, angular = 0.06, soft = 0.1 } = {}) {
  m.json.nodes.forEach((node, i) => {
    if (!physicsOf(node).joint) return;
    const at = metrics(m, i);
    for (const limit of at.definition.limits ?? []) {
      const value = at.of(limit);
      const slack = limit.stiffness !== undefined ? soft : limit.linearAxes ? linear : angular;
      const label = `${node.name ?? i} ${JSON.stringify(limit)} at ${value}`;
      if (limit.max !== undefined) assert.ok(value <= limit.max + slack, label);
      if (limit.min !== undefined) assert.ok(value >= limit.min - slack, label);
    }
  });
}

function model(file, title, check, build) {
  test(`${file.replace(/^(samples|tests)\//, "").replace(/.*\//, "").replace(/\.gl(b|tf)$/, "")}: ${title}`, async () => {
    if (build) built.set(file, await build());
    if (build && process.env.KHR3_GLB_DIR) fs.writeFileSync(path.join(process.env.KHR3_GLB_DIR, `${file}.glb`), new Uint8Array(built.get(file)));
    const m = await open(file);
    try {
      checkMounted(m);
      await check(m);
      checkLimits(m);
      assert.deepEqual(m.warnings, [], "no warnings");
    } finally {
      await m.close();
    }
  });
}
const sample = (name, title, check) => model(sampleFile(name), title, check);
const unit = (group, n, title, check) =>
  model(`tests/RigidBodies_${group}/RigidBodies_${group}_${String(n).padStart(2, "0")}.gltf`, title, check);
const y = (m, i) => m.body(i).translation().y;

test("the pinned set holds every official model and each one is checked here", () => {
  const source = fs.readFileSync(fileURLToPath(import.meta.url), "utf8");
  for (const name of SAMPLES) assert.ok(fs.existsSync(locate(sampleFile(name))), name);
  const listed = JSON.parse(fs.readFileSync(path.join(root, "samples/samplelist.json"))).map((s) => s.asset.split("/").at(-2));
  assert.deepEqual(listed.sort(), SAMPLES);
  for (const name of SAMPLES) assert.ok(source.includes(`sample("${name}"`), name);
  const count = Object.fromEntries(fs.readdirSync(path.join(root, "tests")).map((d) =>
    [d.replace("RigidBodies_", ""), fs.readdirSync(path.join(root, "tests", d)).filter((f) => f.endsWith(".gltf")).length]));
  assert.deepEqual(count, { ColliderTypeMatrix: 36, CollisionFilter: 4, Joint: 11, Materials: 3, MotionProperties: 8 });
});

// ---- samples/ ----

sample("Filtering", "each pair collides only when both filters allow it", async (m) => {
  await m.advance(240);
  const at = (name) => y(m, m.named(name));
  near(at("DynamicGreen"), 3.204, 0.03, "green rests on its static green box");
  near(at("DynamicBlue"), 0.652, 0.03, "blue passes the static green box and rests on the ground");
  near(at("DynamicGreen.001"), 0.652, 0.03, "green passes the static blue box and rests on the ground");
  assert.ok(m.pose(m.named("DynamicChildGreen")).p.y > 2.704, "compound's green child is held above the static green box");
  assert.ok(m.pose(m.named("DynamicChildBlue")).p.y < 2.204, "compound's blue child hangs through it");
});

sample("JointTypes", "every limit holds throughout and both drives reach their targets", async (m) => {
  const pin = m.json.nodes.findIndex((n) => physicsOf(n).joint?.joint === 8);
  const slider = m.json.nodes.findIndex((n) => physicsOf(n).joint?.joint === 9);
  let before = 0, speed = 0;
  for (let i = 0; i < 30; i++) {
    await m.advance(8);
    before = metrics(m, pin).angular[2];
    await m.advance(1);
    speed = (metrics(m, pin).angular[2] - before) * 60;
    checkLimits(m);
  }
  near(speed, -1.57, 0.15, "velocity drive");
  await m.advance(900);
  // At rest the spring carries the 1 kg box: 10 (1.2 - x) = 9.81.
  near(metrics(m, slider).linear[1], 1.2 - 0.981, 0.03, "position drive");
});

sample("Materials_Friction", "soap slides further than honeycomb down the same slope", async (m) => {
  const names = ["HoneyCombWalls", "Soap2.001"].map(m.named);
  await m.advance(45);
  const landed = names.map((i) => m.pose(i).p);
  await m.advance(45);
  const [honey, soap] = names.map((i, k) => m.pose(i).p.distanceTo(landed[k]));
  assert.ok(soap > 1.2 * honey, `soap ${soap}, honeycomb ${honey}`);
});

sample("Materials_Restitution", "the basketball rebounds and the bowling ball does not", async (m) => {
  const peak = async (name, radius) => {
    const i = m.named(name), floor = 0.0287 + radius;
    return { i, floor, top: 0, bounced: false };
  };
  const balls = [await peak("Basketball", 0.1182), await peak("Bowlingball", 0.1088)];
  for (let f = 0; f < 120; f++) {
    await m.advance(1);
    for (const b of balls) {
      const h = y(m, b.i) - b.floor;
      if (h < 0.06) b.bounced = true;
      else if (b.bounced) b.top = Math.max(b.top, h);
    }
  }
  const drop = 1.5 - balls[0].floor;
  assert.ok(balls[0].top > 0.75 * drop && balls[0].top < 1.02 * drop, `basketball rebound ${balls[0].top} of ${drop}`);
  assert.ok(balls[1].top < 0.15 * drop, `bowling ball rebound ${balls[1].top}`);
});

sample("MotionProperties", "gravity factor, centre of mass and infinite mass and inertia take effect", async (m) => {
  const balloon = m.named("Balloon_GravityFactor"), wheel = m.named("Wheel_InfiniteMassFiniteInertia");
  const box = m.named("InfInertiaBox"), toy = m.named("WobbyToy_ModifiedCOM");
  const start = { balloon: y(m, balloon), wheel: m.pose(wheel).p, box: rot(m.body(box)) };
  let upright = -1;
  for (let i = 0; i < 48; i++) {
    await m.advance(5);
    upright = Math.max(upright, new Vector3(0, 1, 0).applyQuaternion(rot(m.body(toy))).y);
  }
  assert.ok(y(m, balloon) > start.balloon + 1, "negative gravityFactor rises");
  assert.ok(m.pose(wheel).p.distanceTo(start.wheel) < 1e-5, "infinite mass does not translate");
  assert.ok(rot(m.body(box)).angleTo(start.box) < 1e-4, "infinite inertia does not rotate");
  assert.ok(upright > 0.98, `low centre of mass rights the toy (${upright})`);
  // The wheel's two zero moments are infinite. It may turn about its own Y axis only.
  m.body(wheel).applyTorqueImpulse(new Vector3(0.05, 0.05, 0.05), true);
  await m.advance(5);
  const spin = new Vector3().copy(m.body(wheel).angvel());
  const axis = new Vector3(0, 1, 0).applyQuaternion(rot(m.body(wheel)));
  assert.ok(Math.abs(spin.dot(axis)) > 1e-3 && spin.cross(axis).length() < 1e-3, "finite inertia turns about one axis");
});

sample("Robot_skinned", "the motors walk it, soft limits hold its head, and the skin follows the bodies", async (m) => {
  const torso = m.named("Robot_Robot_Body_RB"), head = m.named("Robot_Robot_Head");
  let skin;
  m.asset.scene.parent.traverse((o) => { if (o.isSkinnedMesh) skin = o; });
  assert.ok(skin, "skinned mesh is mounted");
  const bones = skin.skeleton.bones;
  assert.equal(bones.length, 2);
  for (const [k, owner] of [torso, head].entries()) {
    assert.ok(bones[k] === m.asset.nodes.get(15 + k).node, `bone ${k} is the mounted node`);
    assert.ok(m.asset.nodes.get(15 + k).owner === m.asset.nodes.get(owner).owner, `bone ${k} rides its body`);
  }
  const start = m.pose(torso).p;
  const driver = m.json.nodes.findIndex((n) => physicsOf(n).joint?.joint === 0);
  let turned = 0, last = metrics(m, driver).angular[0], lean = 0;
  for (let i = 0; i < 120; i++) {
    await m.advance(3);
    const now = metrics(m, driver).angular[0];
    turned += Math.atan2(Math.sin(now - last), Math.cos(now - last));
    last = now;
    lean = Math.max(lean, new Vector3(0, 1, 0).angleTo(new Vector3(0, 1, 0).applyQuaternion(rot(m.body(head)).multiply(rot(m.body(torso)).invert()))));
    if (i % 10 === 9) checkLimits(m, { soft: 0.5 });
  }
  near(turned / 6, -2, 0.4, "leg motor speed");
  assert.ok(lean < 0.5, `soft limits keep the head up (${lean})`);
  const moved = m.pose(torso).p.sub(start);
  assert.ok(Math.hypot(moved.x, moved.z) > 0.01, `it walks (${moved.toArray()})`);
  assert.ok(new Vector3(0, 1, 0).applyQuaternion(rot(m.body(torso))).y > 0.8, "it stays upright");
});

sample("ShapeTypes", "every shape type lands on the static mesh, and headlights are triggers", async (m) => {
  const { ShapeType } = RAPIER;
  const want = {
    DynamicBox: ShapeType.Cuboid, DynamicCapsule: ShapeType.Capsule, DynamicCylinder: ShapeType.Cylinder,
    DynamicSphere: ShapeType.Ball, DynamicConvex: ShapeType.ConvexPolyhedron, DynamicMesh: ShapeType.TriMesh,
    DynamicCone: ShapeType.TaperedCylinder, DynamicTaperedCapsule: ShapeType.TaperedCapsule,
  };
  for (const [name, type] of Object.entries(want)) assert.equal(m.body(m.named(name)).collider(0).shapeType(), type, name);
  const touched = new Set();
  const mesh = m.body(m.named("StaticMesh")).handle;
  const names = [...Object.keys(want), "DynamicCompound"];
  for (let i = 0; i < 90; i++) {
    await m.advance(1);
    for (const name of names) {
      const b = m.body(m.named(name));
      for (let k = 0; k < b.numColliders(); k++) m.world.contactPairsWith(b.collider(k), (o) => {
        m.world.contactPair(b.collider(k), o, (c) => { if (c.numContacts() > 0 && o.parent().handle === mesh) touched.add(name); });
      });
    }
  }
  // The second-row shapes may land on the first row instead of the mesh.
  for (const name of names.filter((n) => n !== "DynamicCone" && n !== "DynamicTaperedCapsule")) assert.ok(touched.has(name), `${name} lands on the mesh`);
});

sample("Triggers", "the falling cube enters all three triggers and is never held by them", async (m) => {
  await m.advance(150);
  const entered = new Set(m.events.filter((e) => e.name === "onIntersectionEnter").map((e) => e.trigger));
  assert.deepEqual([...entered].sort(), ["ChildA", "ChildB", "Standalone"]);
  assert.ok(m.events.every((e) => e.other === "Cube"), "only the cube sets them off");
  const floor = m.body(m.named("Floor")).collider(0), cube = m.body(m.named("Cube")).collider(0);
  let rests = false;
  m.world.contactPair(cube, floor, (c) => { rests = c.numContacts() > 0; });
  assert.ok(rests, "the cube reaches the floor");
});

sample("WaterWheel", "the screw turns at its set speed and the machine holds together", async (m) => {
  const screw = m.named("ArchimedesScrew_Insert.001"), wheel = m.named("WaterWheel");
  const balls = m.json.nodes.flatMap((n, i) => (n.name?.startsWith("GeoSphere") ? [i] : []));
  assert.equal(balls.length, 10);
  const start = balls.map((i) => m.pose(i).p), first = rot(m.body(wheel));
  let turned = 0;
  for (let i = 0; i < 40; i++) {
    await m.advance(6);
    turned = Math.max(turned, rot(m.body(wheel)).angleTo(first));
    near(m.body(screw).angvel().y, 6, 1e-4, "screw speed");
    checkLimits(m);
  }
  assert.ok(turned > 0.02, `falling balls turn the wheel (${turned})`);
  assert.ok(balls.every((i) => m.pose(i).p.y > -0.02), "no ball falls through the floor");
  assert.ok(balls.some((i, k) => m.pose(i).p.distanceTo(start[k]) > 0.05), "balls roll along the track");
});

// ---- tests/ ----

const KINDS = ["sphere", "box", "capsule", "cylinder", "convex hull", "triangle mesh"];
for (let n = 0; n < 36; n++) {
  unit("ColliderTypeMatrix", n, `${KINDS[n % 6]} is held up by a static ${KINDS[Math.floor(n / 6)]}`, async (m) => {
    let held = false;
    const [fixed, moving] = [0, 1].map((i) => m.body(i).collider(0));
    for (let i = 0; i < 20; i++) {
      await m.advance(6);
      m.world.contactPair(fixed, moving, (c) => { held ||= c.numContacts() > 0; });
      // The lowest static surface is the box top at y = -0.5, and the mesh's origin is on its own base.
      assert.ok(y(m, 1) > -0.53, `falls through (${y(m, 1)})`);
    }
    assert.ok(held, "touches the static collider");
  });
}

for (const [n, title] of [[0, "collideWithSystems"], [1, "notCollideWithSystems"]]) {
  unit("CollisionFilter", n, title, async (m) => {
    await m.advance(150);
    near(y(m, 0), 1, 0.03, "the allowed sphere rests");
    assert.ok(y(m, 1) < -3, "the filtered sphere falls through");
  });
}
for (const [n, title] of [[2, "collideWithSystems per collider"], [3, "notCollideWithSystems per collider"]]) {
  unit("CollisionFilter", n, title, async (m) => {
    await m.advance(150);
    near(y(m, 0), 1.5, 0.03, "rests on its lower box");
    near(y(m, 3), -0.5, 0.03, "sinks until its upper box rests");
  });
}

for (const [n, title, check] of [
  [0, "fixed"], [1, "ball and socket"], [2, "hinge about X"], [3, "hinge about Y"], [4, "hinge about Z"],
  [5, "prismatic"],
  [6, "prismatic with collision enabled stops at the other body", (m) => near(m.pose(3).p.length(), 1, 0.03, "distance")],
  [7, "3D distance limit", (m) => near(metrics(m, 1).of({ linearAxes: [0, 1, 2] }), 1, 0.03, "hangs at max")],
  [8, "revolute with offset centre of mass", (m) => assert.ok(Math.abs(metrics(m, 1).angular[0]) > 0.1, "it swings")],
  [9, "velocity drive", async (m) => {
    const a = metrics(m, 1).angular[0];
    await m.advance(6);
    near(Math.atan2(Math.sin(metrics(m, 1).angular[0] - a), Math.cos(metrics(m, 1).angular[0] - a)) * 10, Math.PI / 2, 0.05, "speed");
  }],
  // Acceleration mode: 100 (2 - x) = 9.81.
  [10, "position drive", (m) => near(metrics(m, 1).linear[1], 2 - 0.0981, 0.03, "target")],
]) {
  unit("Joint", n, title, async (m) => {
    for (let i = 0; i < 20; i++) {
      await m.advance(6);
      checkLimits(m);
    }
    if (n >= 9) await m.advance(900); // let the lightly damped drives settle
    await check?.(m);
  });
}

for (const [n, title] of [[0, "the higher restitution bounces higher"], [1, "maximum bounces, minimum does not"]]) {
  unit("Materials", n, title, async (m) => {
    const top = [0, 0], hit = [false, false];
    for (let f = 0; f < 120; f++) {
      await m.advance(1);
      for (const i of [0, 1]) {
        if (y(m, i) < 1.15) hit[i] = true;
        else if (hit[i]) top[i] = Math.max(top[i], y(m, i) - 1);
      }
    }
    // From 4 m: e = 1 returns to 4 m, e = 0.5 to 1 m, e = 0 stays down.
    const want = n === 0 ? [1, 4] : [0, 1];
    for (const i of [0, 1]) near(top[i], want[i], n === 0 && i ? 0.5 : 0.25, `rebound ${i}`);
  });
}
unit("Materials", 2, "the frictionless box slides and the high-friction box stays", async (m) => {
  const start = [0, 1].map((i) => m.pose(i).p);
  await m.advance(60);
  const [slippery, rough] = [0, 1].map((i) => m.pose(i).p.distanceTo(start[i]));
  assert.ok(slippery > 1, `slides ${slippery}`);
  assert.ok(rough < 0.05, `stays ${rough}`);
});

for (const [n, title, linear, angular] of [
  [0, "gravityFactor 0", [0, 0, 0], [0, 0, 0]], [1, "linear X", [1, 0, 0], [0, 0, 0]], [2, "angular X", [0, 0, 0], [1, 0, 0]],
  [3, "linear Z", [0, 0, 1], [0, 0, 0]], [4, "angular Z", [0, 0, 0], [0, 0, 1]],
]) {
  unit("MotionProperties", n, title, async (m) => {
    const i = m.json.nodes.findIndex((node) => physicsOf(node).motion), start = m.pose(i);
    await m.advance(60);
    const end = m.pose(i);
    assert.ok(end.p.sub(start.p).distanceTo(new Vector3(...linear).applyQuaternion(start.q)) < 0.01, "moves at its velocity");
    const turn = new Quaternion().setFromAxisAngle(new Vector3(...angular), Math.hypot(...angular));
    assert.ok(end.q.angleTo(start.q.clone().multiply(turn)) < 0.01, "turns at its velocity");
  });
}
unit("MotionProperties", 5, "a kinematic body ignores gravity and contact", async (m) => {
  const start = m.pose(1);
  await m.advance(60);
  assert.ok(m.pose(1).p.distanceTo(start.p) < 1e-6 && m.pose(1).q.angleTo(start.q) < 1e-6);
});
unit("MotionProperties", 6, "the 100 kg box throws its target faster than the 1 kg box", async (m) => {
  await m.advance(60);
  const [light, heavy] = [2, 3].map((i) => m.body(i).linvel().x);
  near(light, 2.5, 0.2, "equal masses share momentum");
  near(heavy, 5, 0.3, "the heavy box keeps its speed");
});
unit("MotionProperties", 7, "zero inertia means infinite: it lands off-centre without turning", async (m) => {
  await m.advance(120);
  near(y(m, 1), 1, 0.03, "rests on the static box");
  assert.ok(m.pose(1).q.angleTo(new Quaternion()) < 1e-4);
});

// ---- spec sections no official model covers ----

const ext = (physics) => ({ extensions: { [KEY]: physics } });
const shape = (i, rest) => ({ geometry: { shape: i }, ...rest });
model("spec sections", "planes, signed and zero scale, compound triggers and contacts between joined bodies", async (m) => {
  const half = m.collider(m.named("Mirrored")).halfExtents();
  assert.ok(new Vector3(0.5, 1, 1.5).distanceTo(half) < 1e-5, "a negative scale sizes the box by its absolute value");
  const pair = ["Upper", "Lower"].map((name) => m.collider(m.named(name)));
  let squashed = 0;
  for (let i = 0; i < 30; i++) {
    await m.advance(5);
    m.world.contactPair(...pair, (c) => { squashed += c.numContacts(); });
  }
  near(y(m, m.named("Ball")), 1.5, 0.03, "the ball rests on the finite plane");
  near(y(m, m.named("FarBall")), 0.5, 0.03, "past its edge a ball rests on the infinite plane");
  near(y(m, m.named("Egg")), 0.25, 0.03, "a flattened sphere rests on its short axis");
  const entered = m.events.filter((e) => e.name === "onIntersectionEnter");
  assert.deepEqual(new Set(entered.map((e) => `${e.trigger}:${e.other}`)), new Set(["Zone:FarBall"]), "the parts of a compound trigger report as one");
  assert.equal(squashed, 0, "joined bodies do not collide by default");
}, () => packJsonToGlb({
  asset: { version: "2.0" }, scene: 0, scenes: [{ nodes: [0, 1, 2, 3, 4, 5, 6, 7, 10, 12] }],
  extensionsUsed: [KEY, "KHR_implicit_shapes"], extensionsRequired: [KEY, "KHR_implicit_shapes"],
  nodes: [
    { name: "Ground", ...ext({ collider: shape(0) }) },
    { name: "Shelf", translation: [0, 1, 0], ...ext({ collider: shape(1) }) },
    { name: "Ball", translation: [0, 2.5, 0], ...ext({ motion: {}, collider: shape(2) }) },
    { name: "FarBall", translation: [9, 2.5, 0], ...ext({ motion: {}, collider: shape(2) }) },
    { name: "Egg", translation: [20, 1, 0], scale: [1, 0.5, 1], ...ext({ motion: {}, collider: shape(2) }) },
    { name: "Mirrored", translation: [-9, 4, 0], scale: [1, -2, 3], ...ext({ collider: shape(3) }) },
    { name: "Off", translation: [9, 2, 0], scale: [0, 0, 0] },
    { name: "Zone", translation: [9, 1.3, 0], children: [8, 9], ...ext({ trigger: { nodes: [8, 9] } }) },
    { name: "PartA", translation: [-0.2, 0, 0], ...ext({ trigger: shape(4) }) },
    { name: "PartB", translation: [0.2, 0, 0], ...ext({ trigger: shape(4) }) },
    { name: "Upper", translation: [-20, 5, 0], children: [11], ...ext({ collider: shape(3) }) },
    { translation: [0, -0.4, 0], ...ext({ joint: { joint: 0, connectedNode: 12 } }) },
    { name: "Lower", translation: [-20, 4.6, 0], ...ext({ motion: {}, collider: shape(3) }) },
  ],
  extensions: {
    [KEY]: { physicsJoints: [{ limits: [{ linearAxes: [0, 1, 2], max: 0 }, { angularAxes: [0, 1, 2], max: 0 }] }] },
    KHR_implicit_shapes: { shapes: [
      { type: "plane" }, { type: "plane", plane: { sizeX: 4, sizeZ: 4 } }, { type: "sphere" }, { type: "box" },
      { type: "box", box: { size: [0.6, 0.2, 0.6] } },
    ] },
  },
}));

const scene = (nodes, tables, shapes) => packJsonToGlb({
  asset: { version: "2.0" }, scene: 0,
  scenes: [{ nodes: nodes.map((_, i) => i).filter((i) => !nodes.some((n) => n.children?.includes(i))) }],
  extensionsUsed: [KEY, "KHR_implicit_shapes"], nodes,
  extensions: { [KEY]: tables, KHR_implicit_shapes: { shapes } },
});
const LIMITS = {
  // name: [limits, motion, where the body starts from its anchor, drives]
  "2D distance": [[{ linearAxes: [0, 2], max: 0.5 }, { angularAxes: [0, 1, 2], min: 0, max: 0 }], { linearVelocity: [3, 0.3, 2], gravityFactor: 0 }, [0, 0, 0]],
  "2D minimum": [[{ linearAxes: [0, 2], min: 0.5, max: 1 }], { linearVelocity: [-2, 0, 0.4], gravityFactor: 0 }, [0.8, 0, 0]],
  "3D range": [[{ linearAxes: [0, 1, 2], min: 1, max: 1.5 }], { linearVelocity: [0, 3, 0.2] }, [0, -1.2, 0]],
  cone: [[{ linearAxes: [0, 1, 2], max: 0 }, { angularAxes: [0, 2], max: 0.4 }], { angularVelocity: [3, 2, 1], gravityFactor: 0 }, [0, 0, 0]],
  "cone minimum": [[{ linearAxes: [0, 1, 2], max: 0 }, { angularAxes: [0, 2], min: 0.2, max: 0.6 }], { angularVelocity: [-1, 2, 0], gravityFactor: 0 }, [0, 0, 0], [0.19, 0, 0, 0.982]],
  "3D angle": [[{ linearAxes: [0, 1, 2], max: 0 }, { angularAxes: [0, 1, 2], max: 0.3 }], { angularVelocity: [2, 3, 1], gravityFactor: 0 }, [0, 0, 0]],
};
model("joint limits", "distance, cone and angle limits hold on two and three axes", async (m) => {
  const names = Object.keys(LIMITS), reached = new Map();
  for (let f = 0; f < 60; f++) {
    await m.advance(4);
    checkLimits(m, { linear: 0.03, angular: 0.05 });
    names.forEach((name, k) => {
      const at = metrics(m, 3 * k + 1);
      const value = at.of(at.definition.limits.find((l) => l.max !== 0));
      const [lo, hi] = reached.get(name) ?? [Infinity, -Infinity];
      reached.set(name, [Math.min(lo, value), Math.max(hi, value)]);
    });
  }
  names.forEach((name) => {
    const { min, max } = LIMITS[name][0].find((l) => l.max !== 0), [lo, hi] = reached.get(name);
    if (min) assert.ok(lo < min + 0.05, `${name} reaches its minimum (${lo})`);
    else assert.ok(hi > max - 0.05, `${name} reaches its maximum (${hi})`);
  });
  near(metrics(m, 1).linear[1], 1.2, 0.05, "the free axis of a 2D distance limit is untouched");
}, () => scene(Object.keys(LIMITS).flatMap((name, k) => {
  const [, motion, at, rotation] = LIMITS[name], x = k * 10;
  return [
    { name: `${name} post`, translation: [x, 0, 0], children: [3 * k + 1], ...ext({ collider: shape(0) }) },
    { name: `${name} anchor`, ...ext({ joint: { joint: k, connectedNode: 3 * k + 2 } }) },
    { name, translation: [x + at[0], at[1], at[2]], ...(rotation && { rotation }), ...ext({ motion: { mass: 1, ...motion }, collider: shape(0) }) },
  ];
}), { physicsJoints: Object.values(LIMITS).map(([limits]) => ({ limits })) }, [{ type: "box", box: { size: [0.2, 0.3, 0.2] } }]));

model("soft joint limits", "springs on any number of axes settle where stiffness balances the load", async (m) => {
  await m.advance(600);
  const g = 9.81;
  near(metrics(m, 1).linear[1], -(0.1 + g / 200), 0.005, "1D");
  near(metrics(m, 4).of({ linearAxes: [1, 2] }), 0.1 + g / 200, 0.005, "2D");
  near(metrics(m, 7).of({ linearAxes: [0, 1, 2] }), 0.1 + g / 200, 0.005, "3D");
  // The drive pulls to -0.3 with 50 N/m. The limit pushes back past -0.1 with 200 N/m.
  near(metrics(m, 10).linear[1], -(200 * 0.1 + 50 * 0.3 + g) / 250, 0.005, "a drive and a soft limit on one axis add up");
}, () => scene([[[1]], [[1, 2]], [[0, 1, 2]], [[1]]].flatMap((_, k) => [
  { name: `post ${k}`, translation: [k * 5, 0, 0], children: [3 * k + 1], ...ext({ collider: shape(0) }) },
  { name: `anchor ${k}`, ...ext({ joint: { joint: k, connectedNode: 3 * k + 2 } }) },
  { name: `load ${k}`, translation: [k * 5, 0, 0], ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
]), { physicsJoints: [[1], [1, 2], [0, 1, 2], [1]].map((linearAxes, k) => ({
  limits: [
    { linearAxes, min: linearAxes.length === 1 ? -0.1 : 0, max: 0.1, stiffness: 200, damping: 20 },
    { angularAxes: [0, 1, 2], min: 0, max: 0 },
    ...(k === 1 ? [{ linearAxes: [0], min: 0, max: 0 }] : k === 2 ? [] : [{ linearAxes: [0, 2], min: 0, max: 0 }]),
  ],
  ...(k === 3 && { drives: [{ type: "linear", mode: "force", axis: 1, positionTarget: -0.3, stiffness: 50, damping: 5 }] }),
})) }, [{ type: "box", box: { size: [0.2, 0.2, 0.2] } }]));

model("idle drive", "a drive without stiffness or damping applies no force", async (m) => {
  await m.advance(60);
  near(metrics(m, 1).linear[1], -9.81 / 2, 0.15, "falls freely along its axis");
}, () => scene([
  { name: "post", children: [1], ...ext({ collider: shape(0) }) },
  { name: "anchor", ...ext({ joint: { joint: 0, connectedNode: 2 } }) },
  { name: "load", ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
], { physicsJoints: [{
  limits: [{ linearAxes: [0, 2], min: 0, max: 0 }, { angularAxes: [0, 1, 2], min: 0, max: 0 }],
  drives: [{ type: "linear", mode: "force", axis: 1, positionTarget: 1, velocityTarget: 1 }],
}] }, [{ type: "box" }]));

model("distance and drive", "a drive keeps its own axis beside a distance limit", async (m) => {
  await m.advance(600);
  const [x, y] = metrics(m, 1).linear;
  near(x, 1, 0.02, "driven along X");
  near(y, 0.5, 0.02, "undriven along Y");
}, () => scene([
  { name: "post", children: [1], ...ext({ collider: shape(0) }) },
  { name: "anchor", ...ext({ joint: { joint: 0, connectedNode: 2 } }) },
  { name: "load", translation: [0, 0.5, 0], ...ext({ motion: { mass: 1, gravityFactor: 0 }, collider: shape(0) }) },
], { physicsJoints: [{
  limits: [{ linearAxes: [0, 1, 2], max: 10 }, { angularAxes: [0, 1, 2], max: 0 }],
  drives: [{ type: "linear", mode: "force", axis: 0, positionTarget: 1, stiffness: 50, damping: 10 }],
}] }, [{ type: "box", box: { size: [0.1, 0.1, 0.1] } }]));

model("compound trigger filter", "the parts of a compound trigger keep their own filter", async (m) => {
  await m.advance(90);
  assert.deepEqual(new Set(m.events.map((e) => e.other)), new Set(["seen"]));
}, () => scene([
  { name: "Zone", children: [1], ...ext({ trigger: { nodes: [1] } }) },
  { name: "Part", ...ext({ trigger: shape(0, { collisionFilter: 0 }) }) },
  { name: "seen", translation: [-1, 2, 0], ...ext({ motion: {}, collider: shape(1, { collisionFilter: 1 }) }) },
  { name: "ignored", translation: [1, 2, 0], ...ext({ motion: {}, collider: shape(1, { collisionFilter: 2 }) }) },
], { collisionFilters: [{ collideWithSystems: ["a"] }, { collisionSystems: ["a"] }, { collisionSystems: ["b"] }] },
[{ type: "box", box: { size: [5, 0.5, 5] } }, { type: "sphere", sphere: { radius: 0.2 } }]));

model("mirrored taper", "a negative Y scale swaps the ends of a tapered shape", async (m) => {
  await m.advance(1); // Rapier places a fixed body's colliders on its first step.
  for (const name of ["capsule", "cylinder"]) {
    const c = m.collider(m.named(name));
    const upright = new Vector3(0, 1, 0).applyQuaternion(new Quaternion().copy(c.rotation())).y > 0;
    near(upright ? c.shape.radiusTop : c.shape.radiusBottom, 0.5, 1e-6, `${name} upper end`);
    near(upright ? c.shape.radiusBottom : c.shape.radiusTop, 0.25, 1e-6, `${name} lower end`);
  }
}, () => scene(["capsule", "cylinder"].map((name, k) => ({ name, translation: [k * 3, 0, 0], scale: [1, -1, 1], ...ext({ collider: shape(k) }) })), {},
  ["capsule", "cylinder"].map((type) => ({ type, [type]: { height: 1, radiusBottom: 0.5, radiusTop: 0.25 } }))));

model("combine modes", "average beats minimum, which beats maximum, which beats multiply", async (m) => {
  const top = [0, 0, 0], hit = [false, false, false];
  for (let f = 0; f < 110; f++) {
    await m.advance(1);
    for (const i of [0, 1, 2]) {
      if (y(m, i + 1) < 1.15) hit[i] = true;
      else if (hit[i]) top[i] = Math.max(top[i], y(m, i + 1) - 1);
    }
  }
  // From 4 m onto a floor with restitution 1 and "maximum": a rebound of 4 e^2.
  near(top[0], 1, 0.2, "average of 0 and 1");
  near(top[1], 0, 0.1, "minimum of 0 and 1");
  near(top[2], 4, 0.5, "maximum of 0.5 and 1, over multiply");
}, () => scene([
  { name: "Floor", translation: [0, -0.5, 0], ...ext({ collider: shape(0, { physicsMaterial: 0, collisionFilter: 0 }) }) },
  ...["average", "minimum", "multiply"].map((name, k) => ({ name, translation: [k * 4 - 4, 5, 0],
    ...ext({ motion: { mass: 1 }, collider: shape(1, { physicsMaterial: k + 1, collisionFilter: 1 }) }) })),
], {
  physicsMaterials: [[1, "maximum"], [0, "average"], [0, "minimum"], [0.5, "multiply"]].map(([restitution, restitutionCombine]) => ({ restitution, restitutionCombine })),
  collisionFilters: [{ collisionSystems: ["floor"] }, { collisionSystems: ["ball"], collideWithSystems: ["floor"] }],
}, [{ type: "box", box: { size: [20, 1, 20] } }, { type: "sphere", sphere: { radius: 1 } }]));

// ---- UPSTREAM tests need pinkAphant's Rapier or Parry. They stay red until a new build is installed. ----

const TILT = Math.atan(0.5), tilted = [0, 0, Math.sin(TILT / 2), Math.cos(TILT / 2)];
model("UPSTREAM static friction", "a box at rest on a slope holds by static friction, above its dynamic friction", async (m) => {
  const i = m.named("box"), start = m.pose(i).p;
  await m.advance(120);
  const slid = m.pose(i).p.distanceTo(start);
  assert.ok(slid < 0.05, `static 0.9 holds on a slope of 0.5, but it slid ${slid} m`);
}, () => scene([
  { name: "slope", rotation: tilted, ...ext({ collider: shape(0, { physicsMaterial: 0 }) }) },
  { name: "box", rotation: tilted, translation: [-0.6 * Math.sin(TILT), 0.6 * Math.cos(TILT), 0], ...ext({ motion: { mass: 1 }, collider: shape(1, { physicsMaterial: 0 }) }) },
], { physicsMaterials: [{ staticFriction: 0.9, dynamicFriction: 0.1 }] },
[{ type: "box", box: { size: [40, 1, 4] } }, { type: "box", box: { size: [0.4, 0.2, 0.4] } }]));

/** A GLB whose clip "rise" moves one node from `from` to `to` in a second. */
const rising = (node, from, to, nodes, shapes) => {
  const data = Buffer.from(new Float32Array([0, 1, ...from, ...to]).buffer); // times, then positions
  const chunk = Buffer.alloc(8 + data.length);
  chunk.writeUInt32LE(data.length, 0);
  chunk.writeUInt32LE(0x004e4942, 4); // "BIN"
  data.copy(chunk, 8);
  return packJsonToGlb({
    ...parseGlbJson(scene(nodes, {}, shapes)),
    buffers: [{ byteLength: data.length }],
    bufferViews: [{ buffer: 0, byteLength: 8 }, { buffer: 0, byteOffset: 8, byteLength: 24 }],
    accessors: [
      { bufferView: 0, componentType: 5126, count: 2, type: "SCALAR", min: [0], max: [1] },
      { bufferView: 1, componentType: 5126, count: 2, type: "VEC3" },
    ],
    animations: [{ name: "rise", channels: [{ sampler: 0, target: { node, path: "translation" } }], samplers: [{ input: 0, output: 1 }] }],
  }, chunk);
};
/** Play the clip as an app does, one frame of animation before each frame of physics. Returns how to go on. */
function play(m, root = m.asset.scene) {
  const mixer = new AnimationMixer(root), action = mixer.clipAction(m.asset.animations[0]);
  action.setLoop(LoopOnce).clampWhenFinished = true;
  action.play();
  return async (frames) => {
    for (let i = 0; i < frames; i++) {
      mixer.update(1 / 60);
      await m.advance(1);
    }
  };
}
const SLAB = { type: "box", box: { size: [2, 0.2, 2] } }, CUBE = { type: "box", box: { size: [0.4, 0.4, 0.4] } };

model("animated collider", "a static collider follows its animated node and carries what stands on it", async (m) => {
  const run = play(m);
  await run(30);
  near(m.collider(m.named("lift")).translation().y, 1, 0.05, "halfway");
  near(m.body(m.named("box")).linvel().y, 2, 0.1, "the lift carries the box at its own speed");
  await run(150);
  near(m.collider(m.named("lift")).translation().y, 2, 1e-3, "the top");
  near(y(m, m.named("box")), 2.3, 0.02, "the box stands on it");
}, () => rising(0, [0, 0, 0], [0, 2, 0], [
  { name: "lift", ...ext({ collider: shape(0) }) },
  { name: "box", translation: [0, 0.3, 0], ...ext({ motion: { mass: 1 }, collider: shape(1) }) },
], [SLAB, CUBE]));

model("animated parent", "a collider follows the animated node above it, even one without a name", async (m) => {
  await play(m)(90);
  near(m.collider(m.named("lift")).translation().y, 2.5, 1e-3, "its own half metre above the parent");
}, () => rising(0, [0, 0, 0], [0, 2, 0], [
  { children: [1] },
  { name: "lift", translation: [0, 0.5, 0], ...ext({ collider: shape(0) }) },
], [SLAB]));

model("animated body", "an animation has priority over the simulation of its rigid body", async (m) => {
  const crate = m.named("crate");
  await play(m)(90);
  near(y(m, crate), 2, 1e-3, "gravity does not pull the body off its animation");
  near(m.pose(crate).p.y, 2, 1e-3, "nor its visuals");
}, () => rising(0, [0, 0, 0], [0, 2, 0], [{ name: "crate", ...ext({ motion: { mass: 1 }, collider: shape(0) }) }], [CUBE]));

model("animated part", "an animated collider moves on the simulated body it belongs to", async (m) => {
  const arm = m.named("arm"), owner = m.asset.nodes.get(arm).owner;
  await play(m, owner.object)(90);
  const offset = new Vector3().copy(m.collider(arm).translation()).sub(m.body(arm).translation()).applyQuaternion(rot(m.body(arm)).invert());
  assert.ok(offset.distanceTo(new Vector3(0, 2, 0)) < 1e-3, `offset ${offset.toArray()}`);
  assert.ok(y(m, arm) < -5, "the body itself still falls");
}, () => rising(1, [0, 1, 0], [0, 2, 0], [
  { name: "torso", children: [1], ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
  { name: "arm", translation: [0, 1, 0], ...ext({ collider: shape(0) }) },
], [CUBE]));

model("animated mixed modes", "every copy of an animated collider follows it, whatever combine rule it carries", async (m) => {
  await play(m, m.asset.nodes.get(m.named("base")).owner.object)(90);
  const heights = [];
  m.world.colliders.forEach((c) => heights.push(Math.round(c.translation().y * 1000) / 1000));
  assert.deepEqual([...new Set(heights)].sort(), [-5, 0, 2], `colliders at ${heights}`);
  assert.ok(heights.filter((h) => h === 2).length > 1, `the lift has a copy: ${heights}`);
}, () => {
  const { json, rest } = readGlb(rising(1, [0, 0, 0], [0, 2, 0], [
    { name: "base", children: [1], ...ext({ motion: { isKinematic: true }, collider: shape(0) }) },
    { name: "lift", ...ext({ collider: shape(0, { physicsMaterial: 0 }) }) },
    { name: "floor", translation: [0, -5, 0], ...ext({ collider: shape(0, { physicsMaterial: 1 }) }) },
  ], [SLAB]));
  json.extensions[KEY] = { physicsMaterials: [{ frictionCombine: "multiply" }, { frictionCombine: "average" }] };
  return packJsonToGlb(json, rest);
});

model("animated compound part", "a part of a compound trigger follows its animation", async (m) => {
  await play(m)(90);
  const at = [];
  m.world.colliders.forEach((c) => c.isSensor() && at.push(c.translation().y));
  assert.equal(at.length, 1);
  near(at[0], 2, 1e-3, "the sensor is where its node is");
}, () => rising(1, [0, 0, 0], [0, 2, 0], [
  { name: "zone", children: [1], ...ext({ trigger: { nodes: [1] } }) },
  { name: "part", ...ext({ trigger: { geometry: { shape: 0 } } }) },
], [SLAB]));

/** `rising`, animating any one path of one node. */
const animated = (node, path, from, to, nodes, shapes, tables) => {
  const glb = rising(node, from, to, nodes, shapes), { json, rest } = readGlb(glb);
  json.animations[0].channels[0].target.path = path;
  if (tables) json.extensions[KEY] = tables;
  return packJsonToGlb(json, rest);
};

model("animated scale", "a collider grows with its animated node", async (m) => {
  await play(m)(90);
  const half = m.collider(m.named("grow")).halfExtents();
  assert.ok(new Vector3(2, 0.1, 2).distanceTo(half) < 1e-3, `half extents ${[half.x, half.y, half.z]}`);
}, () => animated(0, "scale", [1, 1, 1], [2, 1, 2], [{ name: "grow", ...ext({ collider: shape(0) }) }], [SLAB]));

model("animated scale dynamic", "growing a collider keeps the authored mass of its body", async (m) => {
  const owner = m.asset.nodes.get(m.named("part")).owner;
  await play(m, owner.object)(90);
  near(m.collider(m.named("part")).radius(), 1, 1e-3, "the sphere doubled");
  near(m.body(m.named("part")).mass(), 3, 1e-3, "mass");
}, () => animated(1, "scale", [1, 1, 1], [2, 2, 2], [
  { name: "torso", children: [1], ...ext({ motion: { mass: 3, gravityFactor: 0 }, collider: shape(0) }) },
  { name: "part", translation: [0, 3, 0], ...ext({ collider: shape(1) }) },
], [{ type: "sphere" }, { type: "sphere" }]));

model("animated anchor", "a joint anchor moves with its animated node", async (m) => {
  const base = m.asset.nodes.get(m.named("anchor")).owner;
  await play(m, base.object)(150);
  near(y(m, m.named("load")), 2, 0.05, "the load is carried up with the anchor");
}, () => animated(1, "translation", [0, 0, 0], [0, 2, 0], [
  { name: "base", children: [1], ...ext({ motion: { isKinematic: true } }) },
  { name: "anchor", ...ext({ joint: { connectedNode: 2, joint: 0 } }) },
  { name: "load", ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
], [CUBE], { physicsJoints: [{ limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: [0, 1, 2], min: 0, max: 0 }] }] }));

model("UPSTREAM one joint per joint", "cone, distance and soft limits are solved inside the authored Rapier joint", async (m) => {
  await m.advance(2);
  assert.equal(m.world.impulseJoints.len(), 2, "helper joints stand in for limits Rapier cannot hold");
}, () => scene([
  { children: [1], ...ext({ motion: { isKinematic: true } }) },
  { ...ext({ joint: { connectedNode: 2, joint: 0 } }) },
  { translation: [0, -1, 0], ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
  { translation: [3, 0, 0], children: [4], ...ext({ motion: { isKinematic: true } }) },
  { ...ext({ joint: { connectedNode: 5, joint: 1 } }) },
  { translation: [3, 0, 0], ...ext({ motion: { mass: 1 }, collider: shape(0) }) },
], { physicsJoints: [
  { limits: [{ linearAxes: [0, 1, 2], min: 0.5, max: 1.5 }, { angularAxes: [0, 2], max: 0.4 }] },
  { limits: [{ linearAxes: [1], min: 0, max: 0, stiffness: 100, damping: 10 }] },
] }, [CUBE]));

test("UPSTREAM combine priority: Rapier applies the spec's order, average over multiply", async () => {
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 }), tilt = Math.atan(0.4);
  const rotation = { x: 0, y: 0, z: Math.sin(tilt / 2), w: Math.cos(tilt / 2) };
  const { Average, Multiply } = RAPIER.CoefficientCombineRule;
  world.createCollider(RAPIER.ColliderDesc.cuboid(20, 0.5, 2).setRotation(rotation).setFriction(1).setFrictionCombineRule(Average));
  const box = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setRotation(rotation)
    .setTranslation(-0.6 * Math.sin(tilt), 0.6 * Math.cos(tilt), 0));
  world.createCollider(RAPIER.ColliderDesc.cuboid(0.2, 0.1, 0.2).setFriction(0.2).setFrictionCombineRule(Multiply), box);
  const start = { ...box.translation() };
  for (let i = 0; i < 120; i++) world.step();
  const slid = Math.hypot(box.translation().x - start.x, box.translation().y - start.y);
  assert.ok(slid < 0.05, `average friction 0.6 holds a slope of 0.4, but the box slid ${slid} m`);
  world.free();
});

test("UPSTREAM idle motor: a motor without stiffness or damping applies no force", async () => {
  const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
  const anchor = world.createRigidBody(RAPIER.RigidBodyDesc.fixed());
  const box = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
  world.createCollider(RAPIER.ColliderDesc.cuboid(0.1, 0.1, 0.1), box);
  const zero = { x: 0, y: 0, z: 0 };
  const joint = world.createImpulseJoint(RAPIER.JointData.generic(zero, zero, { x: 1, y: 0, z: 0 }, 0), anchor, box, true);
  world.impulseJoints.raw.jointConfigureMotor(joint.handle, 1, 0, 0, 0, 0);
  for (let i = 0; i < 60; i++) world.step();
  assert.ok(box.translation().y < -4, `the box should fall about 4.9 m, but is at ${box.translation().y}`);
  world.free();
});

model("UPSTREAM stretched sphere", "a sphere under uneven scale is an ellipsoid, with an ellipsoid's volume", async (m) => {
  near(m.body(m.named("egg")).mass(), Math.PI, 1e-3, "4/3 pi (0.5)(1)(1.5) at density 1");
}, () => scene([{ name: "egg", scale: [1, 2, 3], ...ext({ motion: {}, collider: shape(0) }) }], {}, [{ type: "sphere" }]));

model("UPSTREAM rounded tapered cylinder", "a tapered cylinder keeps its rounded edges", async (m) => {
  const sharp = (Math.PI / 3) * (0.25 + 0.125 + 0.0625);
  assert.ok(m.body(m.named("cup")).mass() < 0.999 * sharp, "rounding removes volume from the edges");
}, () => scene([{ name: "cup", ...ext({ motion: {}, collider: shape(0) }) }], {},
  [{ type: "cylinder", cylinder: { height: 1, radiusBottom: 0.5, radiusTop: 0.25 }, extras: { khr3: { borderRadius: 0.05 } } }]));

// ---- the authoring path: declarative schema -> GLB -> KhrGlb ----

model("declarative schema", "every shape, joint and trigger it can write mounts, with extras at each level", async (m) => {
  const { ShapeType } = RAPIER;
  const kinds = new Set();
  m.world.colliders.forEach((c) => kinds.add(ShapeType[c.shapeType()]));
  for (const kind of ["Cuboid", "RoundCuboid", "Ball", "Cylinder", "RoundCylinder", "RoundCone", "Cone", "TaperedCylinder", "Capsule", "TaperedCapsule", "ConvexPolyhedron"]) {
    assert.ok(kinds.has(kind), `${kind} (have ${[...kinds]})`);
  }
  const extras = (name) => m.asset.nodes.get(m.named(name)).node.userData;
  assert.equal(m.asset.scene.userData.rig, "bench");
  assert.equal(extras("Door").role, "door");
  assert.equal(extras("Grip").hold, "left");
  assert.equal(extras("Gate").zone, 7);
  await m.advance(180);
  const door = m.json.nodes.findIndex((n) => physicsOf(n).joint);
  const at = metrics(m, door);
  const swung = Math.max(...at.angular.map(Math.abs));
  near(swung, 0.8, 0.05, "the door drive holds its target");
  assert.ok(m.events.some((e) => e.trigger === "Gate" && e.other === "Drop"), "the gate sees the falling ball");
}, () => compileDeclarative({
  name: "bench", units: "m", extras: { rig: "bench" },
  bodies: [
    { id: "Frame", motion: "fixed", solids: [
      { kind: "box", name: "Base", size: [6, 0.2, 2], at: [0, -0.1, 0] },
      { kind: "box", name: "Soft", size: [0.4, 0.4, 0.4], borderRadius: 0.05, at: [-2.5, 0.2, 0] },
      { kind: "cylinder", name: "Post", height: 1, radius: 0.1, at: [-2, 0.5, 0] },
      { kind: "cylinder", name: "Puck", height: 0.4, radius: 0.2, borderRadius: 0.05, at: [-1.5, 0.2, 0] },
      { kind: "cylinder", name: "Bollard", height: 0.4, radiusBottom: 0.2, radiusTop: 0, borderRadius: 0.03, at: [-1, 0.2, 0] },
      { kind: "cylinder", name: "Spike", height: 0.4, radiusBottom: 0.2, radiusTop: 0, at: [-1, 0.2, 0.7] },
      { kind: "cylinder", name: "Cup", height: 0.4, radiusBottom: 0.1, radiusTop: 0.2, at: [-1.5, 0.2, 0.7] },
      { kind: "capsule", name: "Pill", height: 0.4, radius: 0.1, at: [-2, 0.3, 0.7] },
      { kind: "capsule", name: "Bulb", height: 0.4, radiusBottom: 0.2, radiusTop: 0.1, at: [-2.5, 0.4, 0.7] },
      { kind: "profile", name: "Wedge", profile: { kind: "polygon", outline: [[0, 0], [0.5, 0], [0, 0.5]] }, depth: 0.3, at: [2.3, 0, 0.5] },
    ] },
    { id: "Door", motion: "dynamic", density: 200, extras: { role: "door" }, at: [0.5, 0.6, 0],
      solids: [{ kind: "box", name: "Slab", size: [0.6, 1, 0.05] }],
      sockets: [{ id: "Grip", at: [0.25, 0, 0], extras: { hold: "left" } }],
      joint: { parent: "Frame", kind: "revolute", anchor: { worldPivot: [0.2, 0.6, 0], worldAxis: [0, 1, 0] }, range: [0, 1.2],
        drive: { mode: "acceleration", positionTarget: 0.8, stiffness: 60, damping: 12 } } },
    { id: "Drop", motion: "dynamic", density: 300, at: [1.6, 2, 0], solids: [{ kind: "sphere", name: "Shot", radius: 0.15 }] },
  ],
  triggers: [{ id: "Gate", at: [1.6, 0.8, 0], shape: { kind: "box", size: [0.6, 0.1, 0.6] }, extras: { zone: 7 } }],
}).compiled.toGlb());

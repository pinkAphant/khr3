import test from "node:test";
import assert from "node:assert/strict";
import { Vector3 } from "three";
import { resolveCollisionGroups } from "../dist/index.js";
import { cubeMesh, makeGlb } from "./helpers/glb.mjs";
import { mountKhrGlb } from "./helpers/r3f.mjs";

function close(actual, expected, epsilon, message) {
  assert.ok(Math.abs(actual - expected) <= epsilon, `${message}: expected ${expected} ± ${epsilon}, got ${actual}`);
}

function vectorClose(actual, expected, epsilon, message) {
  close(actual.x, expected.x, epsilon, `${message}.x`);
  close(actual.y, expected.y, epsilon, `${message}.y`);
  close(actual.z, expected.z, epsilon, `${message}.z`);
}

test("1. KhrGlb mounts a real GLB into Physics with colliders, custom mass, collision groups and gravity", async () => {
  const scene = await mountKhrGlb({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [0, 1] }],
    nodes: [
      { name: "Ground", extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } } },
      {
        name: "Box",
        translation: [0, 5, 0],
        extensions: {
          KHR_physics_rigid_bodies: {
            motion: { mass: 12 },
            collider: { geometry: { shape: 1 }, collisionFilter: 0 },
          },
        },
      },
    ],
    extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
    extensions: {
      KHR_physics_rigid_bodies: { collisionFilters: [{ collisionSystems: ["cargo"] }] },
      KHR_implicit_shapes: {
        shapes: [
          { type: "box", box: { size: [10, 1, 10] } },
          { type: "box", box: { size: [1, 1, 1] } },
        ],
      },
    },
  }, { props: { name: "vehicle" } });

  assert.equal(scene.ref.current?.isGroup, true, "KhrGlb forwards a group ref");
  assert.equal(scene.ref.current.name, "vehicle", "KhrGlb forwards group props");

  const fixed = scene.asset.bodies.find(body => body.object.name === "");
  const box = scene.asset.bodies.find(body => body.object.name === "Box");
  const fixedBody = fixed.ref.current;
  const boxBody = box.ref.current;

  assert.equal(fixedBody.isFixed(), true);
  assert.equal(fixedBody.numColliders(), 1);
  assert.equal(fixedBody.collider(0).shape.type, scene.rapier.ShapeType.Cuboid);
  vectorClose(fixedBody.collider(0).shape.halfExtents, { x: 5, y: 0.5, z: 5 }, 1e-5, "ground half extents");

  assert.equal(boxBody.isDynamic(), true);
  assert.equal(boxBody.numColliders(), 1);
  close(boxBody.mass(), 12, 1e-3, "motion mass applied through applyBodyMotion");
  assert.equal(boxBody.collider(0).shape.type, scene.rapier.ShapeType.Cuboid);
  vectorClose(boxBody.collider(0).shape.halfExtents, { x: 0.5, y: 0.5, z: 0.5 }, 1e-5, "box half extents");
  assert.equal(
    boxBody.collider(0).collisionGroups(),
    resolveCollisionGroups(scene.world, { collisionSystems: ["cargo"] }),
    "KhrCollider resolves named collision filters into Rapier groups",
  );
  vectorClose(boxBody.translation(), { x: 0, y: 5, z: 0 }, 1e-5, "initial position");

  await scene.step(180);
  const rest = boxBody.translation();
  vectorClose(rest, { x: 0, y: 1, z: 0 }, 0.05, "box rests on the ground");

  const rendered = scene.ref.current.children.find(child => child.name === "Box");
  assert.ok(rendered, "RigidBody mounts a rendered object for the dynamic body");
  vectorClose(rendered.position, rest, 1e-3, "rendered object follows Rapier");
  await scene.unmount();
});

test("2. KhrGlb routes triggers and collisions through React Three Rapier event handlers", async () => {
  const events = [];
  const record = kind => event => events.push({
    kind,
    target: event.target?.colliderObject?.name,
    other: event.other?.colliderObject?.name,
    otherBody: event.other?.rigidBodyObject?.name,
  });
  const scene = await mountKhrGlb({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [0, 1, 2] }],
    nodes: [
      { name: "Ground", extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } } },
      { name: "Sensor", translation: [0, 3, 0], extensions: { KHR_physics_rigid_bodies: { trigger: { geometry: { shape: 1 } } } } },
      { name: "Ball", translation: [0, 6, 0], extensions: { KHR_physics_rigid_bodies: { motion: { mass: 1 }, collider: { geometry: { shape: 2 } } } } },
    ],
    extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
    extensions: {
      KHR_physics_rigid_bodies: {},
      KHR_implicit_shapes: {
        shapes: [
          { type: "box", box: { size: [10, 1, 10] } },
          { type: "box", box: { size: [2, 2, 2] } },
          { type: "sphere", sphere: { radius: 0.5 } },
        ],
      },
    },
  }, {
    props: {
      onIntersectionEnter: record("intersectionEnter"),
      onIntersectionExit: record("intersectionExit"),
      onCollisionEnter: record("collisionEnter"),
    },
  });

  const fixedBody = scene.asset.bodies.find(body => body.object.name === "").ref.current;
  const ballBody = scene.asset.bodies.find(body => body.object.name === "Ball").ref.current;
  assert.equal(fixedBody.numColliders(), 2);
  const colliders = [fixedBody.collider(0), fixedBody.collider(1)];
  assert.deepEqual(colliders.map(collider => collider.isSensor()), [false, true], "one solid ground collider and one sensor");

  await scene.step(70);

  const enters = events.filter(event => event.kind === "intersectionEnter");
  const exits = events.filter(event => event.kind === "intersectionExit");
  assert.equal(enters.length, 1);
  assert.equal(exits.length, 1);
  assert.deepEqual(
    { target: enters[0].target, other: enters[0].other, otherBody: enters[0].otherBody },
    { target: "Sensor", other: "Ball", otherBody: "Ball" },
  );
  assert.ok(events.indexOf(enters[0]) < events.indexOf(exits[0]), "exit fires after enter");
  assert.ok(
    events.some(event => event.kind === "collisionEnter" && event.target === "Ground" && event.other === "Ball"),
    "ball collides with the ground",
  );
  close(ballBody.translation().y, 1, 0.05, "ball rests on the ground");
  await scene.unmount();
});

test("3. KhrJoint mounts a real revolute joint with contacts, limits and an angular drive", async () => {
  const scene = await mountKhrGlb({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [0, 1, 2, 3] }],
    nodes: [
      { name: "Chassis", extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } } },
      {
        name: "Door",
        translation: [0.5, 0, 0],
        extensions: { KHR_physics_rigid_bodies: { motion: { mass: 5 }, collider: { geometry: { shape: 1 } } } },
        children: [2],
      },
      { name: "DoorPivot", translation: [-0.5, 0, 0] },
      { name: "Hinge", extensions: { KHR_physics_rigid_bodies: { joint: { connectedNode: 2, joint: 0, enableCollision: false } } } },
    ],
    extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
    extensions: {
      KHR_physics_rigid_bodies: {
        physicsJoints: [{
          limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: [0, 2], min: 0, max: 0 },
            { angularAxes: [1], min: 0, max: 1.22 },
          ],
          drives: [{ type: "angular", axis: 1, mode: "acceleration", positionTarget: 1.0, stiffness: 180, damping: 24 }],
        }],
      },
      KHR_implicit_shapes: {
        shapes: [
          { type: "box", box: { size: [0.2, 0.2, 0.2] } },
          { type: "box", box: { size: [1, 1, 0.1] } },
        ],
      },
    },
  });

  const link = scene.asset.joints[0];
  const joint = link.ref.current;
  assert.ok(joint instanceof scene.rapier.RevoluteImpulseJoint, "KhrJoint creates a RevoluteImpulseJoint");
  assert.equal(joint.contactsEnabled(), false);
  close(joint.limitsMin(), 0, 1e-5, "joint lower limit");
  close(joint.limitsMax(), 1.22, 1e-4, "joint upper limit");

  const door = scene.asset.bodies.find(body => body.object.name === "Door").ref.current;
  vectorClose(door.translation(), { x: 0.5, y: 0, z: 0 }, 1e-5, "initial door position");
  await scene.step(180);
  const position = door.translation();
  close(Math.atan2(-position.z, position.x), 1.0, 0.02, "motor drives the door to its target angle");
  close(Math.hypot(position.x, position.z), 0.5, 0.01, "door stays on the hinge radius");
  close(position.y, 0, 0.01, "joint holds the door against gravity");

  await scene.unmount();
  assert.equal(link.ref.current, null, "KhrJoint clears its ref on unmount");
});

test("4. KhrCollider builds trimesh and convex hull colliders from glTF mesh nodes", async () => {
  const mesh = cubeMesh();
  const scene = await mountKhrGlb({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [0, 1, 2] }],
    nodes: [
      {
        name: "MeshGround",
        translation: [0, -0.5, 0],
        extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } },
      },
      {
        name: "Hull",
        translation: [0, 3, 0],
        mesh: 0,
        extensions: { KHR_physics_rigid_bodies: { motion: { mass: 2 }, collider: { geometry: { node: 1, convexHull: true } } } },
      },
      {
        name: "MeshFall",
        translation: [2, 3, 0],
        mesh: 0,
        extensions: { KHR_physics_rigid_bodies: { motion: { mass: 2 }, collider: { geometry: { node: 2 } } } },
      },
    ],
    meshes: mesh.meshes,
    buffers: [{ byteLength: mesh.bin.length }],
    bufferViews: mesh.bufferViews,
    accessors: mesh.accessors,
    extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
    extensions: {
      KHR_physics_rigid_bodies: {},
      KHR_implicit_shapes: { shapes: [{ type: "box", box: { size: [10, 1, 10] } }] },
    },
  }, { bin: mesh.bin });

  const hull = scene.asset.bodies.find(body => body.object.name === "Hull").ref.current;
  const meshFall = scene.asset.bodies.find(body => body.object.name === "MeshFall").ref.current;
  assert.equal(hull.collider(0).shape.type, scene.rapier.ShapeType.ConvexPolyhedron);
  assert.equal(meshFall.collider(0).shape.type, scene.rapier.ShapeType.TriMesh);

  await scene.step(180);
  vectorClose(hull.translation(), { x: 0, y: 0.5, z: 0 }, 0.05, "convex hull rests on the box ground");
  vectorClose(meshFall.translation(), { x: 2, y: 0.5, z: 0 }, 0.05, "trimesh rests on the box ground");
  await scene.unmount();
});

test("5. KhrGlb skips unrepresentable colliders with deduped warnings and keeps bodies stable across re-renders", async () => {
  const warnings = [];
  const originalWarn = console.warn;
  let assetCalls = 0;
  console.warn = (...args) => {
    const message = args.join(" ");
    if (message.startsWith("[@khr3/r3f]")) warnings.push(message);
  };
  let scene;
  try {
    scene = await mountKhrGlb({
      asset: { version: "2.0" },
      scene: 0,
      scenes: [{ nodes: [0, 1, 2, 3] }],
      nodes: [
        { name: "Ground", extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } } },
        { name: "Box", translation: [0, 5, 0], extensions: { KHR_physics_rigid_bodies: { motion: { mass: 12 }, collider: { geometry: { shape: 1 } } } } },
        {
          name: "BadSphere",
          translation: [3, 5, 0],
          scale: [1, 1, 2],
          extensions: { KHR_physics_rigid_bodies: { motion: { mass: 1 }, collider: { geometry: { shape: 2 } } } },
        },
        {
          name: "NoFilter",
          translation: [6, 5, 0],
          extensions: { KHR_physics_rigid_bodies: { motion: { mass: 1 }, collider: { geometry: { shape: 1 }, collisionFilter: 9 } } },
        },
      ],
      extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
      extensions: {
        KHR_physics_rigid_bodies: {},
        KHR_implicit_shapes: {
          shapes: [
            { type: "box", box: { size: [10, 1, 10] } },
            { type: "box", box: { size: [1, 1, 1] } },
            { type: "sphere", sphere: { radius: 0.5 } },
          ],
        },
      },
    }, { props: { onAsset: () => { assetCalls++; } } });

    const box = scene.asset.bodies.find(body => body.object.name === "Box").ref.current;
    const badSphere = scene.asset.bodies.find(body => body.object.name === "BadSphere").ref.current;
    const noFilter = scene.asset.bodies.find(body => body.object.name === "NoFilter").ref.current;

    assert.equal(box.numColliders(), 1);
    assert.equal(badSphere.numColliders(), 0);
    assert.equal(noFilter.numColliders(), 0);
    assert.equal(warnings.length, 2);
    assert.match(warnings[0], /BadSphere.*nonuniformly scaled sphere/);
    assert.match(warnings[1], /NoFilter.*missing physics material or filter/);

    const handle = box.handle;
    await scene.update({ visible: false });
    assert.equal(scene.ref.current.visible, false, "group props update on re-render");
    assert.equal(box.handle, handle, "rapier body survives a KhrGlb re-render");
    assert.equal(warnings.length, 2, "warnings are deduped across re-renders");
    assert.equal(assetCalls, 1, "onAsset is not re-fired for an unchanged asset");
  } finally {
    console.warn = originalWarn;
    await scene?.unmount();
  }
});

test("6. KhrGlb maps hierarchy transforms and node scale onto the Rapier collider pose", async () => {
  const a = Math.SQRT1_2;
  const scene = await mountKhrGlb({
    asset: { version: "2.0" },
    scene: 0,
    scenes: [{ nodes: [0] }],
    nodes: [
      { name: "Parent", translation: [2, 0, 0], rotation: [0, a, 0, a], children: [1] },
      {
        name: "Child",
        translation: [1, 0, 0],
        scale: [2, 2, 2],
        extensions: { KHR_physics_rigid_bodies: { collider: { geometry: { shape: 0 } } } },
      },
    ],
    extensionsUsed: ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"],
    extensions: {
      KHR_physics_rigid_bodies: {},
      KHR_implicit_shapes: { shapes: [{ type: "box", box: { size: [1, 1, 1] } }] },
    },
  });

  const body = scene.asset.bodies[0].ref.current;
  assert.equal(body.numColliders(), 1);
  const collider = body.collider(0);
  assert.equal(collider.shape.type, scene.rapier.ShapeType.Cuboid);
  vectorClose(collider.translationWrtParent(), { x: 2, y: 0, z: -1 }, 1e-5, "collider pose from hierarchy");
  vectorClose(collider.shape.halfExtents, { x: 1, y: 1, z: 1 }, 1e-5, "collider world scale");
  const rotation = collider.rotationWrtParent();
  close(rotation.y, a, 1e-5, "collider rotation.y");
  close(rotation.w, a, 1e-5, "collider rotation.w");

  const child = scene.asset.scene.getObjectByName("Child");
  assert.ok(child, "visual node stays in the rendered scene");
  vectorClose(child.getWorldPosition(new Vector3()), { x: 2, y: 0, z: -1 }, 1e-5, "visual node world pose");
  await scene.unmount();
});

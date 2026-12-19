import test from "node:test";
import assert from "node:assert/strict";
import { Group, Object3D, Quaternion, Vector3 } from "three";
import RAPIER from "@dimforge/rapier3d-compat";
import { KhrGlb, KhrCollider, KhrJoint, applyBodyMotion, readScene, resolveCollisionGroups } from "../dist/index.js";

await RAPIER.init();

function makeFakeGltf(build) {
  const root = new Group();
  const associations = new Map();
  const jsonNodes = [];
  function addNode(name, parent, ext, transform = {}) {
    const obj = new Object3D();
    obj.name = name;
    if (transform.position) obj.position.set(...transform.position);
    if (transform.quaternion) obj.quaternion.copy(transform.quaternion);
    parent.add(obj);
    const index = jsonNodes.length;
    associations.set(obj, { nodes: index });
    jsonNodes.push({ name, extensions: ext ? { KHR_physics_rigid_bodies: ext } : undefined });
    return { obj, index };
  }
  const { physics = {}, shapes = [] } = build({ root, addNode });
  return {
    scene: root,
    parser: {
      associations,
      json: {
        nodes: jsonNodes,
        extensions: {
          KHR_physics_rigid_bodies: physics,
          KHR_implicit_shapes: { shapes },
        },
      },
    },
  };
}

test("1. readScene aggregates compound trigger leaf geometries onto the compound owner without duplicating on fixed root", () => {
  const gltf = makeFakeGltf(({ root, addNode }) => {
    const hull = addNode("Hull", root, {
      motion: { mass: 1200 },
      collider: { geometry: { shape: 0 } },
    }, { position: [0, 1, 0] });

    const sensorA = addNode("IntakeLeft", hull.obj, {
      trigger: { geometry: { shape: 1 } },
    }, { position: [-0.5, 0, 1] });

    const sensorB = addNode("IntakeRight", hull.obj, {
      trigger: { geometry: { shape: 1 } },
    }, { position: [0.5, 0, 1] });

    addNode("CompoundIntake", hull.obj, {
      trigger: { nodes: [sensorA.index, sensorB.index], collisionFilter: 0 },
    });

    return {
      physics: { collisionFilters: [{ collisionSystems: ["intake"] }] },
      shapes: [
        { type: "box", box: { size: [2, 1, 4] } },
        { type: "sphere", sphere: { radius: 0.25 } },
      ],
    };
  });

  const asset = readScene(gltf, "compound.glb");
  assert.equal(asset.bodies.length, 1, "Fixed root with zero colliders/joints should be pruned");
  const body = asset.bodies[0];
  assert.equal(body.colliders.length, 3, "1 solid box collider + 2 aggregated compound trigger sensors");
  const sensors = body.colliders.filter(c => c.sensor);
  assert.equal(sensors.length, 2);
  assert.ok(sensors.every(s => s.name === "CompoundIntake" && s.data.collisionFilter === 0));
});

test("2. readScene accepts a coaxial revolute hinge on a rotated body while rejecting skewed local hinge axes", () => {
  const rotY30 = new Quaternion().setFromAxisAngle({ x: 0, y: 1, z: 0 }, Math.PI / 6);
  const rotX30 = new Quaternion().setFromAxisAngle({ x: 1, y: 0, z: 0 }, Math.PI / 6);

  const coaxialGltf = makeFakeGltf(({ root, addNode }) => {
    const cab = addNode("Cab", root, { motion: { mass: 900 }, collider: { geometry: { shape: 0 } } });
    const door = addNode("DoorFL", root, { motion: { mass: 24 }, collider: { geometry: { shape: 0 } } }, {
      position: [0.9, 0, 0.6],
      quaternion: rotY30,
    });
    // DoorPivot aligns in world space with CabHinge, so its door-local frame is rotated -30 deg around Y.
    const pivotOnDoor = addNode("DoorPivot", door.obj, undefined, {
      quaternion: rotY30.clone().invert(),
    });
    addNode("CabHinge", cab.obj, {
      joint: { connectedNode: pivotOnDoor.index, joint: 0, enableCollision: false },
    }, { position: [0.9, 0, 0.6] });

    return {
      physics: {
        physicsJoints: [{
          limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: [0, 2], min: 0, max: 0 },
          ],
        }],
      },
      shapes: [{ type: "box", box: { size: [1, 1, 1] } }],
    };
  });

  const coaxial = readScene(coaxialGltf, "hinge-coaxial.glb");
  assert.equal(coaxial.joints.length, 1);
  assert.equal(coaxial.joints[0].axis, 4);
  assert.equal(coaxial.joints[0].contacts, false);

  const skewedGltf = makeFakeGltf(({ root, addNode }) => {
    const cab = addNode("Cab", root, { motion: { mass: 900 }, collider: { geometry: { shape: 0 } } });
    const door = addNode("DoorSkew", root, { motion: { mass: 24 }, collider: { geometry: { shape: 0 } } }, {
      quaternion: rotX30,
    });
    const pivotOnDoor = addNode("DoorPivot", door.obj, undefined, {
      quaternion: rotX30.clone().invert(),
    });
    addNode("CabHinge", cab.obj, {
      joint: { connectedNode: pivotOnDoor.index, joint: 0 },
    });

    return {
      physics: {
        physicsJoints: [{
          limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: [0, 2], min: 0, max: 0 },
          ],
        }],
      },
      shapes: [{ type: "box", box: { size: [1, 1, 1] } }],
    };
  });

  const warnings = [];
  const origWarn = console.warn;
  console.warn = msg => warnings.push(msg);
  try {
    const skewed = readScene(skewedGltf, "hinge-skewed.glb");
    assert.equal(skewed.joints.length, 0);
    assert.equal(warnings.length, 1);
  } finally {
    console.warn = origWarn;
  }
});

test("3. readScene indexes synchronous source nodes for geometry.node colliders without async parser.getDependency", () => {
  let meshSourceRef;
  const gltf = makeFakeGltf(({ root, addNode }) => {
    const hullMesh = addNode("HullMesh", root, undefined);
    meshSourceRef = hullMesh;
    addNode("HullBody", root, {
      motion: { mass: 500 },
      collider: { geometry: { node: hullMesh.index, convexHull: true } },
    });
    return {};
  });

  const asset = readScene(gltf, "hull.glb");
  assert.equal(asset.nodes.get(meshSourceRef.index)?.source, meshSourceRef.obj);
});

test("4. resolveCollisionGroups allocates up to 16 named systems per Rapier world and returns null at 17", () => {
  const fakeWorld = {};
  for (let i = 0; i < 16; i++) {
    const mask = resolveCollisionGroups(fakeWorld, { collisionSystems: [`sys_${i}`] });
    assert.equal(typeof mask, "number");
  }
  const exhausted = resolveCollisionGroups(fakeWorld, { collisionSystems: ["sys_16"] });
  assert.equal(exhausted, null);
});

test("5. index.js exports composable vehicle/assembly primitives and initializes joint refs + names", () => {
  assert.equal(typeof KhrGlb, "function");
  assert.equal(typeof KhrCollider, "function");
  assert.equal(typeof KhrJoint, "function");
  assert.equal(typeof applyBodyMotion, "function");

  const gltf = makeFakeGltf(({ root, addNode }) => {
    const chassis = addNode("Chassis", root, { motion: { mass: 1100 }, collider: { shape: 0, geometry: { shape: 0 } } });
    const door = addNode("Door_FL", root, { motion: { mass: 22 }, collider: { geometry: { shape: 0 } } }, { position: [0.9, 0, 0.5] });
    const doorPivot = addNode("Pivot_Door_FL", door.obj, undefined);
    addNode("Hinge_Door_FL", chassis.obj, {
      joint: { connectedNode: doorPivot.index, joint: 0, enableCollision: false },
    }, { position: [0.9, 0, 0.5] });
    return {
      physics: {
        physicsJoints: [{
          limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: [0, 2], min: 0, max: 0 },
            { angularAxes: [1], min: 0, max: 1.22 },
          ],
          drives: [{ type: "angular", axis: 1, mode: "acceleration", positionTarget: 0, stiffness: 180, damping: 24 }],
        }],
      },
      shapes: [{ type: "box", box: { size: [1, 1, 1] } }],
    };
  });

  const asset = readScene(gltf, "mattress-car.glb");
  assert.equal(asset.bodies.length, 2);
  assert.equal(asset.joints.length, 1);
  assert.equal(asset.joints[0].name, "Hinge_Door_FL");
  assert.equal(asset.joints[0].ref.current, null);
  assert.deepEqual(asset.joints[0].bounds, [0, 1.22]);
  assert.equal(asset.joints[0].drives.length, 1);
});

test("6. applyBodyMotion applies motion mass, scaled center of mass and inertia, and body-rotated velocities", () => {
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
  world.createCollider(RAPIER.ColliderDesc.cuboid(0.5, 0.5, 0.5), body);

  applyBodyMotion(body, { mass: 10 }, new Vector3(1, 1, 1));
  assert.ok(Math.abs(body.mass() - 10) < 1e-4, "motion mass overrides collider density mass");
  assert.ok(Math.abs(body.principalInertia().x - 10 / 6) < 1e-3, "mass change rescales inertia");

  applyBodyMotion(body, { mass: 10, centerOfMass: [0, 1, 0] }, new Vector3(1, 2, 1));
  assert.ok(Math.abs(body.localCom().y - 2) < 1e-4, "center of mass is scaled with the body");

  applyBodyMotion(body, { mass: 10, inertiaDiagonal: [1, 2, 3] }, new Vector3(1, 1, 1));
  const inertia = body.principalInertia();
  assert.ok(Math.abs(inertia.x - 1) < 1e-4 && Math.abs(inertia.y - 2) < 1e-4 && Math.abs(inertia.z - 3) < 1e-4,
    "inertiaDiagonal overrides principal inertia");

  body.setRotation(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI / 2), true);
  applyBodyMotion(body, { linearVelocity: [1, 0, 0], angularVelocity: [0, 2, 0] }, new Vector3(1, 1, 1));
  const linear = body.linvel();
  assert.ok(Math.abs(linear.x) < 1e-4 && Math.abs(linear.z + 1) < 1e-4, "linear velocity rotates with the body frame");
  assert.ok(Math.abs(body.angvel().y - 2) < 1e-4, "angular velocity rotates with the body frame");
  world.free();
});

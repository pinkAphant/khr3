import assert from "node:assert/strict";
import test from "node:test";
import RAPIER from "@dimforge/rapier3d-compat";
import { KHR_TRIGGER_COLLISION_TYPES } from "../src/react/KhrCollider.js";

await RAPIER.init();

function sensorDesc(desc: RAPIER.ColliderDesc): RAPIER.ColliderDesc {
    return desc
        .setSensor(true)
        .setDensity(0)
        .setActiveCollisionTypes(KHR_TRIGGER_COLLISION_TYPES)
        .setActiveEvents(RAPIER.ActiveEvents.COLLISION_EVENTS);
}

function run(world: RAPIER.World, steps: number, sensor: RAPIER.Collider): { starts: number; stops: number } {
    const queue = new RAPIER.EventQueue(true);
    let starts = 0;
    let stops = 0;
    for (let i = 0; i < steps; i++) {
        world.step(queue);
        queue.drainCollisionEvents((h1, h2, started) => {
            if (h1 !== sensor.handle && h2 !== sensor.handle)
                return;
            if (started)
                starts++;
            else
                stops++;
        });
    }
    queue.free();
    return { starts, stops };
}

test("a ball falling through a static sensor gives exactly one start and one stop", () => {
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    world.createCollider(RAPIER.ColliderDesc.cuboid(10, 0.1, 10));
    const sensor = world.createCollider(sensorDesc(RAPIER.ColliderDesc.cuboid(2, 0.5, 2).setTranslation(0, 5, 0)));
    const ball = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0, 8, 0));
    world.createCollider(RAPIER.ColliderDesc.ball(0.25), ball);

    const { starts, stops } = run(world, 240, sensor);
    assert.equal(starts, 1);
    assert.equal(stops, 1);
    assert.ok(ball.translation().y < 1, "ball passed through the sensor without being stopped");
    world.free();
});

test("a static sensor touching fixed ground gives no event", () => {
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    world.createCollider(RAPIER.ColliderDesc.cuboid(10, 0.1, 10));
    const sensor = world.createCollider(sensorDesc(RAPIER.ColliderDesc.cuboid(2, 0.5, 2).setTranslation(0, 0.3, 0)));

    const { starts, stops } = run(world, 60, sensor);
    assert.equal(starts, 0);
    assert.equal(stops, 0);
    world.free();

    const control = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    control.createCollider(RAPIER.ColliderDesc.cuboid(10, 0.1, 10));
    const allTypes = control.createCollider(
        sensorDesc(RAPIER.ColliderDesc.cuboid(2, 0.5, 2).setTranslation(0, 0.3, 0))
            .setActiveCollisionTypes(KHR_TRIGGER_COLLISION_TYPES | RAPIER.ActiveCollisionTypes.FIXED_FIXED),
    );
    assert.equal(run(control, 60, allTypes).starts, 1, "control: with FIXED_FIXED the same overlap does fire");
    control.free();
});

test("a sensor on a dynamic body adds no mass", () => {
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    const bare = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.5, 0.5, 0.5).setDensity(100), bare);
    const withSensor = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(10, 0, 0));
    world.createCollider(RAPIER.ColliderDesc.cuboid(0.5, 0.5, 0.5).setDensity(100), withSensor);
    world.createCollider(sensorDesc(RAPIER.ColliderDesc.ball(3).setTranslation(0, 2, 0)), withSensor);

    assert.ok(Math.abs(withSensor.mass() - bare.mass()) < 1e-9, `${withSensor.mass()} vs ${bare.mass()}`);
    const a = withSensor.localCom();
    const b = bare.localCom();
    assert.ok(Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.z - b.z) < 1e-9, "center of mass unchanged");
    world.free();
});

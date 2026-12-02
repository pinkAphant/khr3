import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import RAPIER from "@dimforge/rapier3d-compat";
import {
    applyFlapAerodynamics,
    applyFlapSurfaceAerodynamics,
    evaluateFlapAerodynamics,
    evaluateFlapSurfaceAerodynamics,
    type FlapAerodynamicsInput,
    type FlapAerodynamicsOutput,
} from "../src/flapAerodynamics.ts";

function makeInput(): FlapAerodynamicsInput {
    return {
        velocity: new THREE.Vector3(0, 0, 40),
        airDensity: 1.225,
        wingArea: 16.8,
        aspectRatio: 6.5,
        stallAngle: 0.32,
        left: { angle: -0.45, offset: new THREE.Vector3(2.4, 1, -0.6), attached: true },
        right: { angle: -0.45, offset: new THREE.Vector3(-2.4, 1, -0.6), attached: true },
    };
}

function makeOutput(): FlapAerodynamicsOutput {
    return { force: new THREE.Vector3(), torque: new THREE.Vector3() };
}

function close(actual: number, expected: number, tolerance = 1e-9): void {
    assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} != ${expected}`);
}

test("neutral, stationary, vacuum, and detached flaps produce no incremental force", () => {
    const input = makeInput();
    const output = makeOutput();
    output.force.set(9, 9, 9);
    output.torque.set(9, 9, 9);

    input.left.angle = 0;
    input.right.angle = 0;
    evaluateFlapAerodynamics(input, output);
    assert.deepEqual(output.force.toArray(), [0, 0, 0]);
    assert.deepEqual(output.torque.toArray(), [0, 0, 0]);

    input.left.angle = -0.45;
    input.right.angle = -0.45;
    input.velocity.set(0, 0, 0);
    evaluateFlapAerodynamics(input, output);
    assert.deepEqual(output.force.toArray(), [0, 0, 0]);

    input.velocity.set(0, 0, 40);
    input.airDensity = 0;
    evaluateFlapAerodynamics(input, output);
    assert.deepEqual(output.force.toArray(), [0, 0, 0]);

    input.airDensity = 1.225;
    input.left.attached = false;
    input.right.attached = false;
    evaluateFlapAerodynamics(input, output);
    assert.deepEqual(output.force.toArray(), [0, 0, 0]);
    assert.deepEqual(output.torque.toArray(), [0, 0, 0]);
});

test("symmetric trailing-edge-down flaps add lift and drag with nose-down pitch", () => {
    const input = makeInput();
    const output = makeOutput();
    evaluateFlapAerodynamics(input, output);

    assert.ok(output.force.y > 0, `expected positive lift, got ${output.force.y}`);
    assert.ok(output.force.z < 0, `expected aft drag, got ${output.force.z}`);
    assert.ok(output.torque.x > 0, `expected nose-down pitch, got ${output.torque.x}`);
    close(output.force.x, 0);
    close(output.torque.y, 0);
    close(output.torque.z, 0);
});

test("equal and opposite differential deflection rolls without symmetric pitch", () => {
    const input = makeInput();
    input.left.angle = -0.5;
    input.right.angle = 0.5;
    input.left.offset.y = input.right.offset.y = 0;
    const output = makeOutput();
    evaluateFlapAerodynamics(input, output);

    assert.ok(output.torque.z > 0, `expected rightward roll, got ${output.torque.z}`);
    close(output.force.y, 0, 1e-8);
    close(output.torque.x, 0, 1e-8);
    assert.ok(output.force.z < 0, "differential flap drag must remain finite and aft");
});

test("flap lift attenuates after stall while drag remains finite", () => {
    const attachedInput = makeInput();
    const stalledInput = makeInput();
    const alpha = 0.65;
    stalledInput.velocity.set(0, -40 * Math.sin(alpha), 40 * Math.cos(alpha));
    const attached = makeOutput();
    const stalled = makeOutput();
    evaluateFlapAerodynamics(attachedInput, attached);
    evaluateFlapAerodynamics(stalledInput, stalled);

    assert.ok(stalled.force.length() > 0);
    assert.ok(Number.isFinite(stalled.force.length()) && Number.isFinite(stalled.torque.length()));
    assert.ok(Math.abs(stalled.force.y) < Math.abs(attached.force.y));
    const attachedDrag = -attached.force.dot(attachedInput.velocity) / 40;
    const stalledDrag = -stalled.force.dot(stalledInput.velocity) / 40;
    assert.ok(stalledDrag > attachedDrag, "post-stall flap drag must increase with flow inclination");
});

test("increasing symmetric deflection increases attached-flow lift and drag", () => {
    const input = makeInput();
    const small = makeOutput();
    const large = makeOutput();
    input.left.angle = input.right.angle = -0.15;
    evaluateFlapAerodynamics(input, small);
    input.left.angle = input.right.angle = -0.5;
    evaluateFlapAerodynamics(input, large);

    assert.ok(large.force.y > small.force.y);
    assert.ok(large.force.z < small.force.z);
});

test("Rapier integrates flap impulses into physical lift and pitching motion", async () => {
    await RAPIER.init();
    const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
    const makeBody = () => {
        const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setLinvel(0, 0, 40));
        world.createCollider(RAPIER.ColliderDesc.ball(0.5).setMass(1000), body);
        return body;
    };
    const neutral = makeBody();
    const deployed = makeBody();
    const neutralInput = makeInput();
    neutralInput.left.angle = neutralInput.right.angle = 0;
    const deployedInput = makeInput();
    const output = makeOutput();
    const orientation = new THREE.Quaternion();

    applyFlapAerodynamics(neutral, orientation, neutralInput, output, world.timestep);
    applyFlapAerodynamics(deployed, orientation, deployedInput, output, world.timestep);
    world.step();

    assert.ok(deployed.linvel().y > neutral.linvel().y + 1e-6);
    assert.ok(deployed.linvel().z < neutral.linvel().z);
    assert.ok(deployed.angvel().x > 1e-6);
    assert.ok(Math.abs(deployed.angvel().z) < 1e-8);
    world.free();
});

test("individual surface loads can be applied directly to an articulated flap body", async () => {
    const input = makeInput();
    const force = new THREE.Vector3();
    evaluateFlapSurfaceAerodynamics(input, input.left, force);
    assert.ok(force.y > 0);
    assert.ok(force.z < 0);
    close(force.x, 0);

    await RAPIER.init();
    const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
    const flap = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setLinvel(0, 0, 40));
    world.createCollider(RAPIER.ColliderDesc.cuboid(1.2, 0.03, 0.16).setMass(12), flap);
    applyFlapSurfaceAerodynamics(flap, new THREE.Quaternion(), input, input.left, force, world.timestep);
    world.step();

    assert.ok(flap.linvel().y > 0);
    assert.ok(flap.linvel().z < 40);
    assert.ok(Math.abs(flap.angvel().x) < 1e-8, "center-of-pressure impulse should not invent local flap torque");
    world.free();
});

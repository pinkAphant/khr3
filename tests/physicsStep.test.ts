import assert from "node:assert/strict";
import { test } from "node:test";
import RAPIER from "@dimforge/rapier3d-compat";
import { resolvePhysicsStep } from "../src/physicsStep.ts";

function close(actual: number, expected: number): void {
    assert.ok(Math.abs(actual - expected) <= 1e-6, `${actual} != ${expected}`);
}

test("pause, clamp, scale, and a zero delta produce one dt", () => {
    assert.equal(resolvePhysicsStep(true, 1 / 60, 1, 1 / 30), 0);
    assert.equal(resolvePhysicsStep(false, 1 / 60, 1, 1 / 30), 1 / 60);
    assert.equal(resolvePhysicsStep(false, 0.1, 1, 1 / 30), 1 / 30);
    assert.equal(resolvePhysicsStep(false, 1 / 60, 0.5, 1 / 30), 1 / 120);
    assert.equal(resolvePhysicsStep(false, 1 / 60, 0, 1 / 30), 0);
    assert.equal(resolvePhysicsStep(false, 0, 1, 1 / 30), 0);
    assert.equal(resolvePhysicsStep(false, Number.NaN, 1, 1 / 30), 0);
});

test("beforeStep sees the dt of the single step; pause holds the body; resume steps once", async () => {
    await RAPIER.init();
    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(0, 2, 0));
    world.createCollider(RAPIER.ColliderDesc.ball(0.2), body);

    const frame = (paused: boolean, delta: number): number => {
        const stepDt = resolvePhysicsStep(paused, delta, 1, 1 / 30);
        world.timestep = stepDt;
        const seenByBeforeStep = world.timestep;
        if (stepDt > 0) {
            world.timestep = Math.min(stepDt, 0.5);
            close(world.timestep, seenByBeforeStep);
            world.step();
        }
        return seenByBeforeStep;
    };

    assert.equal(frame(true, 1 / 60), 0);
    assert.equal(body.translation().y, 2);

    close(frame(false, 1 / 60), 1 / 60);
    const afterOne = body.translation().y;
    assert.ok(afterOne < 2, `expected the body to fall, y=${afterOne}`);

    assert.equal(frame(true, 1 / 60), 0);
    assert.equal(body.translation().y, afterOne);

    close(frame(false, 0.2), 1 / 30);
    assert.ok(body.translation().y < afterOne);
    world.free();
});

test("beforeStep custom gravity deflects on step 0, holds velocity across pause, and bounds a Keplerian orbit", async () => {
    await RAPIER.init();
    const mu = 400;
    const r0 = 10;
    const vCircular = Math.sqrt(mu / r0);

    const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
    const orbiter = world.createRigidBody(
        RAPIER.RigidBodyDesc.dynamic().setTranslation(r0, 0, 0).setLinvel(0, 0, vCircular),
    );
    world.createCollider(RAPIER.ColliderDesc.ball(0.25).setMass(10), orbiter);

    const applyCentralGravity = (rb: RAPIER.RigidBody, dt: number): void => {
        const p = rb.translation();
        const r2 = p.x * p.x + p.y * p.y + p.z * p.z;
        const r = Math.sqrt(r2);
        const scale = (-mu * rb.mass() * dt) / (r2 * r);
        rb.applyImpulse({ x: p.x * scale, y: p.y * scale, z: p.z * scale }, true);
    };

    const stepFrame = (paused: boolean, delta: number): void => {
        const stepDt = resolvePhysicsStep(paused, delta, 1, 1 / 30);
        world.timestep = stepDt;
        if (stepDt > 0) {
            applyCentralGravity(orbiter, world.timestep);
            world.step();
        }
    };

    // Paused frame leaves position and velocity untouched.
    stepFrame(true, 1 / 60);
    close(orbiter.translation().x, r0);
    close(orbiter.linvel().x, 0);
    close(orbiter.linvel().z, vCircular);

    // Step 0 applies inward centripetal impulse BEFORE world.step() integrates position (symplectic Euler).
    stepFrame(false, 1 / 60);
    assert.ok(orbiter.linvel().x < 0, `expected negative radial vx on step 0, got ${orbiter.linvel().x}`);
    assert.ok(orbiter.translation().x < r0, `expected inward radial deflection on step 0, got ${orbiter.translation().x}`);

    // Integrate ~10 full Keplerian orbits and verify radius and specific orbital energy stay bounded.
    const e0 = 0.5 * vCircular * vCircular - mu / r0;
    for (let i = 0; i < 6000; i++) {
        stepFrame(false, 1 / 60);
    }

    const p = orbiter.translation();
    const v = orbiter.linvel();
    const rFinal = Math.hypot(p.x, p.y, p.z);
    const vSq = v.x * v.x + v.y * v.y + v.z * v.z;
    const eFinal = 0.5 * vSq - mu / rFinal;

    assert.ok(Math.abs(rFinal - r0) < 0.08, `expected bounded circular orbit radius near ${r0}, got ${rFinal}`);
    assert.ok(Math.abs(eFinal - e0) < 0.25, `expected bounded specific orbital energy near ${e0}, got ${eFinal}`);

    world.free();
});

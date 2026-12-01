import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { refreshWheelContactVelocity } from "../src/wheelContactVelocity.ts";

test("wheel damping uses the current COM-relative mount velocity and preserves platform motion", () => {
    const quaternion = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    const wheel = {
        rayOriginVel: new THREE.Vector3(8, 9, 10),
        rayHitPointVel: new THREE.Vector3(7, 8, 9),
    };
    const platformVelocity = wheel.rayOriginVel.clone().sub(wheel.rayHitPointVel);
    const body = {
        position: new THREE.Vector3(10, 20, 30),
        quaternion,
        centerOfMass: new THREE.Vector3(0.2, 0.1, -0.3),
        linearVelocity: new THREE.Vector3(2, -3, 4),
        angularVelocity: new THREE.Vector3(0.5, -0.25, 0.75),
    };
    const mountLocal = new THREE.Vector3(1, -0.5, 2);
    const worldMount = mountLocal.clone().applyQuaternion(quaternion).add(body.position);
    const worldCom = body.centerOfMass.clone().applyQuaternion(quaternion).add(body.position);
    const expected = body.linearVelocity.clone().add(
        body.angularVelocity.clone().cross(worldMount.sub(worldCom)),
    );

    refreshWheelContactVelocity(wheel, mountLocal, body);

    assert.ok(wheel.rayOriginVel.distanceTo(expected) < 1e-12);
    assert.ok(wheel.rayHitPointVel.distanceTo(expected.clone().sub(platformVelocity)) < 1e-12);
});

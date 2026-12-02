import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { createComChassisFrame } from "../src/vehicleFrame.ts";
import type { LumpedMassProps } from "../src/inertia.ts";

function close(actual: number, expected: number, tolerance = 1e-9): void {
    assert.ok(Math.abs(actual - expected) <= tolerance, `${actual} != ${expected}`);
}

test("ecctrl chassis frame preserves asset pose while centering a nonzero authored COM", () => {
    const mass: LumpedMassProps = {
        mass: 633,
        com: [1, 2, 3],
        inertia: [120, 240, 360],
        inertiaFrame: [0, 0, 0, 1],
    };
    const assetPosition: [number, number, number] = [10, 20, 30];
    const assetQuaternion = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), Math.PI / 2);
    const frame = createComChassisFrame(mass, assetPosition, assetQuaternion.toArray());

    assert.deepEqual(frame.mass.com, [0, 0, 0]);
    assert.equal(frame.mass.mass, mass.mass);
    assert.deepEqual(frame.mass.inertia, mass.inertia);
    assert.deepEqual(frame.mass.inertiaFrame, mass.inertiaFrame);
    assert.deepEqual(frame.assetOffset, [-1, -2, -3]);
    assert.deepEqual(frame.quaternion, assetQuaternion.toArray());
    close(frame.position[0], 8);
    close(frame.position[1], 21);
    close(frame.position[2], 33);

    const attachmentAsset = new THREE.Vector3(2, 0.5, -1);
    const attachmentBody = attachmentAsset.clone().add(new THREE.Vector3().fromArray(frame.assetOffset));
    const roundTrip = attachmentBody.applyQuaternion(assetQuaternion).add(new THREE.Vector3().fromArray(frame.position));
    const expected = attachmentAsset.applyQuaternion(assetQuaternion).add(new THREE.Vector3().fromArray(assetPosition));
    assert.ok(roundTrip.distanceTo(expected) < 1e-9);
});

test("an already centered COM leaves the chassis spawn unchanged", () => {
    const mass: LumpedMassProps = { mass: 100, com: [0, 0, 0], inertia: [1, 2, 3], inertiaFrame: [0, 0, 0, 1] };
    const frame = createComChassisFrame(mass, [4, 5, 6], [0, 0, 0, 1]);
    assert.deepEqual(frame.position, [4, 5, 6]);
    assert.deepEqual(frame.assetOffset, [0, 0, 0]);
    assert.equal(frame.mass, mass);
});

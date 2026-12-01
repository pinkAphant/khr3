import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { planVehicleJointParts } from "../src/vehicleJoints.tsx";
import type { KhrBodySpec } from "../src/types.ts";

function body(nodeName: string, position: [number, number, number], connectedNodeName?: string): KhrBodySpec {
    return {
        nodeName,
        object: new THREE.Group(),
        isKinematic: false,
        hasExplicitMotion: true,
        mass: 10,
        centerOfMass: [0, 0, 0],
        inertiaDiagonal: [1, 1, 1],
        inertiaOrientation: [0, 0, 0, 1],
        localPosition: position,
        localQuaternion: [0, 0, 0, 1],
        colliders: [],
        joint: connectedNodeName ? {
            connectedNodeName,
            kind: "revolute",
            axis: [1, 0, 0],
            limits: [-1, 1],
        } : null,
    } as KhrBodySpec;
}

test("COM chassis offset moves root joint anchors without changing nested relative transforms", () => {
    const parts = planVehicleJointParts([
        body("root", [0, 0, 0]),
        body("panel", [2, 1, -1], "root"),
        body("nested", [2.5, 1.5, -1], "panel"),
    ], [-1, -2, -3]);

    assert.equal(parts.length, 2);
    assert.deepEqual(parts[0].restRelChassisPos, [1, -1, -4]);
    assert.deepEqual(parts[0].restRelRootPos, [1, -1, -4]);
    assert.deepEqual(parts[0].restRelParentPos, [1, -1, -4]);
    assert.deepEqual(parts[1].restRelChassisPos, [1.5, -0.5, -4]);
    assert.deepEqual(parts[1].restRelParentPos, [0.5, 0.5, 0]);
});

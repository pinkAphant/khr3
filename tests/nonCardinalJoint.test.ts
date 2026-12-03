import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { decodeJoint } from "../src/decoders.ts";
import { createRapierImpulseJoint } from "../src/joints.ts";

test("non-cardinal revolute joint configures the drive on its dominant free axis", () => {
    const parent = new THREE.Group();
    const child = new THREE.Group();
    parent.add(child);
    const joint = decodeJoint([{
        limits: [
            { linearAxes: [0, 1, 2], min: 0, max: 0 },
            { angularAxes: [0, 2], min: 0, max: 0 },
        ],
        drives: [{ type: "angular", axis: 1, mode: "force", velocityTarget: 1 }],
        extras: { jointAxis: [0.1, 1, 0] },
    }], 0, "Child", parent, child, false, null, "Parent");

    let configured = false;
    const imp = {
        setContactsEnabled() {},
        configureMotorModel() { configured = true; },
        configureMotorVelocity() {},
        configureMotorPosition() {},
        configureMotor() {},
    };
    const rapier = {
        JointData: { revolute: () => ({}) },
        MotorModel: { ForceBased: 0, AccelerationBased: 1 },
    };
    const world = { createImpulseJoint: () => imp };

    createRapierImpulseJoint(
        rapier as never,
        world as never,
        {} as never,
        {} as never,
        joint,
        [0, 0, 0],
        [0, 0, 0],
        joint.axis,
        joint.axis,
        [0, 0, 0, 1],
    );
    assert.equal(configured, true);
});

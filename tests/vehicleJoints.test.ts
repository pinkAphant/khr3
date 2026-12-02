import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import {
    DETACHED_PANEL_INTERACTION_GROUPS,
    allocateVehiclePanelSlot,
    attachedPanelInteractionGroupsForSlot,
    isAttachedPanelInteractionGroups,
    releaseVehiclePanelSlot,
} from "../src/joints.ts";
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
        colliders: connectedNodeName
            ? [{ shape: { type: "box", size: [0.5, 0.5, 0.5] }, localPosition: [0, 0, 0], localQuaternion: [0, 0, 0, 1] }]
            : [],
        joint: connectedNodeName ? {
            connectedNodeName,
            kind: "revolute",
            axis: [1, 0, 0],
            limits: [-1, 1],
            drives: [],
            drive: null,
            enableCollision: false,
            index: 0,
            nodeName,
            anchor1: position,
            anchor2: [0, 0, 0],
            role: nodeName,
        } : null,
        role: connectedNodeName ? nodeName : null,
    } as KhrBodySpec;
}

function rapierGroupsCollide(a: number, b: number): boolean {
    const aMem = (a >>> 16) & 0xffff;
    const aFlt = a & 0xffff;
    const bMem = (b >>> 16) & 0xffff;
    const bFlt = b & 0xffff;
    return (aMem & bFlt) !== 0 && (bMem & aFlt) !== 0;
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

test("per-vehicle panel slots ignore same-car sibling panels while colliding across distinct cars and world", () => {
    const worldToken = {};
    const slotA = allocateVehiclePanelSlot(worldToken);
    const slotB = allocateVehiclePanelSlot(worldToken);
    assert.notEqual(slotA, slotB);

    const groupsA = attachedPanelInteractionGroupsForSlot(slotA);
    const groupsB = attachedPanelInteractionGroupsForSlot(slotB);
    const worldDefault = 0x0001ffff;

    assert.equal(isAttachedPanelInteractionGroups(groupsA), true);
    assert.equal(isAttachedPanelInteractionGroups(groupsB), true);
    assert.equal(isAttachedPanelInteractionGroups(DETACHED_PANEL_INTERACTION_GROUPS), false);

    // Same-car sibling panels do not fight each other while attached
    assert.equal(rapierGroupsCollide(groupsA, groupsA), false);
    assert.equal(rapierGroupsCollide(groupsB, groupsB), false);

    // Panels on Car A and Car B DO collide door-to-door / bumper-to-door
    assert.equal(rapierGroupsCollide(groupsA, groupsB), true);
    assert.equal(rapierGroupsCollide(groupsA, worldDefault), true);
    assert.equal(rapierGroupsCollide(groupsA, DETACHED_PANEL_INTERACTION_GROUPS), true);

    const plannedA = planVehicleJointParts([body("root", [0, 0, 0]), body("door_fl", [1, 0, 0], "root")], [0, 0, 0], groupsA);
    const plannedB = planVehicleJointParts([body("root", [0, 0, 0]), body("door_fl", [1, 0, 0], "root")], [0, 0, 0], groupsB);
    assert.equal(plannedA[0].colliders[0].spec.collisionGroups, groupsA);
    assert.equal(plannedB[0].colliders[0].spec.collisionGroups, groupsB);

    releaseVehiclePanelSlot(worldToken, slotA);
    assert.equal(allocateVehiclePanelSlot(worldToken), slotA);
    releaseVehiclePanelSlot(worldToken, slotA);
    releaseVehiclePanelSlot(worldToken, slotB);
});

import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { decodeCollisionGroups, decodeJoint, decodePhysicsMaterial } from "../src/decoders.ts";
import { exportKhrGlb } from "../src/exporter.ts";
import { GLB_BIN_CHUNK, packJsonToGlb, parseGlbJson, patchGlbJsonChunk, validateGlbHeader } from "../src/glb.ts";

test("GLB declared length must equal the supplied byte length", () => {
    const glb = packJsonToGlb({ asset: { version: "2.0" } });
    new DataView(glb).setUint32(8, glb.byteLength + 4, true);
    assert.throws(() => validateGlbHeader(glb), /length/i);
});

test("JSON patching preserves every non-JSON chunk", () => {
    const json = packJsonToGlb({ asset: { version: "2.0" } });
    const extra = new Uint8Array(24);
    const dv = new DataView(extra.buffer);
    dv.setUint32(0, 4, true);
    dv.setUint32(4, GLB_BIN_CHUNK, true);
    dv.setUint32(12, 4, true);
    dv.setUint32(16, 0x54534554, true);
    extra.set([1, 2, 3, 4], 8);
    extra.set([5, 6, 7, 8], 20);
    const source = new Uint8Array(json.byteLength + extra.byteLength);
    source.set(new Uint8Array(json));
    source.set(extra, json.byteLength);
    new DataView(source.buffer).setUint32(8, source.byteLength, true);

    const patched = patchGlbJsonChunk(source, (gltf) => { gltf.extras = { kept: true }; });
    assert.equal(patched.byteLength % 4, 0);
    const jsonLen = validateGlbHeader(patched);
    const tail = new Uint8Array(patched, 20 + jsonLen);
    assert.equal(tail.byteLength, extra.byteLength);
    assert.deepEqual(tail, extra);
    assert.deepEqual(parseGlbJson(patched).extras, { kept: true });
});

test("physics material decoding preserves static and dynamic friction", () => {
    const decoded = decodePhysicsMaterial([{ staticFriction: 0.8, dynamicFriction: 0.35 }], 0, "Body");
    assert.equal(decoded.staticFriction, 0.8);
    assert.equal(decoded.dynamicFriction, 0.35);
});

test("omitted collisionSystems uses default membership instead of zero", () => {
    const [groups] = decodeCollisionGroups([{ collideWithSystems: ["default"] }]);
    assert.equal(groups >>> 16, 1);
    assert.equal(groups & 0xffff, 1);
});

test("joint decoding rejects a drive with incompatible type or axis", () => {
    const parent = new THREE.Group();
    const child = new THREE.Group();
    parent.add(child);
    assert.throws(() => decodeJoint([{
        limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: [1, 2], min: 0, max: 0 }],
        drives: [{ type: "linear", axis: 1, mode: "force", velocityTarget: 1 }],
    }], 0, "Child", parent, child, false, null, "Parent"), /drive/i);
});

test("joint export rejects a drive with incompatible type or axis", async () => {
    const root = new THREE.Group();
    root.name = "Root";
    const child = new THREE.Group();
    child.name = "Child";
    root.add(child);
    await assert.rejects(exportKhrGlb(root, [
        { nodeName: "Root", motion: { isKinematic: true } },
        { nodeName: "Child", motion: { mass: 1 }, joint: {
            connectedNodeName: "Root", kind: "revolute", axis: [1, 0, 0],
            drive: { type: "angular", axis: 2, mode: "force", velocityTarget: 1 },
        } },
    ]), /drive.*axis|axis.*drive/i);
});

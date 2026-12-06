import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import {
    captureSubtreeOrigins,
    registerMountedSubtree,
    restoreSubtreeOrigin,
} from "../src/clone.js";
import { exportReplayGlb, KhrReplayRecorder } from "../src/index.js";

interface ExportedGltf {
    nodes?: Array<{ name?: string }>;
    animations?: Array<{
        channels: Array<{ target: { node: number; path: string } }>;
    }>;
}

function readGltfJson(glb: ArrayBuffer): ExportedGltf {
    const jsonLength = new DataView(glb).getUint32(12, true);
    return JSON.parse(new TextDecoder().decode(new Uint8Array(glb, 20, jsonLength))) as ExportedGltf;
}

test("exportReplayGlb keeps animation channels for a registered mounted subtree", async () => {
    const root = new THREE.Group();
    root.name = "MountedVehicle";
    const child = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
    child.name = "MountedRotor";
    root.add(child);

    const mountedPart = new THREE.Group();
    mountedPart.name = "MountedPart";
    root.add(mountedPart);
    const mountedSlot = new THREE.Group();
    const origin = captureSubtreeOrigins([mountedPart], root).get(mountedPart)!;
    root.remove(mountedPart);
    mountedSlot.add(mountedPart);

    const unregister = registerMountedSubtree(root, () => {
        const position = mountedPart.position.clone();
        const quaternion = mountedPart.quaternion.clone();
        const scale = mountedPart.scale.clone();
        if (mountedPart.parent === mountedSlot)
            mountedSlot.remove(mountedPart);
        restoreSubtreeOrigin(mountedPart, origin);
        return () => {
            if (origin.origParent)
                origin.origParent.remove(mountedPart);
            mountedPart.position.copy(position);
            mountedPart.quaternion.copy(quaternion);
            mountedPart.scale.copy(scale);
            mountedSlot.add(mountedPart);
        };
    });

    const sourceUuid = child.uuid;
    try {
        const recorder = new KhrReplayRecorder();
        recorder.captureObject(child.name, child, 0);
        child.position.set(1, 2, 3);
        child.quaternion.setFromEuler(new THREE.Euler(0.25, 0.5, 0.75));
        recorder.captureObject(child.name, child, 0.5);

        const gltf = readGltfJson(await exportReplayGlb(recorder, root));
        const channels = gltf.animations?.[0]?.channels ?? [];
        assert.equal(channels.length, 2, "mounted child position and quaternion channels must survive export");
        assert.deepEqual(new Set(channels.map((channel) => channel.target.path)), new Set(["translation", "rotation"]));
        for (const channel of channels) {
            assert.equal(gltf.nodes?.[channel.target.node]?.name, child.name);
        }
        assert.equal(child.uuid, sourceUuid, "export must not change runtime scene UUIDs");
        assert.equal(mountedPart.parent, mountedSlot, "export must restore the live mounted subtree");
    }
    finally {
        unregister();
        if (mountedPart.parent === mountedSlot)
            mountedSlot.remove(mountedPart);
        restoreSubtreeOrigin(mountedPart, origin);
        child.geometry.dispose();
    }
});

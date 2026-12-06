import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
    KhrReplayRecorder,
    KhrValidationError,
    ensureHeadlessFileReader,
    exportReplayGlb,
    getReplayNodePath,
    inspectAndNormalizeSiAsset,
} from "../src/index.js";

function getSkinnedWorldVertices(mesh: THREE.SkinnedMesh): THREE.Vector3[] {
    mesh.updateMatrixWorld(true);
    const posAttr = mesh.geometry.getAttribute("position");
    const out: THREE.Vector3[] = [];
    for (let i = 0; i < posAttr.count; i++) {
        const v = new THREE.Vector3();
        mesh.getVertexPosition(i, v);
        v.applyMatrix4(mesh.matrixWorld);
        out.push(v);
    }
    return out;
}

function buildThreeBoneSkinnedRig(bindBeforeWrap: boolean): {
    wrapper: THREE.Group;
    skinnedMesh: THREE.SkinnedMesh;
    bones: [THREE.Bone, THREE.Bone, THREE.Bone];
} {
    const geo = new THREE.BoxGeometry(20, 120, 20, 1, 4, 1);
    geo.translate(0, 60, 0);
    const posAttr = geo.getAttribute("position");
    const skinIndices = new Float32Array(posAttr.count * 4);
    const skinWeights = new Float32Array(posAttr.count * 4);
    for (let i = 0; i < posAttr.count; i++) {
        const y = posAttr.getY(i);
        const off = i * 4;
        if (y < 40) {
            skinIndices[off] = 0;
            skinWeights[off] = 1;
        }
        else if (y < 80) {
            skinIndices[off] = 0;
            skinIndices[off + 1] = 1;
            skinWeights[off] = 0.25;
            skinWeights[off + 1] = 0.75;
        }
        else {
            skinIndices[off] = 1;
            skinIndices[off + 1] = 2;
            skinWeights[off] = 0.2;
            skinWeights[off + 1] = 0.8;
        }
    }
    geo.setAttribute("skinIndex", new THREE.BufferAttribute(skinIndices, 4));
    geo.setAttribute("skinWeight", new THREE.BufferAttribute(skinWeights, 4));

    const b0 = new THREE.Bone();
    b0.name = "RootBone";
    b0.position.set(0, 0, 0);
    const b1 = new THREE.Bone();
    b1.name = "MidBone";
    b1.position.set(0, 40, 0);
    b1.rotation.z = 0.35;
    const b2 = new THREE.Bone();
    b2.name = "TipBone";
    b2.position.set(0, 40, 0);
    b2.rotation.x = -0.28;
    b0.add(b1);
    b1.add(b2);

    const bones: [THREE.Bone, THREE.Bone, THREE.Bone] = [b0, b1, b2];
    const skeleton = new THREE.Skeleton(bones);
    const skinnedMesh = new THREE.SkinnedMesh(geo, new THREE.MeshStandardMaterial());
    skinnedMesh.name = "SkinnedBody";
    skinnedMesh.add(b0);

    const wrapper = new THREE.Group();
    wrapper.name = "WrapperRoot";
    wrapper.position.set(1.5, 0.25, -0.75);
    wrapper.rotation.set(0, Math.PI / 6, 0);
    wrapper.scale.setScalar(0.01);

    if (bindBeforeWrap) {
        skinnedMesh.updateMatrixWorld(true);
        skeleton.calculateInverses();
        skinnedMesh.bind(skeleton, skinnedMesh.matrixWorld.clone());
        wrapper.add(skinnedMesh);
    }
    else {
        wrapper.add(skinnedMesh);
        wrapper.updateMatrixWorld(true);
        skeleton.calculateInverses();
        skinnedMesh.bind(skeleton, skinnedMesh.matrixWorld.clone());
    }

    // Pose the joints after binding so rotated pose must also survive normalization.
    b1.rotation.z += 0.22;
    b2.rotation.x -= 0.18;
    wrapper.updateMatrixWorld(true);
    return { wrapper, skinnedMesh, bones };
}

test("gate preserves articulated door and socket pivots during bake", () => {
    const root = new THREE.Group();
    root.name = "CarRoot";
    root.scale.setScalar(0.01);

    const chassis = new THREE.Mesh(new THREE.BoxGeometry(180, 120, 420));
    chassis.name = "Chassis";
    chassis.position.set(0, 60, 0);

    const doorFl = new THREE.Group();
    doorFl.name = "door_fl";
    doorFl.position.set(-90, 70, 60);
    doorFl.rotation.set(0, 0.15, 0);
    const doorMesh = new THREE.Mesh(new THREE.BoxGeometry(10, 60, 90));
    doorMesh.name = "door_fl_panel";
    doorMesh.position.set(0, 0, -45);
    doorFl.add(doorMesh);

    const socket = new THREE.Object3D();
    socket.name = "Socket_Handle";
    socket.position.set(-2, 5, -75);
    doorFl.add(socket);

    root.add(chassis, doorFl);

    const res = inspectAndNormalizeSiAsset(root, { min: 1.5, max: 6.0 }, { bake: true, groundAndCenter: false });
    assert.equal(res.valid, true, `Expected valid gate result, got issues: ${res.issues.join("; ")}`);
    assert.ok(res.sizeM[0] > 1.8 && res.sizeM[0] < 2.1, `sizeM[0]=${res.sizeM[0]}`);
    assert.ok(Math.abs(res.sizeM[2] - 4.2) < 1e-3);
    assert.equal(root.scale.x, 1);
    assert.equal(root.position.lengthSq(), 0);
    assert.equal(doorFl.scale.x, 1);
    // Child pivots must remain non-zero and scaled cleanly into metres!
    assert.ok(Math.abs(doorFl.position.x + 0.9) < 1e-4, `door_fl.position.x=${doorFl.position.x}`);
    assert.ok(Math.abs(doorFl.position.y - 0.7) < 1e-4, `door_fl.position.y=${doorFl.position.y}`);
    assert.ok(Math.abs(doorFl.position.z - 0.6) < 1e-4, `door_fl.position.z=${doorFl.position.z}`);
    assert.ok(Math.abs(doorFl.rotation.y - 0.15) < 1e-4);
    assert.ok(Math.abs(socket.position.z + 0.75) < 1e-4, `socket.position.z=${socket.position.z}`);
});

test("gate preserves SkinnedMesh bind matrices and world getVertexPosition within 1e-4 m", () => {
    for (const bindBeforeWrap of [false, true]) {
        const { wrapper, skinnedMesh, bones } = buildThreeBoneSkinnedRig(bindBeforeWrap);
        const beforeVerts = getSkinnedWorldVertices(skinnedMesh);

        const res = inspectAndNormalizeSiAsset(
            wrapper,
            { min: 0.5, max: 3.0 },
            { bake: true, groundAndCenter: false },
        );

        assert.equal(res.valid, true, `bindBeforeWrap=${bindBeforeWrap} failed: ${res.issues.join("; ")}`);
        assert.ok(Math.abs(res.scaleApplied - 0.01) < 1e-6, `scaleApplied=${res.scaleApplied}`);
        assert.equal(wrapper.scale.x, 1);
        assert.equal(skinnedMesh.scale.x, 1);
        for (const b of bones) {
            assert.equal(b.scale.x, 1);
            assert.equal(b.scale.y, 1);
            assert.equal(b.scale.z, 1);
        }

        const afterVerts = getSkinnedWorldVertices(skinnedMesh);
        assert.equal(afterVerts.length, beforeVerts.length);
        let maxErr = 0;
        for (let i = 0; i < beforeVerts.length; i++) {
            const err = beforeVerts[i].distanceTo(afterVerts[i]);
            if (err > maxErr)
                maxErr = err;
        }
        assert.ok(maxErr < 1e-4, `bindBeforeWrap=${bindBeforeWrap}: max world vertex error ${maxErr} >= 1e-4 m`);
    }
});

test("gate reports nested descendant scale and explicit/heuristic sourceUnit metadata", () => {
    const root = new THREE.Group();
    root.name = "NestedProp";
    const mid = new THREE.Group();
    mid.name = "Mid";
    mid.scale.setScalar(0.5);
    const leaf = new THREE.Mesh(new THREE.BoxGeometry(100, 200, 400));
    leaf.name = "Leaf";
    leaf.scale.setScalar(2.0);
    mid.add(leaf);
    root.add(mid);

    const res = inspectAndNormalizeSiAsset(root, { min: 1.0, max: 6.0 }, { sourceUnit: "cm" });
    assert.equal(res.valid, true, `issues: ${res.issues.join("; ")}`);
    assert.equal(res.detectedUnit, "cm");
    assert.equal(res.unitConfidence, "explicit");
    assert.ok(Math.abs(res.worldScaleFactor - 0.01) < 1e-5, `worldScaleFactor=${res.worldScaleFactor}`);
    assert.ok(Math.abs(res.scaleApplied - 0.01) < 1e-5, `scaleApplied=${res.scaleApplied}`);
    assert.equal(res.maxDescendantScaleBaked, 2.0);
    assert.ok(Math.abs(res.sizeM[2] - 4.0) < 1e-4);

    // Heuristic metric detection on raw unscaled cm mesh
    const cmMesh = new THREE.Mesh(new THREE.BoxGeometry(180, 140, 450));
    cmMesh.name = "MetricCar";
    const metricRes = inspectAndNormalizeSiAsset(cmMesh, { min: 2.0, max: 6.0 }, { autoScale: true });
    assert.equal(metricRes.valid, true);
    assert.equal(metricRes.detectedUnit, "cm");
    assert.equal(metricRes.unitConfidence, "metric-heuristic");
    assert.ok(Math.abs(metricRes.sizeM[2] - 4.5) < 1e-4);
});

test("replay recorder stop() blocks capturePose, captureObject, and recordFrame", () => {
    const rec = new KhrReplayRecorder();
    const obj = new THREE.Object3D();
    obj.name = "Prop";
    obj.position.set(1, 2, 3);

    rec.captureObject("Prop", obj, 0);
    rec.stop();
    obj.position.set(9, 9, 9);
    rec.captureObject("Prop", obj);
    rec.capturePose("Other", [4, 5, 6], [0, 0, 0, 1], 0.5);
    rec.recordFrame(0.025, { Prop: obj });

    const tracks = rec.getTracks();
    assert.equal(tracks.length, 1);
    assert.equal(tracks[0].times.length, 1);
    assert.deepEqual([...tracks[0].positions], [1, 2, 3]);

    rec.start();
    rec.advance(0.031);
    rec.captureObject("Prop", obj);
    assert.equal(rec.getTracks()[0].times.length, 2);
    assert.ok(Math.abs(rec.getTracks()[0].times[1] - 0.031) < 1e-6);
});

test("exportReplayGlb rejects ambiguous bare node names and round-trips duplicate names via path/uuid", async () => {
    ensureHeadlessFileReader();
    const root = new THREE.Group();
    root.name = "RaceWorld";

    const carA = new THREE.Group();
    carA.name = "Car_A";
    const wheelA = new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.35, 0.25, 8));
    wheelA.name = "wheel_fl";
    wheelA.position.set(-0.8, 0.35, 1.3);
    carA.add(wheelA);

    const carB = new THREE.Group();
    carB.name = "Car_B";
    const wheelB = new THREE.Mesh(new THREE.CylinderGeometry(0.35, 0.35, 0.25, 8));
    wheelB.name = "wheel_fl";
    wheelB.position.set(-0.8, 0.35, 1.3);
    carB.add(wheelB);

    root.add(carA, carB);

    // 1. Bare duplicate name must throw KhrValidationError
    const badRec = new KhrReplayRecorder();
    badRec.capturePose("wheel_fl", [0, 0, 0], [0, 0, 0, 1], 0);
    badRec.capturePose("wheel_fl", [0, 0, 1], [0, 0, 0, 1], 0.05);
    await assert.rejects(() => exportReplayGlb(badRec, root), KhrValidationError);

    // 2. Collision-safe captureObject / hierarchical paths round-trip through GLTFLoader onto distinct glTF node indices
    assert.equal(getReplayNodePath(wheelA, root), "Car_A/wheel_fl");
    assert.equal(getReplayNodePath(wheelB, root), "Car_B/wheel_fl");

    const goodRec = new KhrReplayRecorder();
    goodRec.captureObject(getReplayNodePath(wheelA, root), wheelA, 0);
    goodRec.captureObject(getReplayNodePath(wheelB, root), wheelB, 0);

    wheelA.position.set(-0.8, 0.55, 2.5);
    wheelA.quaternion.setFromEuler(new THREE.Euler(0.6, 0, 0));
    wheelB.position.set(-0.8, 0.15, -1.2);
    wheelB.quaternion.setFromEuler(new THREE.Euler(-0.4, 0, 0));
    goodRec.advance(0.017);
    goodRec.captureObject(getReplayNodePath(wheelA, root), wheelA);
    goodRec.captureObject(getReplayNodePath(wheelB, root), wheelB);

    const glb = await exportReplayGlb(goodRec, root, { clipName: "DualWheels" });
    const dv = new DataView(glb);
    const jsonLen = dv.getUint32(12, true);
    const rawJson = JSON.parse(new TextDecoder().decode(new Uint8Array(glb, 20, jsonLen))) as {
        nodes: Array<{ name?: string }>;
        animations: Array<{ channels: Array<{ target: { node: number; path: string } }> }>;
    };

    const targetNodeIndices = new Set(rawJson.animations[0].channels.map((c) => c.target.node));
    assert.equal(targetNodeIndices.size, 2, "Expected 2 distinct glTF node indices for Car_A/wheel_fl and Car_B/wheel_fl");
    for (const idx of targetNodeIndices) {
        assert.equal(rawJson.nodes[idx].name, "wheel_fl");
    }

    const loader = new GLTFLoader();
    const gltf = await loader.parseAsync(glb, "");
    assert.equal(gltf.animations.length, 1);
    assert.equal(gltf.animations[0].name, "DualWheels");
    assert.equal(gltf.animations[0].tracks.length, 4);
});

test("gate preserves root THREE.SkinnedMesh skeleton and vertices even with flattenHierarchy: true", () => {
    const { wrapper, skinnedMesh, bones } = buildThreeBoneSkinnedRig(false);
    // Detach skinnedMesh with wrapper transform applied directly to skinnedMesh as root
    wrapper.remove(skinnedMesh);
    skinnedMesh.position.set(0.5, 0.2, -0.3);
    skinnedMesh.rotation.set(0, 0.4, 0);
    skinnedMesh.scale.setScalar(0.01);
    skinnedMesh.updateMatrixWorld(true);
    skinnedMesh.skeleton.calculateInverses();
    skinnedMesh.bind(skinnedMesh.skeleton, skinnedMesh.matrixWorld.clone());
    bones[1].rotation.z += 0.2;
    bones[2].rotation.x -= 0.15;

    const beforeVerts = getSkinnedWorldVertices(skinnedMesh);
    const res = inspectAndNormalizeSiAsset(
        skinnedMesh,
        { min: 0.5, max: 3.0 },
        { bake: true, flattenHierarchy: true, groundAndCenter: false },
    );

    assert.equal(res.valid, true, `issues: ${res.issues.join("; ")}`);
    assert.ok(skinnedMesh.skeleton);
    assert.equal(skinnedMesh.scale.x, 1);
    assert.equal(skinnedMesh.position.lengthSq(), 0);
    for (const b of bones) {
        assert.equal(b.scale.x, 1);
        assert.equal(b.scale.y, 1);
        assert.equal(b.scale.z, 1);
    }

    const afterVerts = getSkinnedWorldVertices(skinnedMesh);
    let maxErr = 0;
    for (let i = 0; i < beforeVerts.length; i++) {
        const err = beforeVerts[i].distanceTo(afterVerts[i]);
        if (err > maxErr)
            maxErr = err;
    }
    assert.ok(maxErr < 1e-4, `Root SkinnedMesh max vertex error ${maxErr} >= 1e-4 m`);
});

test("bounded replay recorder enforces maxFrames ring eviction (droppedFrameCount === 900) and stop policy", () => {
    const ring = new KhrReplayRecorder({ maxFrames: 100, evictionPolicy: "ring" });
    assert.equal(ring.maxFrames, 100);
    assert.equal(ring.evictionPolicy, "ring");
    assert.equal(ring.maxDurationSeconds, 600);

    for (let i = 0; i < 1000; i++) {
        ring.recordFrame(0.016, {
            CarA: { position: [i, 0, 0], quaternion: [0, 0, 0, 1] },
            CarB: { position: [0, 0, i], quaternion: [0, 0, 0, 1] },
        });
    }
    assert.equal(ring.droppedFrameCount, 900);
    const ringTracks = ring.getTracks();
    assert.equal(ringTracks.length, 2);
    for (const tr of ringTracks) {
        assert.equal(tr.times.length, 100);
        // Retained samples must be the newest 100 frames (900..999) in ascending timestamp order!
        assert.ok(tr.times[0] < tr.times[99]);
        const expectedFirstX = tr.nodeName === "CarA" ? 900 : 0;
        assert.equal(tr.positions[0], expectedFirstX);
        assert.equal(tr.positions[99 * 3 + (tr.nodeName === "CarA" ? 0 : 2)], 999);
    }

    const stopper = new KhrReplayRecorder({ maxFrames: 100, evictionPolicy: "stop" });
    for (let i = 0; i < 1000; i++) {
        stopper.recordFrame(0.016, { Car: { position: [i, 0, 0], quaternion: [0, 0, 0, 1] } });
    }
    assert.equal(stopper.isRecording, false);
    assert.equal(stopper.frameCount, 100);
    assert.equal(stopper.droppedFrameCount, 0);
    const stopTracks = stopper.getTracks();
    assert.equal(stopTracks[0].times.length, 100);
    assert.equal(stopTracks[0].positions[0], 0);
    assert.equal(stopTracks[0].positions[99 * 3], 99);
});

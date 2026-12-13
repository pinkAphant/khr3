import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import {
    decodeCollisionGroups,
    decodeShape,
    encodeRgba8ToPng,
    exportKhrGlb,
    exportSceneToRawGlb,
    GLB_BIN_CHUNK,
    GLB_JSON_CHUNK,
    GLB_MAGIC,
    type KhrExportNodeSpec,
    KhrValidationError,
    loadKhrGlb,
    packJsonToGlb,
    validateKhrGlb,
} from "../src/index.js";

function makeBoxMesh(name: string, w = 1, h = 1, d = 1, mat?: THREE.Material): THREE.Mesh {
    const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), mat ?? new THREE.MeshStandardMaterial());
    mesh.name = name;
    return mesh;
}

function makeTriMeshObj(name: string): THREE.Mesh {
    const geo = new THREE.BoxGeometry(1, 1, 1);
    const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial());
    mesh.name = name;
    return mesh;
}

function crc32(bytes: Uint8Array): number {
    let c = 0xffffffff;
    for (let i = 0; i < bytes.length; i++) {
        c ^= bytes[i];
        for (let k = 0; k < 8; k++) {
            c = (c & 1) !== 0 ? (0xedb88320 ^ (c >>> 1)) : (c >>> 1);
        }
    }
    return (c ^ 0xffffffff) >>> 0;
}

function adler32(bytes: Uint8Array): number {
    let s1 = 1;
    let s2 = 0;
    for (let i = 0; i < bytes.length; i++) {
        s1 = (s1 + bytes[i]) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    return ((s2 << 16) | s1) >>> 0;
}

function decodeAndVerifyPng(png: Uint8Array): { width: number; height: number; rgba: Uint8Array; storedBlockCount: number } {
    assert.deepEqual([...png.subarray(0, 8)], [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a], "Invalid PNG signature");
    const dv = new DataView(png.buffer, png.byteOffset, png.byteLength);
    let pos = 8;
    let width = 0;
    let height = 0;
    const idatChunks: Uint8Array[] = [];
    let sawIhdr = false;
    let sawIend = false;

    while (pos < png.byteLength) {
        const len = dv.getUint32(pos, false);
        const typeBytes = png.subarray(pos + 4, pos + 8);
        const type = String.fromCharCode(...typeBytes);
        const data = png.subarray(pos + 8, pos + 8 + len);
        const expectedCrc = dv.getUint32(pos + 8 + len, false);
        const actualCrc = crc32(png.subarray(pos + 4, pos + 8 + len));
        assert.equal(actualCrc, expectedCrc, `CRC-32 mismatch on ${type} chunk`);

        if (type === "IHDR") {
            assert.equal(len, 13);
            const idv = new DataView(data.buffer, data.byteOffset, data.byteLength);
            width = idv.getUint32(0, false);
            height = idv.getUint32(4, false);
            assert.equal(data[8], 8, "Expected 8-bit depth");
            assert.equal(data[9], 6, "Expected RGBA color type 6");
            assert.equal(data[10], 0);
            assert.equal(data[11], 0);
            assert.equal(data[12], 0);
            sawIhdr = true;
        }
        else if (type === "IDAT") {
            idatChunks.push(data);
        }
        else if (type === "IEND") {
            assert.equal(len, 0);
            sawIend = true;
        }
        pos += 12 + len;
    }

    assert.equal(sawIhdr, true, "Missing IHDR");
    assert.equal(sawIend, true, "Missing IEND");
    assert.equal(pos, png.byteLength, "Trailing bytes after IEND");

    const totalIdat = idatChunks.reduce((acc, c) => acc + c.byteLength, 0);
    const zlib = new Uint8Array(totalIdat);
    let zOff = 0;
    for (const c of idatChunks) {
        zlib.set(c, zOff);
        zOff += c.byteLength;
    }

    assert.equal(zlib[0], 0x78, "Expected RFC-1950 CMF 0x78");
    assert.equal(zlib[1], 0x01, "Expected RFC-1950 FLG 0x01");
    assert.equal(((zlib[0] * 256 + zlib[1]) % 31), 0, "Invalid zlib FCHECK");

    const rawParts: Uint8Array[] = [];
    let zPos = 2;
    let storedBlockCount = 0;
    let bfinal = 0;
    while (bfinal === 0) {
        const hdr = zlib[zPos];
        bfinal = hdr & 0x01;
        const btype = (hdr >>> 1) & 0x03;
        assert.equal(btype, 0, "Expected stored DEFLATE block (BTYPE=00)");
        const len = zlib[zPos + 1] | (zlib[zPos + 2] << 8);
        const nlen = zlib[zPos + 3] | (zlib[zPos + 4] << 8);
        assert.equal((len ^ 0xffff) & 0xffff, nlen, "Invalid stored-block NLEN");
        rawParts.push(zlib.subarray(zPos + 5, zPos + 5 + len));
        zPos += 5 + len;
        storedBlockCount++;
    }
    assert.equal(zPos + 4, zlib.byteLength, "Unexpected zlib stream length before Adler-32");
    const expectedAdler = new DataView(zlib.buffer, zlib.byteOffset, zlib.byteLength).getUint32(zPos, false);

    const rawLen = rawParts.reduce((acc, p) => acc + p.byteLength, 0);
    const raw = new Uint8Array(rawLen);
    let rOff = 0;
    for (const p of rawParts) {
        raw.set(p, rOff);
        rOff += p.byteLength;
    }
    assert.equal(adler32(raw), expectedAdler, "Adler-32 checksum mismatch");

    const rowStride = width * 4;
    assert.equal(raw.byteLength, height * (1 + rowStride));
    const rgba = new Uint8Array(width * height * 4);
    for (let y = 0; y < height; y++) {
        const rowOff = y * (1 + rowStride);
        assert.equal(raw[rowOff], 0, "Expected PNG filter type 0");
        rgba.set(raw.subarray(rowOff + 1, rowOff + 1 + rowStride), y * rowStride);
    }
    return { width, height, rgba, storedBlockCount };
}

function extractGlbImagePngBytes(glb: ArrayBuffer, imageIndex: number): Uint8Array {
    const check = validateKhrGlb(glb);
    assert.equal(check.valid, true, `GLB validation failed: ${check.issues.join("; ")}`);
    const imgDef = check.gltf.images?.[imageIndex];
    assert.ok(imgDef && typeof imgDef.bufferView === "number", `Missing images[${imageIndex}].bufferView`);
    const bv = check.gltf.bufferViews?.[imgDef.bufferView];
    assert.ok(bv && typeof bv.byteLength === "number", `Missing bufferViews[${imgDef.bufferView}]`);

    const dv = new DataView(glb);
    const jsonLen = dv.getUint32(12, true);
    const binHeaderOffset = 20 + jsonLen;
    assert.equal(dv.getUint32(binHeaderOffset + 4, true), GLB_BIN_CHUNK);
    const binStart = binHeaderOffset + 8;
    const bvOffset = bv.byteOffset ?? 0;
    return new Uint8Array(glb, binStart + bvOffset, bv.byteLength);
}

test("KHR_implicit_shapes plane: infinite (0,0) & finite (10,8,doubleSided:true) round-trip + invalid rejections", async () => {
    assert.deepEqual(decodeShape({ type: "plane" }, 0), { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false });
    assert.deepEqual(decodeShape({ type: "plane", plane: { sizeX: 0, sizeZ: 0, doubleSided: true } }, 0), {
        type: "plane",
        sizeX: 0,
        sizeZ: 0,
        doubleSided: true,
    });
    assert.deepEqual(decodeShape({ type: "plane", plane: { sizeX: 10, sizeZ: 8, doubleSided: true } }, 0), {
        type: "plane",
        sizeX: 10,
        sizeZ: 8,
        doubleSided: true,
    });

    for (const badPlane of [
        { sizeX: 0, sizeZ: 5 },
        { sizeX: 5, sizeZ: 0 },
        { sizeX: -1, sizeZ: -1 },
        { sizeX: -1, sizeZ: 2 },
        { sizeX: Number.NaN, sizeZ: 0 },
        { sizeX: 10, sizeZ: Number.POSITIVE_INFINITY },
        { sizeX: 10, sizeZ: 8, doubleSided: "yes" },
    ]) {
        assert.throws(() => decodeShape({ type: "plane", plane: badPlane }, 0), KhrValidationError);
    }

    const scene = new THREE.Scene();
    const infFloor = new THREE.Group();
    infFloor.name = "InfiniteFloor";
    const finFloor = new THREE.Group();
    finFloor.name = "FiniteDeck";
    finFloor.position.set(0, 2, 0);
    scene.add(infFloor, finFloor);

    const specs: KhrExportNodeSpec[] = [
        {
            nodeName: "InfiniteFloor",
            motion: { isKinematic: true },
            collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false } },
        },
        {
            nodeName: "FiniteDeck",
            motion: { isKinematic: true },
            collider: { shape: { type: "plane", sizeX: 10, sizeZ: 8, doubleSided: true } },
        },
    ];

    const glb = await exportKhrGlb(scene, specs);
    const check = validateKhrGlb(glb);
    assert.equal(check.valid, true, check.issues.join("; "));
    const bundle = await loadKhrGlb(glb);
    assert.equal(bundle.bodies.length, 2);
    assert.deepEqual(bundle.bodies[0].colliders[0].shape, { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false });
    assert.deepEqual(bundle.bodies[1].colliders[0].shape, { type: "plane", sizeX: 10, sizeZ: 8, doubleSided: true });

    await assert.rejects(
        () =>
            exportKhrGlb(scene, [
                {
                    nodeName: "InfiniteFloor",
                    collider: { shape: { type: "plane", sizeX: 0, sizeZ: 5, doubleSided: false } },
                },
            ]),
        KhrValidationError,
    );
    await assert.rejects(
        () =>
            exportKhrGlb(scene, [
                {
                    nodeName: "InfiniteFloor",
                    collider: { shape: { type: "plane", sizeX: -2, sizeZ: -2, doubleSided: false } },
                },
            ]),
        KhrValidationError,
    );
});

test("Implicit vs mesh collider separation, geometry.mesh loading, physicsMaterials, collisionFilters, joints+drives, OMI vehicle tags", async () => {
    const scene = new THREE.Scene();
    const chassis = makeBoxMesh("Chassis", 2, 0.5, 4);
    const door = makeBoxMesh("Door", 0.2, 0.8, 1.2);
    door.position.set(1.1, 0.3, 0);
    const slider = makeBoxMesh("Slider", 0.3, 0.3, 0.3);
    slider.position.set(0, 0.5, 1.5);
    const hullNode = makeTriMeshObj("HullMesh");
    hullNode.position.set(0, 0, -2);
    const trimeshNode = makeTriMeshObj("RampMesh");
    trimeshNode.position.set(5, 0, 0);
    const wheelFL = new THREE.Object3D();
    wheelFL.name = "WheelFL";
    wheelFL.position.set(-0.9, -0.2, 1.2);
    const thruster = new THREE.Object3D();
    thruster.name = "RearThruster";
    thruster.position.set(0, 0.2, -2.1);

    chassis.add(door, slider, wheelFL, thruster);
    scene.add(chassis, hullNode, trimeshNode);

    const glb = await exportKhrGlb(scene, [
        {
            nodeName: "Chassis",
            motion: { isKinematic: false, mass: 1200 },
            collider: {
                shape: { type: "box", size: [2, 0.5, 4] },
                staticFriction: 0.9,
                dynamicFriction: 0.7,
                restitution: 0.1,
                frictionCombine: "maximum",
                restitutionCombine: "minimum",
                collisionSystems: ["vehicle"],
                notCollideWithSystems: ["sensor"],
            },
        },
        {
            nodeName: "Door",
            motion: { isKinematic: false, mass: 25 },
            collider: {
                shape: { type: "capsule", height: 0.6, radiusTop: 0.1, radiusBottom: 0.1 },
                collisionSystems: ["panel"],
                collideWithSystems: ["terrain", "vehicle"],
            },
            joint: {
                connectedNodeName: "Chassis",
                kind: "revolute",
                axis: [0, 1, 0],
                limits: [0, Math.PI / 2],
                limitStiffness: 50,
                limitDamping: 5,
                enableCollision: false,
                drive: { type: "angular", mode: "force", axis: 1, positionTarget: 0.5, stiffness: 120, damping: 12, maxForce: 200 },
            },
        },
        {
            nodeName: "Slider",
            motion: { isKinematic: false, mass: 10 },
            collider: { shape: { type: "sphere", radius: 0.15 } },
            joint: {
                connectedNodeName: "Chassis",
                kind: "prismatic",
                axis: [0, 0, 1],
                limits: [-0.5, 0.5],
                drive: { type: "linear", mode: "acceleration", axis: 2, velocityTarget: 1.5, damping: 4 },
            },
        },
        {
            nodeName: "HullMesh",
            motion: { isKinematic: false, mass: 100 },
            collider: { meshNodeName: "HullMesh", convexHull: true },
        },
        {
            nodeName: "RampMesh",
            motion: { isKinematic: true },
            collider: { meshNodeName: "RampMesh", convexHull: false },
        },
        {
            nodeName: "WheelFL",
            wheel: {
                radius: 0.35,
                width: 0.24,
                steering: true,
                propulsion: true,
                maxForce: 4000,
                maxSteeringAngle: 0.6,
                suspensionStiffness: 32000,
                suspensionDampingCompression: 2400,
                suspensionDampingRebound: 2800,
                suspensionTravel: 0.22,
            },
        },
        {
            nodeName: "RearThruster",
            thruster: {
                maxForce: 6500,
                maxGimbalAngle: 0.25,
            },
        },
    ]);

    const check = validateKhrGlb(glb);
    assert.equal(check.valid, true, check.issues.join("; "));
    const bundle = await loadKhrGlb(glb);
    assert.equal(bundle.bodies.length, 5);
    assert.equal(bundle.wheels.length, 1);
    assert.equal(bundle.propellers.length, 1);

    const chassisBody = bundle.bodies.find((b) => b.nodeName === "Chassis")!;
    assert.equal(chassisBody.colliders[0].shape.type, "box");
    assert.equal(chassisBody.colliders[0].staticFriction, 0.9);
    assert.equal(chassisBody.colliders[0].dynamicFriction, 0.7);
    assert.equal(chassisBody.colliders[0].frictionCombine, "maximum");
    assert.equal(chassisBody.colliders[0].restitutionCombine, "minimum");
    assert.ok(chassisBody.colliders[0].collisionGroups !== undefined);

    const doorBody = bundle.bodies.find((b) => b.nodeName === "Door")!;
    assert.equal(doorBody.joint?.kind, "revolute");
    assert.deepEqual(doorBody.joint?.limits, [0, Math.PI / 2]);
    assert.equal(doorBody.joint?.drive?.mode, "force");
    assert.equal(doorBody.joint?.drive?.positionTarget, 0.5);

    const sliderBody = bundle.bodies.find((b) => b.nodeName === "Slider")!;
    assert.equal(sliderBody.joint?.kind, "prismatic");
    assert.equal(sliderBody.joint?.drive?.mode, "acceleration");
    assert.equal(sliderBody.joint?.drive?.velocityTarget, 1.5);

    const hullBody = bundle.bodies.find((b) => b.nodeName === "HullMesh")!;
    assert.equal(hullBody.colliders[0].shape.type, "convexHull");
    const rampBody = bundle.bodies.find((b) => b.nodeName === "RampMesh")!;
    assert.equal(rampBody.colliders[0].shape.type, "trimesh");

    assert.equal(bundle.wheels[0].radius, 0.35);
    assert.equal(bundle.wheels[0].steer, true);
    assert.equal(bundle.wheels[0].drive, true);
    assert.equal(bundle.propellers[0].maxThrust, 6500);
    assert.equal(bundle.propellers[0].maxGimbalAngle, 0.25);

    // Reject mixing implicit shape + meshNodeName/convexHull on export
    await assert.rejects(
        () =>
            exportKhrGlb(scene, [
                {
                    nodeName: "HullMesh",
                    collider: { shape: { type: "box", size: [1, 1, 1] }, meshNodeName: "HullMesh", convexHull: true },
                },
            ]),
        KhrValidationError,
    );

    // Reject collisionFilter mutual exclusion and 16-group overflow
    assert.throws(
        () => decodeCollisionGroups([{ collideWithSystems: ["a"], notCollideWithSystems: ["b"] }]),
        KhrValidationError,
    );
    const systems16 = Array.from({ length: 16 }, (_, i) => `sys_${i}`);
    assert.throws(() => decodeCollisionGroups([{ collisionSystems: systems16 }]), KhrValidationError);
    assert.doesNotThrow(() => decodeCollisionGroups([{ collisionSystems: systems16.slice(0, 15) }]));

    // Reject drives on fixed joint & mismatched drive axis
    await assert.rejects(
        () =>
            exportKhrGlb(scene, [
                { nodeName: "Chassis", motion: { isKinematic: true } },
                {
                    nodeName: "Door",
                    motion: { isKinematic: false, mass: 10 },
                    collider: { shape: { type: "box", size: [1, 1, 1] } },
                    joint: {
                        connectedNodeName: "Chassis",
                        kind: "fixed",
                        drive: { mode: "force", axis: 0, velocityTarget: 1 },
                    },
                },
            ]),
        KhrValidationError,
    );

    // Reject invalid wheel / thruster
    await assert.rejects(
        () => exportKhrGlb(scene, [{ nodeName: "WheelFL", wheel: { radius: 0, width: 0.2 } }]),
        KhrValidationError,
    );
    await assert.rejects(
        () => exportKhrGlb(scene, [{ nodeName: "RearThruster", thruster: { maxForce: -10 } }]),
        KhrValidationError,
    );

    // Verify loader supports collider.geometry.mesh (without geometry.node) and rejects mixed shape+mesh
    const meshOnlyGlb = await exportSceneToRawGlb(scene);
    const rawMeshOnly = validateKhrGlb(meshOnlyGlb).gltf;
    const rampIdx = rawMeshOnly.nodes!.findIndex((n) => n.name === "RampMesh");
    const rampMeshIdx = rawMeshOnly.nodes![rampIdx].mesh!;
    const patchedMeshOnly = await import("../src/index.js").then(({ patchGlbJsonChunk }) =>
        patchGlbJsonChunk(meshOnlyGlb, (g) => {
            g.extensionsUsed = ["KHR_physics_rigid_bodies"];
            g.nodes![rampIdx].extensions = {
                KHR_physics_rigid_bodies: {
                    motion: { isKinematic: true },
                    collider: { geometry: { mesh: rampMeshIdx, convexHull: true } },
                },
            };
        }),
    );
    assert.equal(validateKhrGlb(patchedMeshOnly).valid, true);
    const meshOnlyBundle = await loadKhrGlb(patchedMeshOnly);
    assert.equal(meshOnlyBundle.bodies[0].colliders[0].shape.type, "convexHull");
});

test("validateKhrGlb enforces 20-byte header, 4-byte chunk alignment, bounds, shapes, joint DAG acyclicity, and OMI bounds", () => {
    // 1. Header errors
    assert.throws(() => validateKhrGlb(new ArrayBuffer(12)), KhrValidationError);
    const badMagic = packJsonToGlb({ asset: { version: "2.0" } });
    new DataView(badMagic).setUint32(0, 0xdeadbeef, true);
    assert.throws(() => validateKhrGlb(badMagic), KhrValidationError);

    // 2. Unaligned JSON chunk length
    const raw = new ArrayBuffer(22);
    const dv = new DataView(raw);
    dv.setUint32(0, GLB_MAGIC, true);
    dv.setUint32(4, 2, true);
    dv.setUint32(8, 22, true);
    dv.setUint32(12, 2, true);
    dv.setUint32(16, GLB_JSON_CHUNK, true);
    new Uint8Array(raw, 20, 2).set([0x7b, 0x7d]);
    assert.throws(() => validateKhrGlb(raw), KhrValidationError);

    // 3. Invalid implicit shape, out-of-bounds material/filter/joint/OMI refs, and cyclic joints
    const cyclicGlb = packJsonToGlb({
        asset: { version: "2.0" },
        extensions: {
            KHR_implicit_shapes: {
                shapes: [{ type: "plane", plane: { sizeX: 0, sizeZ: 4 } }],
            },
            KHR_physics_rigid_bodies: {
                physicsMaterials: [{ staticFriction: 0.5 }],
                collisionFilters: [{ collisionSystems: ["a"] }],
                physicsJoints: [{ limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: [0, 1, 2], min: 0, max: 0 }] }],
            },
            OMI_vehicle_wheel: { wheels: [{ radius: 0.3, width: 0.2 }] },
            OMI_vehicle_thruster: { thrusters: [{ maxForce: 100 }] },
        },
        nodes: [
            {
                name: "A",
                extensions: {
                    KHR_physics_rigid_bodies: {
                        motion: { isKinematic: false, mass: 10 },
                        collider: { geometry: { shape: 0 }, physicsMaterial: 99, collisionFilter: 99 },
                        joint: { joint: 0, connectedNode: 1 },
                    },
                },
            },
            {
                name: "B",
                extensions: {
                    KHR_physics_rigid_bodies: {
                        motion: { isKinematic: false, mass: 10 },
                        collider: { geometry: { shape: 0, node: 0 } },
                        joint: { joint: 0, connectedNode: 0 },
                    },
                },
            },
            {
                name: "BadWheel",
                extensions: {
                    OMI_vehicle_wheel: { wheel: 5 },
                    OMI_vehicle_thruster: { thruster: 5 },
                },
            },
        ],
    });
    const res = validateKhrGlb(cyclicGlb);
    assert.equal(res.valid, false);
    assert.ok(res.issues.some((i) => i.includes("half-infinite plane")));
    assert.ok(res.issues.some((i) => i.includes("physicsMaterial")));
    assert.ok(res.issues.some((i) => i.includes("collisionFilter")));
    assert.ok(res.issues.some((i) => i.includes("cannot mix implicit shape")));
    assert.ok(res.issues.some((i) => i.includes("Joint graph cycle")));
    assert.ok(res.issues.some((i) => i.includes("OMI_vehicle_wheel")));
    assert.ok(res.issues.some((i) => i.includes("OMI_vehicle_thruster")));

    // 4. Out-of-bounds scene / node child
    const badSceneGlb = packJsonToGlb({
        asset: { version: "2.0" },
        scene: 2,
        scenes: [{ nodes: [4] }],
        nodes: [{ name: "Only", children: [1] }],
    });
    const sceneRes = validateKhrGlb(badSceneGlb);
    assert.equal(sceneRes.valid, false);
    assert.ok(sceneRes.issues.length >= 3);
    assert.equal(GLB_JSON_CHUNK, 0x4e4f534a);
});

test("Headless DataTexture PNG encoder & PBR material .glb round-trip preserves exact RGBA pixels without DOM", async () => {
    assert.equal(typeof (globalThis as { document?: unknown }).document, "undefined");

    // 1. Multi-block (>65,535 raw bytes) & flipY verification
    const bigW = 160;
    const bigH = 160;
    const bigRgba = new Uint8Array(bigW * bigH * 4);
    for (let y = 0; y < bigH; y++) {
        for (let x = 0; x < bigW; x++) {
            const i = (y * bigW + x) * 4;
            bigRgba[i] = x & 0xff;
            bigRgba[i + 1] = y & 0xff;
            bigRgba[i + 2] = (x ^ y) & 0xff;
            bigRgba[i + 3] = 200;
        }
    }
    const bigPng = encodeRgba8ToPng(bigRgba, bigW, bigH, false);
    const decodedBig = decodeAndVerifyPng(bigPng);
    assert.equal(decodedBig.width, bigW);
    assert.equal(decodedBig.height, bigH);
    assert.equal(decodedBig.storedBlockCount, 2, "Expected 2 RFC-1950 stored blocks for 102,560 raw bytes");
    assert.deepEqual(decodedBig.rgba, bigRgba);

    const flippedPng = encodeRgba8ToPng(bigRgba, bigW, bigH, true);
    const decodedFlipped = decodeAndVerifyPng(flippedPng);
    const rowBytes = bigW * 4;
    assert.deepEqual(decodedFlipped.rgba.subarray(0, rowBytes), bigRgba.subarray((bigH - 1) * rowBytes, bigH * rowBytes));

    // 2. Full PBR MeshStandardMaterial with DataTexture (color + roughness) + sibling stub Texture
    const w = 4;
    const h = 4;
    const colorPixels = new Uint8Array(w * h * 4);
    const roughPixels = new Uint8Array(w * h * 4);
    for (let i = 0; i < w * h; i++) {
        colorPixels[i * 4 + 0] = (i * 17) & 0xff;
        colorPixels[i * 4 + 1] = (255 - i * 11) & 0xff;
        colorPixels[i * 4 + 2] = (i * 31 + 5) & 0xff;
        colorPixels[i * 4 + 3] = (128 + i * 7) & 0xff;

        roughPixels[i * 4 + 0] = 0;
        roughPixels[i * 4 + 1] = (40 + i * 13) & 0xff;
        roughPixels[i * 4 + 2] = 0;
        roughPixels[i * 4 + 3] = 255;
    }

    const colorTex = new THREE.DataTexture(colorPixels, w, h, THREE.RGBAFormat);
    colorTex.needsUpdate = true;
    const roughTex = new THREE.DataTexture(roughPixels, w, h, THREE.RGBAFormat);
    roughTex.needsUpdate = true;

    const pbrMat = new THREE.MeshStandardMaterial({
        map: colorTex,
        roughnessMap: roughTex,
    });
    const texturedBox = makeBoxMesh("TexturedBody", 1, 1, 1, pbrMat);

    const stubMat = new THREE.MeshStandardMaterial({
        map: new THREE.Texture(),
    });
    const stubBox = makeBoxMesh("StubBody", 1, 1, 1, stubMat);
    stubBox.position.set(3, 0, 0);

    const scene = new THREE.Scene();
    scene.add(texturedBox, stubBox);

    const glb = await exportKhrGlb(scene, [
        {
            nodeName: "TexturedBody",
            motion: { isKinematic: false, mass: 5 },
            collider: { shape: { type: "box", size: [1, 1, 1] } },
        },
        {
            nodeName: "StubBody",
            motion: { isKinematic: true },
            collider: { shape: { type: "box", size: [1, 1, 1] } },
        },
    ]);

    const validation = validateKhrGlb(glb);
    assert.equal(validation.valid, true, validation.issues.join("; "));
    assert.equal(validation.gltf.images?.length, 2);

    const bundle = await loadKhrGlb(glb);
    assert.equal(bundle.bodies.length, 2);

    // Find which image index corresponds to baseColorTexture vs metallicRoughnessTexture
    const matDefs = (validation.gltf as unknown as {
        materials?: Array<{
            pbrMetallicRoughness?: {
                baseColorTexture?: { index: number };
                metallicRoughnessTexture?: { index: number };
            };
        }>;
        textures?: Array<{ source?: number }>;
    });
    const pbrDef = matDefs.materials?.[0]?.pbrMetallicRoughness;
    assert.ok(pbrDef?.baseColorTexture && pbrDef?.metallicRoughnessTexture);
    const colorImgIdx = matDefs.textures![pbrDef.baseColorTexture.index].source!;
    const mrImgIdx = matDefs.textures![pbrDef.metallicRoughnessTexture.index].source!;

    const colorPng = extractGlbImagePngBytes(glb, colorImgIdx);
    const decodedColor = decodeAndVerifyPng(colorPng);
    assert.equal(decodedColor.width, w);
    assert.equal(decodedColor.height, h);
    assert.deepEqual(decodedColor.rgba, colorPixels);

    const mrPng = extractGlbImagePngBytes(glb, mrImgIdx);
    const decodedMr = decodeAndVerifyPng(mrPng);
    assert.equal(decodedMr.width, w);
    assert.equal(decodedMr.height, h);
    for (let i = 0; i < w * h; i++) {
        assert.equal(decodedMr.rgba[i * 4 + 1], roughPixels[i * 4 + 1], `Roughness G channel mismatch at pixel ${i}`);
        assert.equal(decodedMr.rgba[i * 4 + 2], 255, `Default metalness B channel should be 255 at pixel ${i}`);
    }
});

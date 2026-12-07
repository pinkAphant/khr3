import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import React from "react";
import { renderToStaticMarkup } from "react-dom/server";
import * as THREE from "three";
import RAPIER from "@dimforge/rapier3d-compat";
import {
    allocateVehiclePanelSlot,
    applyRapierBodyMass,
    attachedPanelInteractionGroupsForSlot,
    buildJointRuntime,
    claimBundleMount,
    cloneKhrBundle,
    closedTargetForLimits,
    createRapierImpulseJoint,
    disposeKhrBundle,
    exportKhrGlb,
    KhrValidationError,
    loadKhrGlb,
    MAX_ATTACHED_PANEL_VEHICLE_SLOTS,
    openTargetForLimits,
    planAssembly,
    releaseBundleMount,
    releaseVehiclePanelSlot,
    resolveHitJoint,
    resolvePhysicsStep,
    type KhrAssetBundle,
    type KhrExportNodeSpec,
} from "../src/index.js";
import { assignRef, KhrCollider } from "../src/react.js";

function collectSourceFiles(dir: string): string[] {
    const out: string[] = [];
    for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
        const full = path.join(dir, entry.name);
        if (entry.isDirectory())
            out.push(...collectSourceFiles(full));
        else if (entry.name.endsWith(".ts") || entry.name.endsWith(".tsx"))
            out.push(full);
    }
    return out;
}

async function createSkinnedBundle(): Promise<{
    bundle: KhrAssetBundle;
    geo: THREE.BufferGeometry;
    mat: THREE.MeshStandardMaterial;
    tex: THREE.DataTexture;
}> {
    const scene = new THREE.Group();
    scene.name = "SkinnedRig";
    const hips = new THREE.Bone();
    hips.name = "Hips";
    const arm = new THREE.Bone();
    arm.name = "Arm_L";
    arm.position.set(0, 1, 0);
    hips.add(arm);

    const geo = new THREE.BoxGeometry(0.2, 1.0, 0.2, 1, 4, 1);
    const pos = geo.getAttribute("position");
    const skinIdx = new Uint16Array(pos.count * 4);
    const skinWgt = new Float32Array(pos.count * 4);
    for (let i = 0; i < pos.count; i++) {
        skinIdx[i * 4] = pos.getY(i) > 0 ? 1 : 0;
        skinWgt[i * 4] = 1;
    }
    geo.setAttribute("skinIndex", new THREE.BufferAttribute(skinIdx, 4));
    geo.setAttribute("skinWeight", new THREE.BufferAttribute(skinWgt, 4));

    const tex = new THREE.DataTexture(new Uint8Array([255, 255, 255, 255]), 1, 1);
    tex.needsUpdate = true;
    const mat = new THREE.MeshStandardMaterial({ map: tex });
    const skinned = new THREE.SkinnedMesh(geo, mat);
    skinned.name = "AvatarMesh";
    skinned.add(hips);
    skinned.bind(new THREE.Skeleton([hips, arm]));
    scene.add(skinned);
    scene.updateMatrixWorld(true);

    const glb = await exportKhrGlb(scene, [
        {
            nodeName: "SkinnedRig",
            motion: { mass: 70 },
            collider: { shape: { type: "capsule", height: 1.0, radiusTop: 0.3, radiusBottom: 0.3 } },
        },
    ]);
    const loaded = await loadKhrGlb(glb);
    let loadedGeo!: THREE.BufferGeometry;
    let loadedMat!: THREE.MeshStandardMaterial;
    let loadedTex!: THREE.DataTexture;
    loaded.scene.traverse((n) => {
        const sm = n as THREE.SkinnedMesh;
        if (sm.isSkinnedMesh) {
            loadedGeo = sm.geometry;
            loadedMat = sm.material as THREE.MeshStandardMaterial;
            loadedTex = loadedMat.map as THREE.DataTexture;
        }
    });
    return { bundle: loaded, geo: loadedGeo, mat: loadedMat, tex: loadedTex };
}

test("clone lifecycle: SkinnedMesh skeleton isolation, double-mount rejection, and StrictMode remount", async () => {
    const { bundle: template } = await createSkinnedBundle();
    const cloneA = cloneKhrBundle(template);
    const cloneB = cloneKhrBundle(template);

    const findSkinned = (root: THREE.Object3D): THREE.SkinnedMesh => {
        let hit: THREE.SkinnedMesh | null = null;
        root.traverse((o) => {
            if ((o as THREE.SkinnedMesh).isSkinnedMesh) hit = o as THREE.SkinnedMesh;
        });
        assert.ok(hit, "Expected SkinnedMesh");
        return hit;
    };

    const smT = findSkinned(template.scene);
    const smA = findSkinned(cloneA.scene);
    const smB = findSkinned(cloneB.scene);

    assert.notEqual(smA.skeleton, smT.skeleton);
    assert.notEqual(smA.skeleton, smB.skeleton);
    assert.notEqual(smA.skeleton.bones[1], smT.skeleton.bones[1]);
    assert.notEqual(smA.skeleton.bones[1], smB.skeleton.bones[1]);

    smA.skeleton.bones[1].rotation.z = Math.PI / 3;
    assert.ok(Math.abs(smT.skeleton.bones[1].rotation.z) < 1e-6);
    assert.ok(Math.abs(smB.skeleton.bones[1].rotation.z) < 1e-6);

    // Mount ownership + double-mount rejection + StrictMode release/remount
    claimBundleMount(cloneA, "TestOwnerA");
    assert.throws(
        () => claimBundleMount(cloneA, "TestOwnerB"),
        (err) => err instanceof KhrValidationError && /already mounted/.test(err.message),
    );
    releaseBundleMount(cloneA);
    claimBundleMount(cloneA, "TestOwnerA_StrictModeRemount");
    releaseBundleMount(cloneA);

    disposeKhrBundle(cloneA);
    assert.throws(
        () => claimBundleMount(cloneA, "TestOwnerAfterDispose"),
        (err) => err instanceof KhrValidationError && /disposed/.test(err.message),
    );
    assert.throws(
        () => cloneKhrBundle(cloneA),
        (err) => err instanceof KhrValidationError && /disposed/.test(err.message),
    );

    disposeKhrBundle(cloneB);
    disposeKhrBundle(template);
});

test("disposeKhrBundle refcounts shared GPU resources across template and sibling clones", async () => {
    const { bundle: template, geo, mat, tex } = await createSkinnedBundle();
    const cloneA = cloneKhrBundle(template);
    const cloneB = cloneKhrBundle(template);

    let geoDisposals = 0;
    let matDisposals = 0;
    let texDisposals = 0;
    let skelADisposals = 0;
    let skelBDisposals = 0;
    let skelTDisposals = 0;

    const origGeoDispose = geo.dispose.bind(geo);
    const origMatDispose = mat.dispose.bind(mat);
    const origTexDispose = tex.dispose.bind(tex);
    geo.dispose = () => {
        geoDisposals += 1;
        origGeoDispose();
    };
    mat.dispose = () => {
        matDisposals += 1;
        origMatDispose();
    };
    tex.dispose = () => {
        texDisposals += 1;
        origTexDispose();
    };

    const getSkel = (b: KhrAssetBundle): THREE.Skeleton => {
        let skel!: THREE.Skeleton;
        b.scene.traverse((o) => {
            if ((o as THREE.SkinnedMesh).isSkinnedMesh) skel = (o as THREE.SkinnedMesh).skeleton;
        });
        return skel;
    };
    const skelT = getSkel(template);
    const skelA = getSkel(cloneA);
    const skelB = getSkel(cloneB);
    const origSkelT = skelT.dispose.bind(skelT);
    const origSkelA = skelA.dispose.bind(skelA);
    const origSkelB = skelB.dispose.bind(skelB);
    skelT.dispose = () => {
        skelTDisposals += 1;
        origSkelT();
    };
    skelA.dispose = () => {
        skelADisposals += 1;
        origSkelA();
    };
    skelB.dispose = () => {
        skelBDisposals += 1;
        origSkelB();
    };

    // Disposing cloneA must NOT dispose shared geo/mat/tex while template & cloneB are active
    disposeKhrBundle(cloneA);
    disposeKhrBundle(cloneA); // idempotent second call
    assert.equal(geoDisposals, 0);
    assert.equal(matDisposals, 0);
    assert.equal(texDisposals, 0);
    assert.equal(skelADisposals, 1);
    assert.equal(skelBDisposals, 0);
    assert.equal(skelTDisposals, 0);

    // Disposing cloneB still leaves template intact
    disposeKhrBundle(cloneB);
    assert.equal(geoDisposals, 0);
    assert.equal(matDisposals, 0);
    assert.equal(texDisposals, 0);
    assert.equal(skelBDisposals, 1);
    assert.equal(skelTDisposals, 0);

    // Disposing template finally releases shared GPU resources
    disposeKhrBundle(template);
    assert.equal(geoDisposals, 1);
    assert.equal(matDisposals, 1);
    assert.equal(texDisposals, 1);
    assert.equal(skelTDisposals, 1);

    // Reverse disposal order: template disposed first while clones live
    const { bundle: t2, geo: g2, mat: m2, tex: x2 } = await createSkinnedBundle();
    const c1 = cloneKhrBundle(t2);
    const c2 = cloneKhrBundle(t2);
    let g2Count = 0;
    let m2Count = 0;
    let x2Count = 0;
    g2.dispose = () => { g2Count += 1; };
    m2.dispose = () => { m2Count += 1; };
    x2.dispose = () => { x2Count += 1; };

    disposeKhrBundle(t2);
    assert.equal(g2Count, 0);
    assert.equal(m2Count, 0);
    assert.equal(x2Count, 0);

    disposeKhrBundle(c1);
    assert.equal(g2Count, 0);
    assert.equal(m2Count, 0);
    assert.equal(x2Count, 0);

    disposeKhrBundle(c2);
    assert.equal(g2Count, 1);
    assert.equal(m2Count, 1);
    assert.equal(x2Count, 1);
});

test("vehicle panel slot allocation (1..14), overflow error, and same-slot vs cross-slot collision groups", async () => {
    const worldKey = {};
    const allocated: number[] = [];
    for (let i = 1; i <= MAX_ATTACHED_PANEL_VEHICLE_SLOTS; i++) {
        const slot = allocateVehiclePanelSlot(worldKey);
        assert.equal(slot, i);
        allocated.push(slot);
    }
    assert.throws(
        () => allocateVehiclePanelSlot(worldKey),
        (err) => err instanceof KhrValidationError && /maximum concurrent vehicles/.test(err.message),
    );

    // Out-of-range release (e.g. 33 which aliases 1 << 1 in 32-bit shift if unguarded) must not corrupt slot 1
    releaseVehiclePanelSlot(worldKey, 33);
    assert.throws(() => allocateVehiclePanelSlot(worldKey), KhrValidationError);

    // Release slot 5 and verify reuse
    releaseVehiclePanelSlot(worldKey, 5);
    assert.equal(allocateVehiclePanelSlot(worldKey), 5);

    const g1 = attachedPanelInteractionGroupsForSlot(1);
    const g2 = attachedPanelInteractionGroupsForSlot(2);
    const member = (g: number) => (g >>> 16) & 0xffff;
    const filter = (g: number) => g & 0xffff;

    // Same-slot siblings ignore each other
    assert.equal((member(g1) & filter(g1)) !== 0, false);
    // Cross-slot panels collide with each other
    assert.equal((member(g1) & filter(g2)) !== 0 && (member(g2) & filter(g1)) !== 0, true);
    // Out-of-bounds slot bit throws
    assert.throws(() => attachedPanelInteractionGroupsForSlot(0), KhrValidationError);
    assert.throws(() => attachedPanelInteractionGroupsForSlot(15), KhrValidationError);

    // Verify in live Rapier WASM: same-slot dynamic bodies pass through, cross-slot collide
    await RAPIER.init();
    const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
    const mkBall = (x: number, groups: number, vx: number) => {
        const rb = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, 0, 0).setLinvel(vx, 0, 0));
        const col = world.createCollider(RAPIER.ColliderDesc.ball(0.4), rb);
        col.setCollisionGroups(groups);
        col.setSolverGroups(groups);
        return rb;
    };
    const sameA = mkBall(-0.3, g1, 2);
    const sameB = mkBall(0.3, g1, -2);
    for (let i = 0; i < 30; i++)
        world.step();
    // Passed straight through each other
    assert.ok(sameA.translation().x > 0 && sameB.translation().x < 0, "Same-slot panels should pass through each other");

    const world2 = new RAPIER.World({ x: 0, y: 0, z: 0 });
    const mkBall2 = (x: number, groups: number, vx: number) => {
        const rb = world2.createRigidBody(RAPIER.RigidBodyDesc.dynamic().setTranslation(x, 0, 0).setLinvel(vx, 0, 0));
        const col = world2.createCollider(RAPIER.ColliderDesc.ball(0.4), rb);
        col.setCollisionGroups(groups);
        col.setSolverGroups(groups);
        return rb;
    };
    const crossA = mkBall2(-0.5, g1, 2);
    const crossB = mkBall2(0.5, g2, -2);
    for (let i = 0; i < 30; i++)
        world2.step();
    assert.ok(crossA.translation().x < 0 && crossB.translation().x > 0, "Cross-slot panels must collide and not pass through");

    for (const slot of allocated)
        releaseVehiclePanelSlot(worldKey, slot);
});

test("live headless Rapier WASM simulation drives revolute door and prismatic drawer within limits", async () => {
    await RAPIER.init();

    const rootScene = new THREE.Group();
    rootScene.name = "Cabinet";

    const chassis = new THREE.Mesh(new THREE.BoxGeometry(1.4, 1.0, 0.8), new THREE.MeshBasicMaterial());
    chassis.name = "Chassis";
    rootScene.add(chassis);

    const door = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.8, 0.08), new THREE.MeshBasicMaterial());
    door.name = "Door";
    door.position.set(0.35, 0, 0.45);
    const doorHandle = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.15, 0.05), new THREE.MeshBasicMaterial());
    doorHandle.name = "DoorHandle";
    door.add(doorHandle);
    chassis.add(door);

    const drawer = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.25, 0.6), new THREE.MeshBasicMaterial());
    drawer.name = "Drawer";
    drawer.position.set(-0.35, -0.2, 0.1);
    chassis.add(drawer);
    rootScene.updateMatrixWorld(true);

    const specs: KhrExportNodeSpec[] = [
        {
            nodeName: "Chassis",
            motion: { isKinematic: true },
            collider: { shape: { type: "box", size: [1.4, 1.0, 0.8] } },
        },
        {
            nodeName: "Door",
            motion: { mass: 4 },
            collider: { shape: { type: "box", size: [0.6, 0.8, 0.08] } },
            joint: {
                connectedNodeName: "Chassis",
                kind: "revolute",
                axis: [0, 1, 0],
                limits: [0, 1.4],
                enableCollision: false,
                drive: {
                    type: "angular",
                    mode: "force",
                    axis: 1,
                    positionTarget: 0,
                    stiffness: 120,
                    damping: 16,
                },
            },
            extras: { role: "door" },
        },
        {
            nodeName: "Drawer",
            motion: { mass: 3 },
            collider: { shape: { type: "box", size: [0.5, 0.25, 0.6] } },
            joint: {
                connectedNodeName: "Chassis",
                kind: "prismatic",
                axis: [0, 0, 1],
                limits: [0, 0.5],
                enableCollision: false,
                drive: {
                    type: "linear",
                    mode: "force",
                    axis: 2,
                    positionTarget: 0,
                    stiffness: 240,
                    damping: 30,
                },
            },
            extras: { role: "drawer" },
        },
    ];

    const glb = await exportKhrGlb(rootScene, specs);
    const bundle = await loadKhrGlb(glb);
    const plans = planAssembly(bundle);
    assert.equal(plans.length, 1);
    assert.equal(plans[0].parts.length, 2);

    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    const dt = resolvePhysicsStep(false, 1 / 120, 1, 1 / 30);
    assert.ok(Math.abs(dt - 1 / 120) < 1e-9);
    world.timestep = dt;

    const rootPlan = plans[0];
    const chassisRb = world.createRigidBody(
        RAPIER.RigidBodyDesc.fixed().setTranslation(
            rootPlan.spec.localPosition[0],
            rootPlan.spec.localPosition[1],
            rootPlan.spec.localPosition[2],
        ),
    );
    for (const col of rootPlan.colliders) {
        const s = col.spec.shape;
        assert.equal(s.type, "box");
        const desc = RAPIER.ColliderDesc.cuboid(s.size[0] * 0.5, s.size[1] * 0.5, s.size[2] * 0.5)
            .setTranslation(col.position[0], col.position[1], col.position[2])
            .setRotation({ x: col.quaternion[0], y: col.quaternion[1], z: col.quaternion[2], w: col.quaternion[3] });
        world.createCollider(desc, chassisRb);
    }

    const runtimes = new Map<string, ReturnType<typeof buildJointRuntime>>();
    const byObject = new Map<THREE.Object3D, ReturnType<typeof buildJointRuntime>>();

    for (const part of rootPlan.parts) {
        const rb = world.createRigidBody(
            RAPIER.RigidBodyDesc.dynamic()
                .setTranslation(
                    rootPlan.spec.localPosition[0] + part.restRelRootPos[0],
                    rootPlan.spec.localPosition[1] + part.restRelRootPos[1],
                    rootPlan.spec.localPosition[2] + part.restRelRootPos[2],
                )
                .setRotation({
                    x: rootPlan.spec.localQuaternion[0],
                    y: rootPlan.spec.localQuaternion[1],
                    z: rootPlan.spec.localQuaternion[2],
                    w: rootPlan.spec.localQuaternion[3],
                }),
        );
        for (const col of part.colliders) {
            const s = col.spec.shape;
            assert.equal(s.type, "box");
            const desc = RAPIER.ColliderDesc.cuboid(s.size[0] * 0.5, s.size[1] * 0.5, s.size[2] * 0.5)
                .setDensity(0)
                .setTranslation(col.position[0], col.position[1], col.position[2])
                .setRotation({ x: col.quaternion[0], y: col.quaternion[1], z: col.quaternion[2], w: col.quaternion[3] });
            world.createCollider(desc, rb);
        }
        applyRapierBodyMass(rb, part.lumpedMass, world);

        const imp = createRapierImpulseJoint(
            RAPIER,
            world,
            chassisRb,
            rb,
            part.joint,
            part.restRelParentPos,
            [0, 0, 0],
            part.axisParent,
            part.axisChild,
            part.restRelParentQuat,
        );
        const rt = buildJointRuntime({
            rapier: RAPIER,
            world,
            nodeName: part.spec.nodeName,
            role: part.joint.role,
            kind: part.joint.kind,
            object: part.spec.object,
            axisParent: part.axisParent,
            anchorParent: part.restRelParentPos,
            limits: part.joint.limits,
            drive: part.joint.drive,
            rapierJoint: imp,
            parentBody: chassisRb,
            childBody: rb,
        });
        runtimes.set(part.spec.nodeName, rt);
        byObject.set(part.spec.object, rt);
    }

    const doorRt = runtimes.get("Door")!;
    const drawerRt = runtimes.get("Drawer")!;
    assert.ok(doorRt && drawerRt);

    // Hit resolution from descendant mesh
    const loadedDoorHandle = bundle.scene.getObjectByName("DoorHandle")!;
    assert.equal(resolveHitJoint(byObject, loadedDoorHandle), doorRt);

    const doorOpenTarget = openTargetForLimits(doorRt.limits!) * 0.8; // 1.12 rad
    const drawerOpenTarget = 0.38; // 0.38 m
    doorRt.applyTarget(doorOpenTarget);
    drawerRt.applyTarget(drawerOpenTarget);

    for (let tick = 0; tick < 120; tick++) {
        world.step();
        const dc = doorRt.getCoordinate();
        const pc = drawerRt.getCoordinate();
        assert.ok(Number.isFinite(dc), `Door coordinate NaN at tick ${tick}`);
        assert.ok(Number.isFinite(pc), `Drawer coordinate NaN at tick ${tick}`);
        assert.ok(dc >= doorRt.limits![0] - 0.02 && dc <= doorRt.limits![1] + 0.02, `Door out of limits: ${dc}`);
        assert.ok(pc >= drawerRt.limits![0] - 0.01 && pc <= drawerRt.limits![1] + 0.01, `Drawer out of limits: ${pc}`);
    }

    const openDoorCoord = doorRt.getCoordinate();
    const openDrawerCoord = drawerRt.getCoordinate();
    assert.ok(Math.abs(openDoorCoord - doorOpenTarget) < 0.08, `Door did not converge: ${openDoorCoord} vs ${doorOpenTarget}`);
    assert.ok(Math.abs(openDrawerCoord - drawerOpenTarget) < 0.03, `Drawer did not converge: ${openDrawerCoord} vs ${drawerOpenTarget}`);

    // Drive both back to closed target and verify convergence
    doorRt.applyTarget(closedTargetForLimits(doorRt.limits!));
    drawerRt.applyTarget(closedTargetForLimits(drawerRt.limits!));
    for (let tick = 0; tick < 120; tick++)
        world.step();

    assert.ok(Math.abs(doorRt.getCoordinate()) < 0.08, `Door failed to close: ${doorRt.getCoordinate()}`);
    assert.ok(Math.abs(drawerRt.getCoordinate()) < 0.03, `Drawer failed to close: ${drawerRt.getCoordinate()}`);

    disposeKhrBundle(bundle);
});

test("KhrCollider rejects double-sided infinite plane and assignRef supports React 19 cleanup", () => {
    assert.throws(
        () =>
            renderToStaticMarkup(
                React.createElement(KhrCollider, {
                    c: {
                        shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: true },
                        localPosition: [0, 0, 0],
                        localQuaternion: [0, 0, 0, 1],
                    },
                }),
            ),
        (err) => err instanceof KhrValidationError && /doubleSided=true/.test(err.message),
    );

    let cleanups = 0;
    const cleanup = assignRef(
        (val: string | null) => {
            if (!val) return;
            return () => {
                cleanups += 1;
            };
        },
        "handle",
    );
    assert.equal(typeof cleanup, "function");
    cleanup?.();
    assert.equal(cleanups, 1);

    const objRef = { current: null as string | null };
    const objCleanup = assignRef(objRef, "hello");
    assert.equal(objRef.current, "hello");
    objCleanup?.();
    assert.equal(objRef.current, null);
});

test("static source checks: zero useBeforePhysicsStep, zero toggle*, and entrypoint import isolation", () => {
    const srcDir = path.resolve(import.meta.dirname, "../src");
    for (const file of collectSourceFiles(srcDir)) {
        const text = fs.readFileSync(file, "utf8");
        assert.equal(
            text.includes("useBeforePhysicsStep"),
            false,
            `${file} must NOT contain useBeforePhysicsStep`,
        );
        assert.equal(
            /\btoggle(?:Joint|HitObject|RolePrefix|DrivenJoint)\b/.test(text),
            false,
            `${file} must NOT contain removed toggle* symbols`,
        );
    }

    const cloneSrc = fs.readFileSync(path.join(srcDir, "core/clone.ts"), "utf8");
    assert.equal(/\bfrom\s+["']react["']/.test(cloneSrc), false, "src/core/clone.ts must have zero React imports");

    const planSrc = fs.readFileSync(path.join(srcDir, "core/assemblyPlan.ts"), "utf8");
    assert.equal(/\bfrom\s+["']react["']/.test(planSrc), false, "src/core/assemblyPlan.ts must have zero React imports");
    assert.equal(
        /import\s+(?!type\b).*@dimforge\/rapier3d-compat/.test(planSrc),
        false,
        "src/core/assemblyPlan.ts must only type-import @dimforge/rapier3d-compat",
    );

    for (const file of collectSourceFiles(path.join(srcDir, "react"))) {
        const text = fs.readFileSync(file, "utf8");
        assert.equal(
            text.includes("@pinkaphant/ecctrl"),
            false,
            `${file} must have zero @pinkaphant/ecctrl imports`,
        );
    }
});

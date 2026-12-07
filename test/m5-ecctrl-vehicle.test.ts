import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { pathToFileURL } from "node:url";
import * as THREE from "three";
import RAPIER from "@dimforge/rapier3d-compat";
import type { EcctrlVehicleHandle, PropellerInfoType, WheelInfoType } from "@pinkaphant/ecctrl/vehicle";
import {
    allocateVehiclePanelSlot,
    applyRapierBodyMass,
    attachedPanelInteractionGroupsForSlot,
    buildJointRuntime,
    closedTargetForLimits,
    computeLumpedMassProps,
    createRapierImpulseJoint,
    disposeKhrBundle,
    exportKhrGlb,
    isAttachedPanelInteractionGroups,
    isJointOpen,
    KhrValidationError,
    loadKhrGlb,
    MAX_ATTACHED_PANEL_VEHICLE_SLOTS,
    openTargetForLimits,
    releaseVehiclePanelSlot,
    type KhrAssetBundle,
    type KhrExportNodeSpec,
} from "../src/index.js";
import {
    createComChassisFrame,
    mergeVehiclePanelUserData,
    planVehicleJointParts,
    solveWheelLoads,
    STANDARD_GRAVITY,
} from "../src/ecctrl.js";
import {
    resetDisabledRotors,
    resetPropellerOutputs,
    resetWheelHits,
} from "../src/ecctrl/KhrVehicle.js";

const ROOT_DIR = path.resolve(import.meta.dirname, "..");
const DIST_DIR = path.join(ROOT_DIR, "dist");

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

function extractModuleSpecifiers(source: string): string[] {
    const specs: string[] = [];
    const patterns = [
        /(?:import|export)\s+(?:[^"'`]*?\s+from\s+)?["']([^"']+)["']/g,
        /import\s*\(\s*["']([^"']+)["']\s*\)/g,
    ];
    for (const re of patterns) {
        for (const match of source.matchAll(re))
            specs.push(match[1]);
    }
    return specs;
}

function collectTransitiveImports(entryRelPath: string): { files: string[]; externals: Set<string> } {
    const entryAbs = path.resolve(DIST_DIR, entryRelPath);
    assert.equal(fs.existsSync(entryAbs), true, `Missing built entrypoint ${entryAbs}`);

    const visited = new Set<string>();
    const queue = [entryAbs];
    const externals = new Set<string>();

    while (queue.length > 0) {
        const current = queue.shift()!;
        if (visited.has(current))
            continue;
        visited.add(current);

        const code = fs.readFileSync(current, "utf8");
        for (const spec of extractModuleSpecifiers(code)) {
            if (spec.startsWith("./") || spec.startsWith("../")) {
                const resolved = path.resolve(path.dirname(current), spec);
                assert.equal(fs.existsSync(resolved), true, `Missing local chunk ${resolved} imported by ${current}`);
                queue.push(resolved);
            }
            else {
                externals.add(spec);
            }
        }
    }

    return {
        files: [...visited].map((f) => path.relative(ROOT_DIR, f)),
        externals,
    };
}

function matchesPackage(specifier: string, pkgName: string): boolean {
    return specifier === pkgName || specifier.startsWith(`${pkgName}/`);
}

async function buildTestVehicleBundle(): Promise<KhrAssetBundle> {
    const scene = new THREE.Group();
    scene.name = "VehicleRoot";

    const chassisMat = new THREE.MeshStandardMaterial({ color: 0x3b82f6 });
    const chassis = new THREE.Mesh(new THREE.BoxGeometry(1.8, 0.5, 4.2), chassisMat);
    chassis.name = "Chassis";
    chassis.position.set(0, 0.4, 0);
    scene.add(chassis);

    const doorMat = new THREE.MeshStandardMaterial({ color: 0xef4444 });
    const doorFl = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.65, 1.05), doorMat);
    doorFl.name = "door_fl";
    doorFl.position.set(0.92, 0.45, 0.35);
    scene.add(doorFl);

    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x111827 });
    const wheelGeo = new THREE.CylinderGeometry(0.35, 0.35, 0.24, 16);
    wheelGeo.rotateZ(Math.PI / 2);

    const wheelDefs: Array<{ name: string; pos: [number, number, number]; steer: boolean; drive: boolean }> = [
        { name: "wheel_fl", pos: [0.85, 0.0, 1.35], steer: true, drive: false },
        { name: "wheel_fr", pos: [-0.85, 0.0, 1.35], steer: true, drive: false },
        { name: "wheel_rl", pos: [0.85, 0.0, -1.35], steer: false, drive: true },
        { name: "wheel_rr", pos: [-0.85, 0.0, -1.35], steer: false, drive: true },
    ];
    for (const wd of wheelDefs) {
        const w = new THREE.Mesh(wheelGeo, wheelMat);
        w.name = wd.name;
        w.position.set(...wd.pos);
        scene.add(w);
    }

    const propGeo = new THREE.CylinderGeometry(0.18, 0.18, 0.08, 12);
    propGeo.rotateX(Math.PI / 2);
    const propMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b });
    const propDefs: Array<{ name: string; pos: [number, number, number] }> = [
        { name: "prop_l", pos: [0.45, 0.3, -2.1] },
        { name: "prop_r", pos: [-0.45, 0.3, -2.1] },
    ];
    for (const pd of propDefs) {
        const p = new THREE.Mesh(propGeo, propMat);
        p.name = pd.name;
        p.position.set(...pd.pos);
        scene.add(p);
    }

    scene.updateMatrixWorld(true);

    const specs: KhrExportNodeSpec[] = [
        {
            nodeName: "Chassis",
            motion: { isKinematic: false, mass: 1180 },
            collider: { shape: { type: "box", size: [1.8, 0.5, 4.2] }, friction: 0.6 },
        },
        {
            nodeName: "door_fl",
            motion: { isKinematic: false, mass: 20 },
            collider: { shape: { type: "box", size: [0.06, 0.65, 1.05] }, friction: 0.4 },
            joint: {
                connectedNodeName: "Chassis",
                kind: "revolute",
                axis: [0, 1, 0],
                limits: [0, 1.15],
                drive: {
                    type: "angular",
                    mode: "force",
                    axis: 1,
                    positionTarget: 0,
                    stiffness: 90,
                    damping: 14,
                    maxForce: 250,
                },
            },
            extras: { role: "door_fl" },
        },
        ...wheelDefs.map((wd): KhrExportNodeSpec => ({
            nodeName: wd.name,
            extras: {
                ecctrlWheel: {
                    radius: 0.35,
                    width: 0.24,
                    travel: 0.28,
                    sag: 0.12,
                    steer: wd.steer,
                    drive: wd.drive,
                    brake: true,
                    maxSteeringAngle: 0.52,
                },
            },
        })),
        ...propDefs.map((pd): KhrExportNodeSpec => ({
            nodeName: pd.name,
            extras: {
                ecctrlPropeller: {
                    maxThrust: 1800,
                    boostMultiplier: 2.2,
                    torqueRatio: 0.25,
                },
            },
        })),
    ];

    const glb = await exportKhrGlb(scene, specs);
    return loadKhrGlb(glb);
}

test("4-wheel + twin-propeller + hinged-door GLB export/load, solveWheelLoads, and planVehicleJointParts invariants", async () => {
    const bundle = await buildTestVehicleBundle();
    try {
        assert.equal(bundle.wheels.length, 4);
        assert.equal(bundle.propellers.length, 2);
        assert.equal(bundle.propellers[0].boostMultiplier, 2.2);
        assert.equal(bundle.propellers[1].boostMultiplier, 2.2);
        assert.ok(Math.abs(bundle.totalDynamicMass - 1200) < 1e-6);

        // 1. solveWheelLoads: positive loads summing to totalDynamicMass * 9.81 within 1e-4
        const solved = solveWheelLoads(bundle.wheels, bundle.totalDynamicMass, bundle.centerOfMass);
        assert.equal(solved.length, 4);
        let loadSum = 0;
        let springSagSum = 0;
        for (const w of solved) {
            assert.ok(w.cornerMassKg > 0, `expected positive cornerMassKg on ${w.tag.nodeName}`);
            assert.ok(w.springK > 0, `expected positive springK on ${w.tag.nodeName}`);
            assert.ok(w.dampingC > 0, `expected positive dampingC on ${w.tag.nodeName}`);
            assert.ok(Math.abs(w.mountPos[1] - (w.tag.position[1] + w.tag.radius)) < 1e-6);
            loadSum += w.cornerMassKg * STANDARD_GRAVITY;
            springSagSum += w.springK * w.tag.sag;
        }
        const expectedWeight = bundle.totalDynamicMass * 9.81;
        assert.ok(Math.abs(loadSum - expectedWeight) < 1e-4, `loadSum=${loadSum} vs ${expectedWeight}`);
        assert.ok(Math.abs(springSagSum - expectedWeight) < 1e-4, `springSagSum=${springSagSum} vs ${expectedWeight}`);

        // Asymmetric front-biased COM shifts more load onto front wheels while preserving total weight
        const frontComSolved = solveWheelLoads(bundle.wheels, bundle.totalDynamicMass, [0, 0.4, 0.5]);
        const frontMass = frontComSolved.filter((w) => w.tag.position[2] > 0).reduce((s, w) => s + w.cornerMassKg, 0);
        const rearMass = frontComSolved.filter((w) => w.tag.position[2] < 0).reduce((s, w) => s + w.cornerMassKg, 0);
        assert.ok(frontMass > rearMass);
        const asymLoadSum = frontComSolved.reduce((s, w) => s + w.cornerMassKg * 9.81, 0);
        assert.ok(Math.abs(asymLoadSum - expectedWeight) < 1e-4);

        assert.throws(() => solveWheelLoads(bundle.wheels, 0, bundle.centerOfMass), KhrValidationError);
        assert.throws(() => solveWheelLoads(bundle.wheels, -100, bundle.centerOfMass), KhrValidationError);

        // 2. mergeVehiclePanelUserData & planVehicleJointParts enforce excludeVehicleRay and 1..14 bitmasks
        const mergedUd = mergeVehiclePanelUserData({ ecctrl: { excludeVehicleRay: false, custom: "keep" }, tag: 42 });
        assert.equal((mergedUd.ecctrl as Record<string, unknown>).excludeVehicleRay, true);
        assert.equal((mergedUd.ecctrl as Record<string, unknown>).custom, "keep");
        assert.equal(mergedUd.tag, 42);

        const chassisDyn = bundle.bodies.filter((b) => !b.isKinematic && b.joint === null);
        const chassisLumped = computeLumpedMassProps(chassisDyn);
        assert.ok(chassisLumped);
        const frame = createComChassisFrame(chassisLumped, [0, 1, 0], [0, 0, 0, 1]);

        const fakeWorld = {};
        const allocatedSlots: number[] = [];
        for (let slot = 1; slot <= MAX_ATTACHED_PANEL_VEHICLE_SLOTS; slot++) {
            const allocated = allocateVehiclePanelSlot(fakeWorld);
            assert.equal(allocated, slot);
            allocatedSlots.push(allocated);

            const groups = attachedPanelInteractionGroupsForSlot(allocated);
            assert.equal(isAttachedPanelInteractionGroups(groups), true);
            const parts = planVehicleJointParts(bundle.bodies, frame.assetOffset, groups, { ecctrl: { excludeVehicleRay: false } });
            assert.equal(parts.length, 1);
            assert.equal(parts[0].spec.nodeName, "door_fl");
            assert.equal((parts[0].userData.ecctrl as Record<string, unknown>).excludeVehicleRay, true);
            assert.equal(parts[0].colliders[0].spec.collisionGroups, groups);
        }
        assert.throws(() => allocateVehiclePanelSlot(fakeWorld), KhrValidationError);
        for (const slot of allocatedSlots)
            releaseVehiclePanelSlot(fakeWorld, slot);

        // Invalid bitmasks (not in 1..14 slot format) must be rejected
        assert.throws(() => planVehicleJointParts(bundle.bodies, frame.assetOffset, 0xffffffff), KhrValidationError);
        assert.throws(() => planVehicleJointParts(bundle.bodies, frame.assetOffset, 0), KhrValidationError);
        assert.throws(() => attachedPanelInteractionGroupsForSlot(0), KhrValidationError);
        assert.throws(() => attachedPanelInteractionGroupsForSlot(15), KhrValidationError);
    } finally {
        disposeKhrBundle(bundle);
    }
});

test("live Rapier WASM vehicle suspension + hinged door drive simulation & disabled rotor reset helpers", async () => {
    await RAPIER.init();
    const bundle = await buildTestVehicleBundle();

    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    const dt = 1 / 60;
    world.timestep = dt;

    try {
        // Ground slab with top at y = 0
        const ground = world.createRigidBody(RAPIER.RigidBodyDesc.fixed().setTranslation(0, -0.5, 0));
        world.createCollider(RAPIER.ColliderDesc.cuboid(50, 0.5, 50).setFriction(1.0), ground);

        const chassisSpec = bundle.bodies.find((b) => b.nodeName === "Chassis")!;
        const chassisLumped = computeLumpedMassProps([chassisSpec]);
        assert.ok(chassisLumped);
        const spawnY = 0.8;
        const chassisFrame = createComChassisFrame(chassisLumped, [0, spawnY, 0], [0, 0, 0, 1]);

        const chassisRb = world.createRigidBody(
            RAPIER.RigidBodyDesc.dynamic()
                .setTranslation(...chassisFrame.position)
                .setRotation({
                    x: chassisFrame.quaternion[0],
                    y: chassisFrame.quaternion[1],
                    z: chassisFrame.quaternion[2],
                    w: chassisFrame.quaternion[3],
                })
                .setLinearDamping(0.2)
                .setAngularDamping(0.8)
                .setCanSleep(false),
        );
        for (const col of chassisSpec.colliders) {
            assert.equal(col.shape.type, "box");
            const [sx, sy, sz] = col.shape.size;
            const cPos = [
                chassisSpec.localPosition[0] + col.localPosition[0] + chassisFrame.assetOffset[0],
                chassisSpec.localPosition[1] + col.localPosition[1] + chassisFrame.assetOffset[1],
                chassisSpec.localPosition[2] + col.localPosition[2] + chassisFrame.assetOffset[2],
            ];
            world.createCollider(
                RAPIER.ColliderDesc.cuboid(sx * 0.5, sy * 0.5, sz * 0.5)
                    .setTranslation(cPos[0], cPos[1], cPos[2])
                    .setFriction(0.6),
                chassisRb,
            );
        }
        applyRapierBodyMass(chassisRb, chassisFrame.mass, world);

        const panelSlot = allocateVehiclePanelSlot(world);
        const panelGroups = attachedPanelInteractionGroupsForSlot(panelSlot);
        const parts = planVehicleJointParts(bundle.bodies, chassisFrame.assetOffset, panelGroups);
        assert.equal(parts.length, 1);
        const doorPart = parts[0];

        const doorRb = world.createRigidBody(
            RAPIER.RigidBodyDesc.dynamic()
                .setTranslation(
                    chassisFrame.position[0] + doorPart.restRelChassisPos[0],
                    chassisFrame.position[1] + doorPart.restRelChassisPos[1],
                    chassisFrame.position[2] + doorPart.restRelChassisPos[2],
                )
                .setRotation({
                    x: doorPart.restRelChassisQuat[0],
                    y: doorPart.restRelChassisQuat[1],
                    z: doorPart.restRelChassisQuat[2],
                    w: doorPart.restRelChassisQuat[3],
                })
                .setCanSleep(false),
        );
        doorRb.userData = doorPart.userData;
        for (const col of doorPart.colliders) {
            assert.equal(col.spec.shape.type, "box");
            const [sx, sy, sz] = col.spec.shape.size;
            world.createCollider(
                RAPIER.ColliderDesc.cuboid(sx * 0.5, sy * 0.5, sz * 0.5)
                    .setTranslation(...col.position)
                    .setRotation({
                        x: col.quaternion[0],
                        y: col.quaternion[1],
                        z: col.quaternion[2],
                        w: col.quaternion[3],
                    })
                    .setCollisionGroups(col.spec.collisionGroups!)
                    .setSolverGroups(col.spec.collisionGroups!),
                doorRb,
            );
        }
        applyRapierBodyMass(doorRb, doorPart.lumpedMass, world);

        const imp = createRapierImpulseJoint(
            RAPIER,
            world,
            chassisRb,
            doorRb,
            doorPart.joint,
            doorPart.restRelParentPos,
            [0, 0, 0],
            doorPart.axisParent,
            doorPart.axisChild,
            doorPart.restRelParentQuat,
        );
        const doorRt = buildJointRuntime({
            rapier: RAPIER,
            world,
            nodeName: doorPart.spec.nodeName,
            role: doorPart.joint.role,
            kind: doorPart.joint.kind,
            object: doorPart.spec.object,
            axisParent: doorPart.axisParent,
            anchorParent: doorPart.restRelParentPos,
            limits: doorPart.joint.limits,
            drive: doorPart.joint.drive,
            breakaway: doorPart.spec.breakaway,
            rapierJoint: imp,
            parentBody: chassisRb,
            childBody: doorRb,
        });

        const solvedWheels = solveWheelLoads(bundle.wheels, bundle.totalDynamicMass, bundle.centerOfMass);
        const prevCompressions = new Float64Array(solvedWheels.length).fill(-1);
        const posV = new THREE.Vector3();
        const quatQ = new THREE.Quaternion();
        const upV = new THREE.Vector3();
        const attachWorld = new THREE.Vector3();
        const forceV = new THREE.Vector3();

        const stepSuspension = () => {
            chassisRb.resetForces(true);
            chassisRb.resetTorques(true);
            const t = chassisRb.translation();
            const q = chassisRb.rotation();
            posV.set(t.x, t.y, t.z);
            quatQ.set(q.x, q.y, q.z, q.w).normalize();
            upV.set(0, 1, 0).applyQuaternion(quatQ);
            const lv = chassisRb.linvel();
            const av = chassisRb.angvel();

            for (let i = 0; i < solvedWheels.length; i++) {
                const sw = solvedWheels[i];
                // Origin is tire crown shifted into COM frame by assetOffset
                const crownLocalX = sw.mountPos[0] + chassisFrame.assetOffset[0];
                const crownLocalY = sw.mountPos[1] + chassisFrame.assetOffset[1];
                const crownLocalZ = sw.mountPos[2] + chassisFrame.assetOffset[2];
                attachWorld.set(crownLocalX, crownLocalY, crownLocalZ).applyQuaternion(quatQ).add(posV);
                const maxRayLen = sw.tag.travel + 2 * sw.tag.radius;
                const hit = world.castRay(
                    new RAPIER.Ray(
                        { x: attachWorld.x, y: attachWorld.y, z: attachWorld.z },
                        { x: -upV.x, y: -upV.y, z: -upV.z },
                    ),
                    maxRayLen,
                    true,
                    undefined,
                    undefined,
                    undefined,
                    chassisRb,
                    (col) => {
                        const ud = col.parent()?.userData as { ecctrl?: { excludeVehicleRay?: boolean } } | undefined;
                        return ud?.ecctrl?.excludeVehicleRay !== true;
                    },
                );
                if (!hit) {
                    prevCompressions[i] = 0;
                    continue;
                }
                const distFromWheelBottom = hit.timeOfImpact - 2 * sw.tag.radius;
                const compression = Math.max(0, sw.tag.travel - distFromWheelBottom);
                const prevComp = prevCompressions[i];
                const compVel = prevComp < 0 ? 0 : (compression - prevComp) / dt;
                prevCompressions[i] = compression;

                const rVec = attachWorld.clone().sub(posV);
                const velY = (lv.y + (av.z * rVec.x - av.x * rVec.z)) * upV.y;
                const normalN = Math.max(0, compression * sw.springK + compVel * sw.dampingC - velY * sw.dampingC * 0.25);
                forceV.copy(upV).multiplyScalar(normalN);
                chassisRb.addForceAtPoint(
                    { x: forceV.x, y: forceV.y, z: forceV.z },
                    { x: attachWorld.x, y: attachWorld.y, z: attachWorld.z },
                    true,
                );
            }
            world.step();
        };

        // Settle chassis under gravity + suspension spring/damper
        for (let step = 0; step < 240; step++)
            stepSuspension();

        const settledPos = chassisRb.translation();
        const settledVel = chassisRb.linvel();
        assert.ok(Number.isFinite(settledPos.x) && Number.isFinite(settledPos.y) && Number.isFinite(settledPos.z));
        assert.ok(settledPos.y > 0.35 && settledPos.y < 1.2, `settled chassis y=${settledPos.y}`);
        assert.ok(Math.hypot(settledVel.x, settledVel.y, settledVel.z) < 0.25, `chassis failed to settle: vel=${JSON.stringify(settledVel)}`);

        // Open hinged door via motor drive within [min, max] limits
        const limits = doorRt.limits!;
        const openTarget = openTargetForLimits(limits);
        doorRt.applyTarget(openTarget);
        for (let step = 0; step < 120; step++)
            stepSuspension();

        const openedCoord = doorRt.getCoordinate();
        assert.equal(isJointOpen(doorRt), true);
        assert.ok(openedCoord > 0.5, `expected door to swing open, got ${openedCoord}`);
        assert.ok(openedCoord >= limits[0] - 0.02 && openedCoord <= limits[1] + 0.02, `door coordinate ${openedCoord} exceeded limits [${limits[0]}, ${limits[1]}]`);

        // Close hinged door back to closed limit
        const closedTarget = closedTargetForLimits(limits);
        doorRt.applyTarget(closedTarget);
        for (let step = 0; step < 120; step++)
            stepSuspension();

        const closedCoord = doorRt.getCoordinate();
        assert.equal(isJointOpen(doorRt), false);
        assert.ok(Math.abs(closedCoord - closedTarget) < 0.05, `expected door to close near ${closedTarget}, got ${closedCoord}`);

        releaseVehiclePanelSlot(world, panelSlot);

        // Disabled-wheel and disabled-propeller reset helpers clear state cleanly
        const mkWheel = (name: string): WheelInfoType => ({
            id: name,
            name,
            rayPos: new THREE.Vector3(),
            rayDir: new THREE.Vector3(0, -1, 0),
            rayRot: new THREE.Quaternion(),
            rayUpDir: new THREE.Vector3(0, 1, 0),
            rayFwdDir: new THREE.Vector3(0, 0, 1),
            rayLeftDir: new THREE.Vector3(1, 0, 0),
            floatImp: new THREE.Vector3(0, 120, 0),
            rayHit: { timeOfImpact: 0.2 } as unknown as WheelInfoType["rayHit"],
            rayHitBody: ground as unknown as WheelInfoType["rayHitBody"],
            rayHitPos: new THREE.Vector3(),
            rayHitNormal: new THREE.Vector3(0, 1, 0),
            rayHitFriciton: 1,
            rayOriginVel: new THREE.Vector3(),
            rayHitPointVel: new THREE.Vector3(),
            isOnPlatform: true,
            lngSlipRatio: 0.4,
            latSlipRatio: -0.2,
            slipStrength: 0.5,
            lngAxis: new THREE.Vector3(0, 0, 1),
            latAxis: new THREE.Vector3(1, 0, 0),
            lngFricImp: new THREE.Vector3(0, 0, 50),
            latFricImp: new THREE.Vector3(20, 0, 0),
            effInertia: 3.5,
            supPos: new THREE.Vector3(),
            steerAngle: 0.1,
            driveTorque: 100,
            brakeTorque: 0,
            wheelLinVel: 10,
            wheelAngVel: 28,
        });

        let throttleCalls: Record<string, number[]> = { prop_l: [], prop_r: [] };
        const mkProp = (name: string): PropellerInfoType => ({
            id: name,
            name,
            maxThrust: 1800,
            boostMultiplier: 2.2,
            thrustPos: new THREE.Vector3(0, 0, -2),
            thrustDir: new THREE.Vector3(0, 0, 1),
            thrustPot: new THREE.Vector3(0, 0, 1800),
            torqueDir: new THREE.Vector3(0, 0, 1),
            torquePot: new THREE.Vector3(0, 0, 450),
            worldThrustPos: new THREE.Vector3(),
            worldThrustDir: new THREE.Vector3(0, 0, 1),
            worldTorqueDir: new THREE.Vector3(0, 0, 1),
            thrustImpulse: new THREE.Vector3(0, 0, 30),
            torqueImpulse: new THREE.Vector3(0, 0, 7.5),
            finalThrottle: 1.5,
            throttle: 0.9,
            setThrottle: (v: number) => {
                throttleCalls[name].push(v);
            },
            lx: 0,
            ly: 0,
            lz: 1800,
            ax: 0,
            ay: 0,
            az: 450,
        });

        const wfl = mkWheel("wheel_fl");
        const wrl = mkWheel("wheel_rl");
        const pl = mkProp("prop_l");
        const pr = mkProp("prop_r");
        const mockHandle = {
            wheelsInfo: new Map([
                ["wheel_fl", { current: wfl }],
                ["wheel_rl", { current: wrl }],
            ]),
            propellersInfo: new Map([
                ["prop_l", { current: pl }],
                ["prop_r", { current: pr }],
            ]),
        } as unknown as EcctrlVehicleHandle;

        // Selective front-wheel + prop_r disable clears only front wheels and prop_r
        resetDisabledRotors(mockHandle, {
            wheelsAllOff: false,
            frontOff: true,
            rearOff: false,
            propsOff: false,
            frontWheelNames: new Set(["wheel_fl", "wheel_fr"]),
            disabledPropNames: new Set(["prop_r"]),
        });
        assert.equal(wfl.rayHit, null);
        assert.equal(wfl.rayHitBody, null);
        assert.equal(wfl.floatImp.lengthSq(), 0);
        assert.equal(wfl.lngFricImp.lengthSq(), 0);
        assert.equal(wfl.latFricImp.lengthSq(), 0);
        assert.equal(wfl.lngSlipRatio, 0);
        assert.equal(wfl.latSlipRatio, 0);
        assert.equal(wfl.isOnPlatform, false);
        assert.equal(wfl.effInertia, 0);
        assert.ok(wrl.rayHit !== null, "rear wheel should remain untouched when only frontOff=true");

        assert.equal(pr.lz, 0);
        assert.equal(pr.az, 0);
        assert.equal(pr.thrustImpulse.lengthSq(), 0);
        assert.equal(pr.torqueImpulse.lengthSq(), 0);
        assert.equal(pr.finalThrottle, 0);
        assert.equal(pr.throttle, 0);
        assert.deepEqual(throttleCalls.prop_r, [0]);
        assert.equal(pl.lz, 1800, "prop_l should remain untouched when only prop_r is disabled");

        // Full reset clears remaining wheels and propellers
        resetWheelHits(mockHandle);
        resetPropellerOutputs(mockHandle);
        assert.equal(wrl.rayHit, null);
        assert.equal(pl.lz, 0);
        assert.equal(pl.finalThrottle, 0);
        assert.deepEqual(throttleCalls.prop_l, [0]);
    } finally {
        world.free();
        disposeKhrBundle(bundle);
    }
});

test("packed subpath imports (index, react, ecctrl, vehicle, gate) and zero useBeforePhysicsStep/toggle* in src/ecctrl", async () => {
    // Verify static import boundaries across all 5 subpaths
    const idxGraph = collectTransitiveImports("index.js");
    for (const ext of idxGraph.externals) {
        for (const forbidden of ["react", "react-dom", "@react-three/fiber", "@react-three/rapier", "@dimforge/rapier3d-compat", "@pinkaphant/ecctrl"]) {
            assert.equal(matchesPackage(ext, forbidden), false, `dist/index.js must not import "${ext}"`);
        }
    }

    const reactGraph = collectTransitiveImports("react.js");
    for (const ext of reactGraph.externals) {
        assert.equal(matchesPackage(ext, "@pinkaphant/ecctrl"), false, `dist/react.js must not import "${ext}"`);
    }

    collectTransitiveImports("ecctrl.js");
    collectTransitiveImports("vehicle.js");
    collectTransitiveImports("gate.js");

    // Verify dynamic imports resolve cleanly in Node
    const [indexMod, reactMod, ecctrlMod, vehicleMod, gateMod] = await Promise.all([
        import(pathToFileURL(path.join(DIST_DIR, "index.js")).href),
        import(pathToFileURL(path.join(DIST_DIR, "react.js")).href),
        import(pathToFileURL(path.join(DIST_DIR, "ecctrl.js")).href),
        import(pathToFileURL(path.join(DIST_DIR, "vehicle.js")).href),
        import(pathToFileURL(path.join(DIST_DIR, "gate.js")).href),
    ]);

    assert.equal(typeof indexMod.loadKhrGlb, "function");
    assert.equal(typeof indexMod.exportKhrGlb, "function");
    assert.equal(typeof reactMod.PhysicsWorld, "function");
    assert.equal(typeof reactMod.KhrAssembly, "function");
    assert.equal(typeof gateMod.inspectAndNormalizeSiAsset, "function");

    assert.equal(typeof ecctrlMod.KhrVehicle, "function");
    assert.equal(typeof ecctrlMod.KhrVehicleJoints, "function");
    assert.equal(typeof ecctrlMod.solveWheelLoads, "function");
    assert.equal(typeof ecctrlMod.createComChassisFrame, "function");
    assert.equal(typeof ecctrlMod.mergeVehiclePanelUserData, "function");
    assert.equal(typeof ecctrlMod.planVehicleJointParts, "function");
    assert.equal(ecctrlMod.STANDARD_GRAVITY, 9.81);

    assert.equal(vehicleMod.KhrVehicle, ecctrlMod.KhrVehicle);
    assert.equal(vehicleMod.KhrVehicleJoints, ecctrlMod.KhrVehicleJoints);
    assert.equal(vehicleMod.solveWheelLoads, ecctrlMod.solveWheelLoads);

    // Audit src/ecctrl/* directly
    for (const file of collectSourceFiles(path.join(ROOT_DIR, "src/ecctrl"))) {
        const text = fs.readFileSync(file, "utf8");
        assert.equal(text.includes("useBeforePhysicsStep"), false, `${file} must not reference useBeforePhysicsStep`);
        assert.equal(/\btoggle[A-Z]\w*/.test(text), false, `${file} must not define toggle* helpers`);
    }
});

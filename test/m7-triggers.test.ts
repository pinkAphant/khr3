import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import {
    cloneKhrBundle,
    exportKhrGlb,
    type KhrExportNodeSpec,
    KhrValidationError,
    loadKhrGlb,
    patchGlbJsonChunk,
    validateKhrGlb,
} from "../src/index.js";

const near = (a: readonly number[], b: readonly number[], eps = 1e-6): void => {
    assert.equal(a.length, b.length);
    a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < eps, `component ${i}: ${v} vs ${b[i]}`));
};

function buildScene(): THREE.Group {
    const scene = new THREE.Group();

    const car = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial());
    car.name = "Car";

    const door = new THREE.Object3D();
    door.name = "DoorSensor";
    door.position.set(1, 0, 0);
    door.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 2);
    car.add(door);

    const finish = new THREE.Object3D();
    finish.name = "FinishLine";
    finish.position.set(0, 0, 50);

    const meshTrigger = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 2), new THREE.MeshStandardMaterial());
    meshTrigger.name = "MeshZone";
    meshTrigger.position.set(5, 0, 0);

    scene.add(car, finish, meshTrigger);
    return scene;
}

const specs: KhrExportNodeSpec[] = [
    { nodeName: "Car", motion: { mass: 100 }, collider: { shape: { type: "box", size: [1, 1, 1] } } },
    { nodeName: "DoorSensor", trigger: { shape: { type: "box", size: [1, 2, 1] } } },
    { nodeName: "FinishLine", trigger: { shape: { type: "box", size: [20, 4, 1] } } },
    { nodeName: "MeshZone", trigger: { meshNodeName: "MeshZone", convexHull: true } },
];

test("triggers round-trip through export, validation and load", async () => {
    const glb = await exportKhrGlb(buildScene(), specs);
    const check = validateKhrGlb(glb);
    assert.equal(check.valid, true, check.issues.join("; "));

    const bundle = await loadKhrGlb(glb);
    const triggers = bundle.triggers ?? [];
    const byName = new Map(triggers.map((t) => [t.nodeName, t]));
    assert.deepEqual([...byName.keys()].sort(), ["DoorSensor", "FinishLine", "MeshZone"]);

    const door = byName.get("DoorSensor")!;
    assert.equal(door.ownerBodyNodeName, "Car");
    assert.deepEqual(door.shape, { type: "box", size: [1, 2, 1] });
    near(door.localPosition, [1, 0, 0]);
    near(door.localQuaternion, [0, Math.SQRT1_2, 0, Math.SQRT1_2]);

    const finish = byName.get("FinishLine")!;
    assert.equal(finish.ownerBodyNodeName, null);
    near(finish.localPosition, [0, 0, 50]);

    const mesh = byName.get("MeshZone")!;
    assert.equal(mesh.ownerBodyNodeName, null);
    assert.equal(mesh.shape.type, "convexHull");
});

test("motion + collider + trigger on the same body", async () => {
    const scene = new THREE.Group();
    const box = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial());
    box.name = "Box";
    const sensor = new THREE.Object3D();
    sensor.name = "Sensor";
    sensor.position.set(0, 2, 0);
    box.add(sensor);
    scene.add(box);

    const glb = await exportKhrGlb(scene, [
        { nodeName: "Box", motion: { mass: 10 }, collider: { shape: { type: "box", size: [1, 1, 1] } } },
        { nodeName: "Sensor", trigger: { shape: { type: "sphere", radius: 2 } } },
    ]);
    const bundle = await loadKhrGlb(glb);
    assert.equal(bundle.bodies.length, 1);
    assert.equal(bundle.bodies[0].colliders.length, 1);
    const t = bundle.triggers!.find((t) => t.nodeName === "Sensor")!;
    assert.equal(t.ownerBodyNodeName, "Box");
    near(t.localPosition, [0, 2, 0]);
});

test("triggers add no colliders, mass or inertia to their body", async () => {
    const withTriggers = await loadKhrGlb(await exportKhrGlb(buildScene(), specs));
    const withoutTriggers = await loadKhrGlb(await exportKhrGlb(buildScene(), specs.slice(0, 1)));
    const car = withTriggers.bodies.find((b) => b.nodeName === "Car")!;
    const bare = withoutTriggers.bodies.find((b) => b.nodeName === "Car")!;
    assert.equal(withTriggers.bodies.length, 1, "trigger-only nodes must not create bodies");
    assert.equal(car.colliders.length, 1);
    assert.equal(car.mass, 100);
    near(car.centerOfMass, bare.centerOfMass);
    near(car.inertiaDiagonal, bare.inertiaDiagonal);
    assert.equal(withTriggers.totalDynamicMass, withoutTriggers.totalDynamicMass);
});

test("cloneKhrBundle deep-copies triggers onto the cloned scene", async () => {
    const bundle = await loadKhrGlb(await exportKhrGlb(buildScene(), specs));
    const clone = cloneKhrBundle(bundle);
    const src = bundle.triggers!.find((t) => t.nodeName === "DoorSensor")!;
    const dst = clone.triggers!.find((t) => t.nodeName === "DoorSensor")!;
    assert.notEqual(dst.object, src.object);
    assert.equal(dst.object.name, "DoorSensor");
    let inClone = false;
    clone.scene.traverse((o) => {
        if (o === dst.object)
            inClone = true;
    });
    assert.ok(inClone, "cloned trigger object must live in the cloned scene");
    assert.notEqual(dst.localPosition, src.localPosition);
    assert.deepEqual(dst.localPosition, src.localPosition);
});

test("exported glb has no collisionFilter on triggers", async () => {
    const glb = await exportKhrGlb(buildScene(), specs);
    const { gltf } = validateKhrGlb(glb);
    for (const node of gltf.nodes ?? []) {
        const phys = node.extensions?.KHR_physics_rigid_bodies as Record<string, unknown> | undefined;
        const trig = phys?.trigger as Record<string, unknown> | undefined;
        if (trig) {
            assert.equal(trig.collisionFilter, undefined, `${node.name} trigger must not have collisionFilter`);
            assert.equal(trig.nodes, undefined, `${node.name} trigger must not have nodes (no compound export)`);
        }
    }
});

test("a compound trigger in a glb file loads its geometry members individually", async () => {
    const scene = buildScene();
    const pickup = new THREE.Object3D();
    pickup.name = "Pickup";
    pickup.position.set(10, 0, 0);
    const a = new THREE.Object3D();
    a.name = "PickupA";
    a.position.set(0, 1, 0);
    const b = new THREE.Object3D();
    b.name = "PickupB";
    b.position.set(0, 2, 0);
    pickup.add(a, b);
    scene.add(pickup);

    const baseGlb = await exportKhrGlb(scene, [
        ...specs,
        { nodeName: "PickupA", trigger: { shape: { type: "sphere", radius: 0.5 } } },
        { nodeName: "PickupB", trigger: { shape: { type: "sphere", radius: 0.25 } } },
    ]);
    const glb = patchGlbJsonChunk(baseGlb, (g) => {
        const nodes = g.nodes!;
        const idx = (name: string): number => nodes.findIndex((n) => n.name === name);
        const pickupNode = nodes[idx("Pickup")];
        pickupNode.extensions = {
            ...pickupNode.extensions,
            KHR_physics_rigid_bodies: { trigger: { nodes: [idx("PickupA"), idx("PickupB")] } },
        };
    });
    assert.equal(validateKhrGlb(glb).valid, true, "compound trigger file should validate");

    const bundle = await loadKhrGlb(glb);
    const triggerNames = bundle.triggers!.map((t) => t.nodeName).sort();
    assert.ok(triggerNames.includes("PickupA"));
    assert.ok(triggerNames.includes("PickupB"));
    assert.ok(!triggerNames.includes("Pickup"), "compound parent is not a geometry trigger");
});

test("a file with collisionFilter on a trigger loads without baking it", async () => {
    const glb = await exportKhrGlb(buildScene(), specs);
    type Json = Record<string, unknown>;
    const patched = patchGlbJsonChunk(glb, (g) => {
        g.extensions ??= {};
        const root = (g.extensions.KHR_physics_rigid_bodies ??= {}) as Json;
        const filters = (root.collisionFilters ??= []) as Json[];
        filters.push({ collisionSystems: ["sensor"], collideWithSystems: ["vehicle"] });
        const finish = g.nodes!.find((n) => n.name === "FinishLine")!;
        const trigger = (finish.extensions!.KHR_physics_rigid_bodies as Json).trigger as Json;
        trigger.collisionFilter = filters.length - 1;
    });
    assert.equal(validateKhrGlb(patched).valid, true, validateKhrGlb(patched).issues.join("; "));
    const bundle = await loadKhrGlb(patched);
    const finish = bundle.triggers!.find((t) => t.nodeName === "FinishLine")!;
    assert.ok(finish, "trigger with collisionFilter still loads");
    assert.equal("collisionGroups" in finish, false, "no bitmask on loaded trigger");
});

test("validateKhrGlb rejects invalid trigger schemas", async () => {
    const glb = await exportKhrGlb(buildScene(), specs);
    const { gltf } = validateKhrGlb(glb);
    const idx = (name: string): number => gltf.nodes!.findIndex((n) => n.name === name);
    const patchTrigger = (node: string, trigger: unknown): ArrayBuffer =>
        patchGlbJsonChunk(glb, (g) => {
            const n = g.nodes![idx(node)];
            n.extensions = { ...n.extensions, KHR_physics_rigid_bodies: { trigger } };
        });

    const cases: Array<[string, ArrayBuffer, RegExp]> = [
        ["geometry and nodes", patchTrigger("FinishLine", { geometry: { shape: 0 }, nodes: [idx("DoorSensor")] }), /exactly one of geometry or nodes/],
        ["neither", patchTrigger("FinishLine", {}), /exactly one of geometry or nodes/],
        ["out-of-bounds shape", patchTrigger("FinishLine", { geometry: { shape: 99 } }), /missing trigger\.geometry\.shape/],
        ["compound with collisionFilter", patchTrigger("FinishLine", { nodes: [idx("DoorSensor")], collisionFilter: 0 }), /compound trigger cannot specify collisionFilter/],
    ];
    for (const [label, bad, pattern] of cases) {
        const result = validateKhrGlb(bad);
        assert.equal(result.valid, false, `${label}: expected invalid`);
        assert.ok(result.issues.some((i) => pattern.test(i)), `${label}: ${result.issues.join("; ")}`);
        await assert.rejects(() => loadKhrGlb(bad), KhrValidationError, label);
    }
});

test("exportKhrGlb rejects malformed trigger specs", async () => {
    const reject = (spec: KhrExportNodeSpec, pattern: RegExp) =>
        assert.rejects(() => exportKhrGlb(buildScene(), [spec]), pattern);
    await reject({ nodeName: "FinishLine", trigger: {} as never }, /exactly one of shape or meshNodeName/);
    await reject({ nodeName: "FinishLine", trigger: { shape: { type: "sphere", radius: 1 }, meshNodeName: "MeshZone" } as never }, /exactly one of/);
    await reject({ nodeName: "MeshZone", trigger: { meshNodeName: "MeshZone" } }, /requires explicit boolean convexHull/);
    await reject({ nodeName: "FinishLine", trigger: { shape: { type: "sphere", radius: 1 }, convexHull: true } as never }, /convexHull without meshNodeName/);
    await reject(
        { nodeName: "Car", motion: { mass: 1 }, extensions: { KHR_physics_rigid_bodies: {} }, trigger: { shape: { type: "sphere", radius: 1 } } },
        /motion\/collider\/trigger\/joint/,
    );
});

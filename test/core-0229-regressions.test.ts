import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import * as THREE from "three";
import { cloneKhrBundle, exportKhrGlb, loadKhrGlb } from "../src/index.js";
import { assignRef } from "../src/react.js";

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

test("cloneKhrBundle rebinds SkinnedMesh skeletons independently without mutating template bones", async () => {
    const scene = new THREE.Group();
    scene.name = "RigRoot";
    const rootBone = new THREE.Bone();
    rootBone.name = "Hips";
    const armBone = new THREE.Bone();
    armBone.name = "Arm_L";
    armBone.position.set(0, 1, 0);
    rootBone.add(armBone);

    const geo = new THREE.BoxGeometry(0.2, 1.0, 0.2, 1, 4, 1);
    const pos = geo.getAttribute("position");
    const skinIndices = new Uint16Array(pos.count * 4);
    const skinWeights = new Float32Array(pos.count * 4);
    for (let i = 0; i < pos.count; i++) {
        const y = pos.getY(i);
        skinIndices[i * 4] = y > 0 ? 1 : 0;
        skinWeights[i * 4] = 1;
    }
    geo.setAttribute("skinIndex", new THREE.BufferAttribute(skinIndices, 4));
    geo.setAttribute("skinWeight", new THREE.BufferAttribute(skinWeights, 4));

    const skinned = new THREE.SkinnedMesh(geo, new THREE.MeshStandardMaterial());
    skinned.name = "AvatarMesh";
    skinned.add(rootBone);
    const skeleton = new THREE.Skeleton([rootBone, armBone]);
    skinned.bind(skeleton);
    scene.add(skinned);
    scene.updateMatrixWorld(true);

    const glb = await exportKhrGlb(scene, [
        {
            nodeName: "RigRoot",
            motion: { mass: 70 },
            collider: { shape: { type: "capsule", height: 1.0, radiusTop: 0.3, radiusBottom: 0.3 } },
        },
    ]);
    const template = await loadKhrGlb(glb);
    const cloneA = cloneKhrBundle(template);
    const cloneB = cloneKhrBundle(template);

    const getSkinned = (root: THREE.Object3D): THREE.SkinnedMesh => {
        let found: THREE.SkinnedMesh | null = null;
        root.traverse((n) => {
            if ((n as THREE.SkinnedMesh).isSkinnedMesh) found = n as THREE.SkinnedMesh;
        });
        assert.ok(found, "Expected SkinnedMesh");
        return found;
    };

    const smT = getSkinned(template.scene);
    const smA = getSkinned(cloneA.scene);
    const smB = getSkinned(cloneB.scene);

    assert.notEqual(smA.skeleton, smT.skeleton);
    assert.notEqual(smA.skeleton.bones[1], smT.skeleton.bones[1]);
    assert.notEqual(smA.skeleton.bones[1], smB.skeleton.bones[1]);

    template.scene.updateMatrixWorld(true);
    cloneA.scene.updateMatrixWorld(true);
    cloneB.scene.updateMatrixWorld(true);
    smT.skeleton.update();
    smA.skeleton.update();
    smB.skeleton.update();

    let topIdx = 0;
    const pAttr = smA.geometry.getAttribute("position");
    for (let i = 0; i < pAttr.count; i++) {
        if (pAttr.getY(i) > pAttr.getY(topIdx)) topIdx = i;
    }

    const baseVertB = smB.getVertexPosition(topIdx, new THREE.Vector3()).applyMatrix4(smB.matrixWorld);
    smA.skeleton.bones[1].rotation.z = Math.PI / 2;
    cloneA.scene.updateMatrixWorld(true);
    cloneB.scene.updateMatrixWorld(true);
    smA.skeleton.update();
    smB.skeleton.update();

    const movedVertA = smA.getVertexPosition(topIdx, new THREE.Vector3()).applyMatrix4(smA.matrixWorld);
    const afterVertB = smB.getVertexPosition(topIdx, new THREE.Vector3()).applyMatrix4(smB.matrixWorld);

    assert.ok(baseVertB.distanceTo(afterVertB) < 1e-6, "Clone B should remain unaffected by Clone A bone rotation");
    assert.ok(movedVertA.distanceTo(afterVertB) > 0.2, "Clone A vertex should deform with its own Arm_L bone");
});

test("assignRef forwards React 19 ref cleanup functions and zero useBeforePhysicsStep or toggle* exists in src", () => {
    let cleaned = 0;
    const cbRef = (val: { id: number } | null) => {
        if (!val) return;
        return () => {
            cleaned += 1;
        };
    };
    const cleanup = assignRef(cbRef, { id: 1 });
    assert.equal(typeof cleanup, "function");
    cleanup?.();
    assert.equal(cleaned, 1);

    const srcDir = path.resolve(import.meta.dirname, "../src");
    for (const file of collectSourceFiles(srcDir)) {
        const text = fs.readFileSync(file, "utf8");
        assert.equal(
            text.includes("useBeforePhysicsStep"),
            false,
            `${file} must use useFrame with world.timestep instead of useBeforePhysicsStep`,
        );
        assert.equal(
            /\btoggle(?:Joint|HitObject|RolePrefix|DrivenJoint)\b/.test(text),
            false,
            `${file} must not contain removed toggle* joint helpers`,
        );
    }
});

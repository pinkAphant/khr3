import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import { inspectAndNormalizeSiAsset } from "../src/gate.js";

test("gate bakes shared geometry independently for each mesh scale", () => {
    const sharedGeometry = new THREE.BoxGeometry(1, 1, 1);
    const material = new THREE.MeshBasicMaterial();
    const first = new THREE.Mesh(sharedGeometry, material);
    const second = new THREE.Mesh(sharedGeometry, material);
    first.scale.setScalar(2);
    second.scale.setScalar(3);

    const root = new THREE.Group();
    root.add(first, second);

    const result = inspectAndNormalizeSiAsset(
        root,
        { min: 1, max: 10 },
        { bake: true, groundAndCenter: false },
    );

    assert.equal(result.valid, true, `issues: ${result.issues.join("; ")}`);
    const firstSize = new THREE.Box3().setFromObject(first).getSize(new THREE.Vector3());
    const secondSize = new THREE.Box3().setFromObject(second).getSize(new THREE.Vector3());
    assert.deepEqual(firstSize.toArray(), [2, 2, 2]);
    assert.deepEqual(secondSize.toArray(), [3, 3, 3]);
    sharedGeometry.computeBoundingBox();
    assert.deepEqual(sharedGeometry.boundingBox!.getSize(new THREE.Vector3()).toArray(), [1, 1, 1]);

    first.geometry.dispose();
    if (second.geometry !== first.geometry)
        second.geometry.dispose();
    sharedGeometry.dispose();
    material.dispose();
});

import assert from "node:assert/strict";
import { test } from "node:test";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
    cloneKhrBundle,
    disposeKhrBundle,
    disposeSceneGpuResources,
    registerMountedSubtree,
    snapshotSceneWithMountedSubtrees,
} from "../src/clone.ts";
import { createKhrGltfPlugin } from "../src/loader.ts";
import type { KhrAssetBundle } from "../src/types.ts";
import { KhrGLTFLoader, useKhrGlb } from "../src/useKhrGlb.ts";

function makeBundle(): { bundle: KhrAssetBundle; geometry: THREE.BufferGeometry; material: THREE.Material; texture: THREE.Texture } {
    const geometry = new THREE.BufferGeometry();
    const texture = new THREE.Texture();
    const material = new THREE.MeshBasicMaterial({ map: texture });
    const scene = new THREE.Group();
    scene.add(new THREE.Mesh(geometry, material));
    return {
        bundle: {
            scene,
            bodies: [],
            wheels: [],
            propellers: [],
            sockets: {},
            totalDynamicMass: 0,
            centerOfMass: [0, 0, 0],
        },
        geometry,
        material,
        texture,
    };
}

function disposalCount(resource: THREE.BufferGeometry | THREE.Material | THREE.Texture): () => number {
    let count = 0;
    resource.addEventListener("dispose", () => { count++; });
    return () => count;
}

test("scene disposal visits textures nested in uniforms and arrays", () => {
    const uniformTexture = new THREE.Texture();
    const arrayTexture = new THREE.Texture();
    const material = new THREE.ShaderMaterial({
        uniforms: {
            nested: { value: uniformTexture },
            many: { value: [arrayTexture] },
        },
    });
    const root = new THREE.Group();
    root.add(new THREE.Mesh(new THREE.BufferGeometry(), material));
    const uniformDisposals = disposalCount(uniformTexture);
    const arrayDisposals = disposalCount(arrayTexture);

    disposeSceneGpuResources([root]);

    assert.equal(uniformDisposals(), 1);
    assert.equal(arrayDisposals(), 1);
});

test("template resources stay alive until its last clone is disposed", () => {
    const { bundle, geometry, material, texture } = makeBundle();
    const geometryDisposals = disposalCount(geometry);
    const materialDisposals = disposalCount(material);
    const textureDisposals = disposalCount(texture);
    const clone = cloneKhrBundle(bundle);

    disposeKhrBundle(bundle);
    assert.equal(geometryDisposals(), 0);
    assert.equal(materialDisposals(), 0);
    assert.equal(textureDisposals(), 0);

    disposeKhrBundle(clone);
    assert.equal(geometryDisposals(), 1);
    assert.equal(materialDisposals(), 1);
    assert.equal(textureDisposals(), 1);
});

test("subtree restoration reattaches earlier restorers when a later one throws", () => {
    const root = new THREE.Group();
    const originalParent = new THREE.Group();
    const object = new THREE.Group();
    root.add(originalParent);
    originalParent.add(object);

    registerMountedSubtree(root, () => () => {
        throw new Error("restorer failed");
    });
    registerMountedSubtree(root, () => {
        originalParent.remove(object);
        return () => { originalParent.add(object); };
    });

    assert.throws(() => snapshotSceneWithMountedSubtrees(root), /restorer failed/);
    assert.equal(object.parent, originalParent);
});

test("KHR extraction failure disposes the partially parsed scene", () => {
    const { bundle, geometry, material, texture } = makeBundle();
    const geometryDisposals = disposalCount(geometry);
    const materialDisposals = disposalCount(material);
    const textureDisposals = disposalCount(texture);
    const plugin = createKhrGltfPlugin()({} as never);
    const gltf = {
        scene: bundle.scene,
        parser: { json: undefined },
        userData: {},
    };

    assert.throws(() => plugin.afterRoot!(gltf as never), /parsed JSON/i);
    assert.equal(geometryDisposals(), 1);
    assert.equal(materialDisposals(), 1);
    assert.equal(textureDisposals(), 1);
});

test("clearing a loaded KHR asset disposes its cached template", () => {
    const { bundle, geometry, material, texture } = makeBundle();
    const geometryDisposals = disposalCount(geometry);
    const materialDisposals = disposalCount(material);
    const textureDisposals = disposalCount(texture);
    const originalLoad = GLTFLoader.prototype.load;
    GLTFLoader.prototype.load = function (_url, onLoad) {
        onLoad({ scene: bundle.scene, userData: { khrBundle: bundle } } as never);
    } as typeof originalLoad;

    try {
        new KhrGLTFLoader().load("memory://khr-clear-test", () => {});
        useKhrGlb.clear("memory://khr-clear-test");
    }
    finally {
        GLTFLoader.prototype.load = originalLoad;
    }

    assert.equal(geometryDisposals(), 1);
    assert.equal(materialDisposals(), 1);
    assert.equal(textureDisposals(), 1);
});

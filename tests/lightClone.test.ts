import assert from "node:assert/strict";
import { describe, test } from "node:test";
import * as THREE from "three";
import { cloneKhrBundle, disposeKhrBundle, type KhrAssetBundle } from "../src/index.js";

describe("cloneKhrBundle light targets", () => {
    test("rebinds SpotLight and DirectionalLight targets so beams turn with cloned chassis", () => {
        const scene = new THREE.Group();
        scene.name = "CarRoot";

        const spot = new THREE.SpotLight(0xfff1d0, 1200, 70, 0.5, 0.35, 2);
        spot.name = "headlight_l";
        spot.position.set(0.7, 0.65, 2.0);
        spot.target.position.set(0, -0.65, 22);
        spot.add(spot.target);
        scene.add(spot);

        const dir = new THREE.DirectionalLight(0xffffff, 2);
        dir.name = "aux_dir";
        dir.position.set(0, 1, 0);
        dir.target.position.set(0, 0, 10);
        dir.add(dir.target);
        scene.add(dir);

        const template: KhrAssetBundle = {
            scene,
            bodies: [],
            wheels: [],
            propellers: [],
            sockets: Object.create(null),
            totalDynamicMass: 1200,
            centerOfMass: [0, 0.3, 0],
        };

        const cloned = cloneKhrBundle(template);
        let clonedSpot: THREE.SpotLight | null = null;
        let clonedDir: THREE.DirectionalLight | null = null;
        cloned.scene.traverse((obj) => {
            if ((obj as THREE.SpotLight).isSpotLight)
                clonedSpot = obj as THREE.SpotLight;
            if ((obj as THREE.DirectionalLight).isDirectionalLight)
                clonedDir = obj as THREE.DirectionalLight;
        });

        assert.ok(clonedSpot, "cloned SpotLight present");
        assert.ok(clonedDir, "cloned DirectionalLight present");
        assert.equal((clonedSpot as THREE.SpotLight).target.parent, clonedSpot, "cloned SpotLight.target must stay parented to clonedSpot");
        assert.equal((clonedDir as THREE.DirectionalLight).target.parent, clonedDir, "cloned DirectionalLight.target must stay parented to clonedDir");

        // Rotate cloned car 90 deg around Y (+Z forward -> +X world) and verify beam direction turns with the car.
        cloned.scene.position.set(10, 0, 5);
        cloned.scene.rotation.set(0, Math.PI / 2, 0);
        cloned.scene.updateMatrixWorld(true);

        const lightWorld = new THREE.Vector3();
        const targetWorld = new THREE.Vector3();
        (clonedSpot as THREE.SpotLight).getWorldPosition(lightWorld);
        (clonedSpot as THREE.SpotLight).target.getWorldPosition(targetWorld);
        const beamDir = targetWorld.sub(lightWorld).normalize();
        assert.ok(beamDir.x > 0.99, `expected rotated headlight beam along +X, got (${beamDir.x.toFixed(3)}, ${beamDir.y.toFixed(3)}, ${beamDir.z.toFixed(3)})`);

        disposeKhrBundle(cloned, { disposeTemplate: true });
    });
});

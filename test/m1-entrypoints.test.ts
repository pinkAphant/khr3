import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import test from "node:test";
import { pathToFileURL } from "node:url";
import * as THREE from "three";

const ROOT_DIR = path.resolve(import.meta.dirname, "..");
const DIST_DIR = path.join(ROOT_DIR, "dist");

function extractModuleSpecifiers(source: string): string[] {
    const specs: string[] = [];
    const patterns = [
        /(?:import|export)\s+(?:[^"'`]*?\s+from\s+)?["']([^"']+)["']/g,
        /import\s*\(\s*["']([^"']+)["']\s*\)/g,
    ];
    for (const re of patterns) {
        for (const match of source.matchAll(re)) {
            specs.push(match[1]);
        }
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

test("dist/index.js and transitive local chunks have zero React, R3F, Rapier, or ecctrl imports", () => {
    const { files, externals } = collectTransitiveImports("index.js");
    assert.ok(files.length >= 1, "Expected dist/index.js in import graph");

    const forbidden = [
        "react",
        "react-dom",
        "@react-three/fiber",
        "@react-three/rapier",
        "@dimforge/rapier3d-compat",
        "@pinkaphant/ecctrl",
    ];
    for (const ext of externals) {
        for (const pkg of forbidden) {
            assert.equal(
                matchesPackage(ext, pkg),
                false,
                `dist/index.js transitive graph (${files.join(", ")}) must not import "${ext}"`,
            );
        }
    }
});

test("dist/react.js and transitive local chunks have zero @pinkaphant/ecctrl imports", () => {
    const { files, externals } = collectTransitiveImports("react.js");
    assert.ok(files.length >= 1, "Expected dist/react.js in import graph");

    for (const ext of externals) {
        assert.equal(
            matchesPackage(ext, "@pinkaphant/ecctrl"),
            false,
            `dist/react.js transitive graph (${files.join(", ")}) must not import "${ext}"`,
        );
    }
});

test("dynamic import() of ./dist/index.js and ./dist/gate.js succeeds in Node", async () => {
    const indexUrl = pathToFileURL(path.join(DIST_DIR, "index.js")).href;
    const gateUrl = pathToFileURL(path.join(DIST_DIR, "gate.js")).href;

    const indexMod = await import(indexUrl);
    const gateMod = await import(gateUrl);

    assert.equal(typeof indexMod.KhrValidationError, "function");
    assert.equal(indexMod.KHR_TRIMESH_FLAGS, 144);
    assert.equal(indexMod.PINNED_KHR_SPECS.KHR_implicit_shapes.status, "Release Candidate");
    assert.equal(indexMod.PINNED_KHR_SPECS.KHR_physics_rigid_bodies.status, "Draft");
    assert.equal(indexMod.PINNED_KHR_SPECS.OMI_vehicle_wheel.status, "OMI Draft");
    assert.equal(indexMod.PINNED_KHR_SPECS.OMI_vehicle_thruster.status, "OMI Draft");

    assert.equal(typeof indexMod.validateKhrGlb, "function");
    assert.equal(typeof indexMod.encodeRgba8ToPng, "function");
    assert.equal(typeof indexMod.bakeExplicitSiTransform, "function");
    assert.equal(typeof indexMod.validateSiScene, "function");
    assert.equal(typeof indexMod.inspectAndNormalizeSiAsset, "function");

    assert.equal(typeof gateMod.bakeExplicitSiTransform, "function");
    assert.equal(typeof gateMod.validateSiScene, "function");
    assert.equal(typeof gateMod.inspectAndNormalizeSiAsset, "function");

    // Verify encodeRgba8ToPng emits valid PNG signature and validateKhrGlb validates a GLB
    const png = indexMod.encodeRgba8ToPng(new Uint8Array([255, 0, 0, 255]), 1, 1);
    assert.deepEqual([...png.subarray(0, 8)], [0x89, 0x50, 0x4e, 0x47, 0x0d, 0x0a, 0x1a, 0x0a]);

    const rawGlb = indexMod.packJsonToGlb({ asset: { version: "2.0" }, nodes: [{ name: "Root" }] });
    const glbCheck = indexMod.validateKhrGlb(rawGlb);
    assert.equal(glbCheck.valid, true);

    // Verify bakeExplicitSiTransform + validateSiScene work in Node
    const box = new THREE.Mesh(new THREE.BoxGeometry(100, 100, 100), new THREE.MeshBasicMaterial());
    const baked = gateMod.bakeExplicitSiTransform(box, "cm", { groundAndCenter: true });
    assert.equal(baked.valid, true);
    assert.ok(Math.abs(baked.sizeM[0] - 1) < 1e-5);
    assert.equal(gateMod.validateSiScene(box).valid, true);
    box.geometry.dispose();
    (box.material as THREE.Material).dispose();
});

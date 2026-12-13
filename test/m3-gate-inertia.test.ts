import assert from "node:assert/strict";
import test from "node:test";
import * as THREE from "three";
import {
    KhrValidationError,
    computeShapeInertia,
    jacobiPrincipalInertia,
    resolveBodyMassFromColliders,
} from "../src/index.js";
import { computePolyhedralMassProperties } from "../src/core/inertia.js";

function relErr(actual: number, expected: number): number {
    return Math.abs(actual - expected) / Math.max(1e-12, Math.abs(expected));
}

function sortedVec3(v: readonly [number, number, number]): [number, number, number] {
    const s = [...v].sort((a, b) => a - b);
    return [s[0], s[1], s[2]];
}

function transformIndexedGeometry(
    vertices: Float32Array,
    indices: Uint32Array,
    matrix: THREE.Matrix4,
): { vertices: Float32Array; indices: Uint32Array } {
    const out = new Float32Array(vertices.length);
    const v = new THREE.Vector3();
    for (let i = 0; i < vertices.length; i += 3) {
        v.set(vertices[i], vertices[i + 1], vertices[i + 2]).applyMatrix4(matrix);
        out[i] = v.x;
        out[i + 1] = v.y;
        out[i + 2] = v.z;
    }
    return { vertices: out, indices: new Uint32Array(indices) };
}

function extractIndexedArrays(geo: THREE.BufferGeometry): { vertices: Float32Array; indices: Uint32Array | null } {
    const pos = geo.getAttribute("position");
    const vertices = new Float32Array(pos.count * 3);
    for (let i = 0; i < pos.count; i++) {
        vertices[i * 3] = pos.getX(i);
        vertices[i * 3 + 1] = pos.getY(i);
        vertices[i * 3 + 2] = pos.getZ(i);
    }
    const idx = geo.getIndex();
    const indices = idx ? new Uint32Array(idx.array as ArrayLike<number>) : null;
    return { vertices, indices };
}

function assertSo3AndTriangleInequality(inertia: readonly [number, number, number], qTuple: readonly [number, number, number, number]): void {
    const q = new THREE.Quaternion(qTuple[0], qTuple[1], qTuple[2], qTuple[3]);
    assert.ok(Math.abs(q.length() - 1) < 1e-6, `Expected unit quaternion, got |q|=${q.length()}`);
    const m = new THREE.Matrix4().makeRotationFromQuaternion(q).elements;
    const det =
        m[0] * (m[5] * m[10] - m[9] * m[6]) -
        m[4] * (m[1] * m[10] - m[9] * m[2]) +
        m[8] * (m[1] * m[6] - m[5] * m[2]);
    assert.ok(Math.abs(det - 1) < 1e-6, `Expected det(R) = +1, got ${det}`);
    assert.ok(inertia[0] > 0 && inertia[1] > 0 && inertia[2] > 0, `Principal moments must be > 0: ${inertia.join(", ")}`);
    const s = sortedVec3(inertia);
    assert.ok(s[0] + s[1] >= s[2] - 1e-7, `Triangle inequality violated: ${s[0]} + ${s[1]} < ${s[2]}`);
}

/** Builds a watertight closed hollow cylinder mesh (axis along Y) with N radial segments. */
function buildHollowTubeMesh(rInner: number, rOuter: number, height: number, segments: number): {
    vertices: Float32Array;
    indices: Uint32Array;
} {
    const halfH = 0.5 * height;
    const verts: number[] = [];
    const tris: number[] = [];

    // Ring layout per angle i in [0..segments-1]:
    // 0: outer bottom, 1: outer top, 2: inner top, 3: inner bottom
    for (let i = 0; i < segments; i++) {
        const theta = (2 * Math.PI * i) / segments;
        const c = Math.cos(theta);
        const s = Math.sin(theta);
        verts.push(rOuter * c, -halfH, rOuter * s);
        verts.push(rOuter * c, +halfH, rOuter * s);
        verts.push(rInner * c, +halfH, rInner * s);
        verts.push(rInner * c, -halfH, rInner * s);
    }

    const pushQuad = (a: number, b: number, c: number, d: number): void => {
        tris.push(a, b, c, a, c, d);
    };
    for (let i = 0; i < segments; i++) {
        const next = (i + 1) % segments;
        const b0 = i * 4;
        const b1 = next * 4;
        // Outer wall (outward normal)
        pushQuad(b0 + 0, b0 + 1, b1 + 1, b1 + 0);
        // Top annulus (+Y normal)
        pushQuad(b0 + 1, b0 + 2, b1 + 2, b1 + 1);
        // Inner wall (inward toward axis normal)
        pushQuad(b0 + 2, b0 + 3, b1 + 3, b1 + 2);
        // Bottom annulus (-Y normal)
        pushQuad(b0 + 3, b0 + 0, b1 + 0, b1 + 3);
    }
    return { vertices: new Float32Array(verts), indices: new Uint32Array(tris) };
}

/**
 * Builds a closed watertight revolved cylinder with explicit 0..2π seam vertices
 * (distinct vertex indices & UVs at phi=0 and phi=2π so welding must occur purely in 1e-5 position space).
 */
function buildRevolvedSeamCylinder(radius: number, height: number, segments: number): THREE.BufferGeometry {
    const halfH = 0.5 * height;
    const positions: number[] = [];
    const normals: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];

    // Side wall vertices: (segments + 1) columns along phi in [0, 2π], 2 rows (bottom, top)
    for (let i = 0; i <= segments; i++) {
        const u = i / segments;
        const phi = 2 * Math.PI * u;
        const c = Math.cos(phi);
        const s = Math.sin(phi);
        positions.push(radius * c, -halfH, radius * s);
        normals.push(c, 0, s);
        uvs.push(u, 0);

        positions.push(radius * c, +halfH, radius * s);
        normals.push(c, 0, s);
        uvs.push(u, 1);
    }
    for (let i = 0; i < segments; i++) {
        const b0 = i * 2;
        const t0 = b0 + 1;
        const b1 = (i + 1) * 2;
        const t1 = b1 + 1;
        // Outward CCW when viewed from outside (+X/+Z):
        // At phi=0 (c=1, s=0), phi increases toward +Z, so (b0, t0, t1) has (0,+H,0) x (0,0,+dPhi) = (+X,0,0) outward!
        indices.push(b0, t0, t1, b0, t1, b1);
    }

    // Top cap (+Y normal): center + ring (segments + 1 vertices to keep 0..2π UV seam)
    const topCenter = positions.length / 3;
    positions.push(0, +halfH, 0);
    normals.push(0, 1, 0);
    uvs.push(0.5, 0.5);
    const topRingStart = positions.length / 3;
    for (let i = 0; i <= segments; i++) {
        const u = i / segments;
        const phi = 2 * Math.PI * u;
        positions.push(radius * Math.cos(phi), +halfH, radius * Math.sin(phi));
        normals.push(0, 1, 0);
        uvs.push(u, 1);
    }
    for (let i = 0; i < segments; i++) {
        indices.push(topCenter, topRingStart + i + 1, topRingStart + i);
    }

    // Bottom cap (-Y normal)
    const botCenter = positions.length / 3;
    positions.push(0, -halfH, 0);
    normals.push(0, -1, 0);
    uvs.push(0.5, 0.5);
    const botRingStart = positions.length / 3;
    for (let i = 0; i <= segments; i++) {
        const u = i / segments;
        const phi = 2 * Math.PI * u;
        positions.push(radius * Math.cos(phi), -halfH, radius * Math.sin(phi));
        normals.push(0, -1, 0);
        uvs.push(u, 0);
    }
    for (let i = 0; i < segments; i++) {
        indices.push(botCenter, botRingStart + i, botRingStart + i + 1);
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute("normal", new THREE.Float32BufferAttribute(normals, 3));
    geo.setAttribute("uv", new THREE.Float32BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    return geo;
}

/**
 * Builds an exact watertight L-prism extruded along Z ∈ [-D/2, +D/2]
 * from 2D CCW polygon: (0,0)->(2,0)->(2,1)->(1,1)->(1,3)->(0,3).
 */
function buildLPrismMesh(depthZ: number): { vertices: Float32Array; indices: Uint32Array } {
    const hz = 0.5 * depthZ;
    const poly: Array<[number, number]> = [
        [0, 0],
        [2, 0],
        [2, 1],
        [1, 1],
        [1, 3],
        [0, 3],
    ];
    const verts: number[] = [];
    // 0..5 front (+hz), 6..11 back (-hz)
    for (const [x, y] of poly) verts.push(x, y, +hz);
    for (const [x, y] of poly) verts.push(x, y, -hz);

    // Front (+Z) triangulation: quad1 [0,1,2,3] + quad2 [0,3,4,5]
    const tris: number[] = [
        0, 1, 2,
        0, 2, 3,
        0, 3, 4,
        0, 4, 5,
        // Back (-Z) reversed winding
        6, 8, 7,
        6, 9, 8,
        6, 10, 9,
        6, 11, 10,
    ];
    // Side quads connecting front edge (i -> next) to back edge (6+i -> 6+next)
    for (let i = 0; i < poly.length; i++) {
        const next = (i + 1) % poly.length;
        tris.push(i, 6 + i, 6 + next, i, 6 + next, next);
    }
    return { vertices: new Float32Array(verts), indices: new Uint32Array(tris) };
}

test("polyhedral vs analytical volume, CoM, and principal inertia (<1e-5 rel err) on rotated off-center box + winding policy", () => {
    const W = 1.4, H = 0.85, D = 2.15;
    const mass = 18.5;
    const offset = new THREE.Vector3(3.2, -1.75, 2.4);
    const rot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.41, -0.63, 0.29));
    const mat = new THREE.Matrix4().compose(offset, rot, new THREE.Vector3(1, 1, 1));

    const boxGeo = new THREE.BoxGeometry(W, H, D);
    const { vertices: rawV, indices: rawI } = extractIndexedArrays(boxGeo);
    const { vertices, indices } = transformIndexedGeometry(rawV, rawI!, mat);
    boxGeo.dispose();

    const props = computePolyhedralMassProperties(vertices, indices, mass, {
        rejectInvertedWinding: true,
        label: "RotatedBox",
    });

    const expectedVol = W * H * D;
    const expectedInertia = sortedVec3([
        (mass / 12) * (H * H + D * D),
        (mass / 12) * (W * W + D * D),
        (mass / 12) * (W * W + H * H),
    ]);
    const actualInertia = sortedVec3(props.inertia);

    assert.equal(props.isClosed, true);
    assert.equal(props.isVolumetric, true);
    assert.equal(props.isInvertedWinding, false);
    assert.ok(relErr(props.volume, expectedVol) < 1e-5, `volume relErr=${relErr(props.volume, expectedVol)}`);
    assert.ok(new THREE.Vector3(...props.com).distanceTo(offset) < 1e-5, `CoM error too large: ${props.com}`);
    for (let k = 0; k < 3; k++) {
        assert.ok(
            relErr(actualInertia[k], expectedInertia[k]) < 1e-5,
            `inertia[${k}] relErr=${relErr(actualInertia[k], expectedInertia[k])}`,
        );
    }
    assertSo3AndTriangleInequality(props.inertia, props.inertiaFrame);

    // Invert triangle winding
    const flippedIdx = new Uint32Array(indices);
    for (let t = 0; t < flippedIdx.length; t += 3) {
        const tmp = flippedIdx[t + 1];
        flippedIdx[t + 1] = flippedIdx[t + 2];
        flippedIdx[t + 2] = tmp;
    }
    assert.throws(
        () => computePolyhedralMassProperties(vertices, flippedIdx, mass, { rejectInvertedWinding: true, label: "InvertedBox" }),
        (err: unknown) => err instanceof KhrValidationError && err.message.includes("InvertedBox"),
    );
    const acceptedInverted = computePolyhedralMassProperties(vertices, flippedIdx, mass, { rejectInvertedWinding: false });
    assert.equal(acceptedInverted.isInvertedWinding, true);
    assert.ok(relErr(acceptedInverted.volume, expectedVol) < 1e-5);
});

test("polyhedral vs analytical volume, CoM, and principal inertia (<1e-5 rel err) on hollow tube", () => {
    const rInner = 0.35;
    const rOuter = 0.65;
    const height = 1.5;
    const mass = 24.0;
    const offset = new THREE.Vector3(-2.1, 1.4, 0.85);
    const rot = new THREE.Quaternion().setFromEuler(new THREE.Euler(-0.33, 0.57, -0.48));
    const mat = new THREE.Matrix4().compose(offset, rot, new THREE.Vector3(1, 1, 1));

    const raw = buildHollowTubeMesh(rInner, rOuter, height, 2048);
    const { vertices, indices } = transformIndexedGeometry(raw.vertices, raw.indices, mat);
    const props = computePolyhedralMassProperties(vertices, indices, mass, {
        rejectInvertedWinding: true,
        label: "HollowTube",
    });

    const expectedVol = Math.PI * (rOuter * rOuter - rInner * rInner) * height;
    const iy = 0.5 * mass * (rOuter * rOuter + rInner * rInner);
    const ixz = mass * ((rOuter * rOuter + rInner * rInner) / 4 + (height * height) / 12);
    const expectedInertia = sortedVec3([ixz, iy, ixz]);
    const actualInertia = sortedVec3(props.inertia);

    assert.equal(props.isClosed, true);
    assert.equal(props.isVolumetric, true);
    assert.ok(relErr(props.volume, expectedVol) < 1e-5, `hollow tube volume relErr=${relErr(props.volume, expectedVol)}`);
    assert.ok(new THREE.Vector3(...props.com).distanceTo(offset) < 1e-5);
    for (let k = 0; k < 3; k++) {
        assert.ok(
            relErr(actualInertia[k], expectedInertia[k]) < 1e-5,
            `hollow tube inertia[${k}] relErr=${relErr(actualInertia[k], expectedInertia[k])}`,
        );
    }
    assertSo3AndTriangleInequality(props.inertia, props.inertiaFrame);
});

test("polyhedral vs analytical volume, CoM, and principal inertia (<1e-5 rel err) on rotated off-center L-prism", () => {
    const depthZ = 1.2;
    const mass = 30.0;
    const offset = new THREE.Vector3(1.5, -0.7, -2.2);
    const rot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.52, 0.27, -0.71));
    const mat = new THREE.Matrix4().compose(offset, rot, new THREE.Vector3(1, 1, 1));

    const raw = buildLPrismMesh(depthZ);
    const { vertices, indices } = transformIndexedGeometry(raw.vertices, raw.indices, mat);
    const props = computePolyhedralMassProperties(vertices, indices, mass, {
        rejectInvertedWinding: true,
        label: "LPrism",
    });

    // Analytical decomposition of L-prism into 2 boxes:
    // Block A: x in [0, 2], y in [0, 1], z in [-hz, hz] -> V_A = 2*depthZ, center (1, 0.5, 0)
    // Block B: x in [0, 1], y in [1, 3], z in [-hz, hz] -> V_B = 2*depthZ, center (0.5, 2.0, 0)
    // Total V = 4 * depthZ, m_A = m_B = mass / 2, local CoM = (0.75, 1.25, 0)
    const expectedVol = 4 * depthZ;
    const localCom = new THREE.Vector3(0.75, 1.25, 0);
    const expectedWorldCom = localCom.clone().applyMatrix4(mat);

    const mHalf = mass * 0.5;
    const blockProps = [
        { w: 2, h: 1, d: depthZ, c: new THREE.Vector3(1.0, 0.5, 0) },
        { w: 1, h: 2, d: depthZ, c: new THREE.Vector3(0.5, 2.0, 0) },
    ];
    let ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0;
    for (const blk of blockProps) {
        const dx = blk.c.x - localCom.x;
        const dy = blk.c.y - localCom.y;
        const dz = blk.c.z - localCom.z;
        ixx += (mHalf / 12) * (blk.h * blk.h + blk.d * blk.d) + mHalf * (dy * dy + dz * dz);
        iyy += (mHalf / 12) * (blk.w * blk.w + blk.d * blk.d) + mHalf * (dx * dx + dz * dz);
        izz += (mHalf / 12) * (blk.w * blk.w + blk.h * blk.h) + mHalf * (dx * dx + dy * dy);
        ixy += -mHalf * dx * dy;
        ixz += -mHalf * dx * dz;
        iyz += -mHalf * dy * dz;
    }
    const analytical = jacobiPrincipalInertia(ixx, iyy, izz, ixy, ixz, iyz);
    const expectedInertia = sortedVec3(analytical.inertia);
    const actualInertia = sortedVec3(props.inertia);

    assert.equal(props.isClosed, true);
    assert.equal(props.isVolumetric, true);
    assert.ok(relErr(props.volume, expectedVol) < 1e-5, `L-prism volume relErr=${relErr(props.volume, expectedVol)}`);
    assert.ok(new THREE.Vector3(...props.com).distanceTo(expectedWorldCom) < 1e-5);
    for (let k = 0; k < 3; k++) {
        assert.ok(
            relErr(actualInertia[k], expectedInertia[k]) < 1e-5,
            `L-prism inertia[${k}] relErr=${relErr(actualInertia[k], expectedInertia[k])}`,
        );
    }
    assertSo3AndTriangleInequality(props.inertia, props.inertiaFrame);
});

test("revolved cylinder (0..2π seam) welds 1e-5 grid cleanly without mutating UV/normal seams and matches analytical (<1e-5)", () => {
    const radius = 0.55;
    const height = 1.8;
    const mass = 12.0;
    const cylGeo = buildRevolvedSeamCylinder(radius, height, 2048);

    const uvBefore = new Float32Array(cylGeo.getAttribute("uv").array as Float32Array);
    const nrmBefore = new Float32Array(cylGeo.getAttribute("normal").array as Float32Array);

    const offset = new THREE.Vector3(-0.9, 2.3, -1.1);
    const rot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.29, -0.44, 0.53));
    const mat = new THREE.Matrix4().compose(offset, rot, new THREE.Vector3(1, 1, 1));
    const { vertices: rawV, indices: rawI } = extractIndexedArrays(cylGeo);
    const { vertices, indices } = transformIndexedGeometry(rawV, rawI!, mat);

    const props = computePolyhedralMassProperties(vertices, indices, mass, {
        rejectInvertedWinding: true,
        label: "RevolvedSeamCylinder",
    });

    // Verify original UVs and normals on BufferGeometry were never mutated
    assert.deepEqual(cylGeo.getAttribute("uv").array, uvBefore);
    assert.deepEqual(cylGeo.getAttribute("normal").array, nrmBefore);
    cylGeo.dispose();

    const expectedVol = Math.PI * radius * radius * height;
    const iy = 0.5 * mass * radius * radius;
    const ixz = (mass / 12) * (3 * radius * radius + height * height);
    const expectedInertia = sortedVec3([ixz, iy, ixz]);
    const actualInertia = sortedVec3(props.inertia);

    assert.equal(props.isClosed, true, "0..2π seam cylinder must be recognized as watertight closed mesh");
    assert.equal(props.isVolumetric, true);
    assert.ok(relErr(props.volume, expectedVol) < 1e-5, `volume relErr=${relErr(props.volume, expectedVol)}`);
    assert.ok(new THREE.Vector3(...props.com).distanceTo(offset) < 1e-5);
    for (let k = 0; k < 3; k++) {
        assert.ok(
            relErr(actualInertia[k], expectedInertia[k]) < 1e-5,
            `inertia[${k}] relErr=${relErr(actualInertia[k], expectedInertia[k])}`,
        );
    }
    assertSo3AndTriangleInequality(props.inertia, props.inertiaFrame);
});

test("analytical capsule inertia matches exact cylinder + 2 shifted hemispheres (distinct from box/cylinder)", () => {
    const r = 0.4;
    const h = 1.6;
    const mass = 14.0;
    const cap = computeShapeInertia({ type: "capsule", height: h, radiusTop: r, radiusBottom: r }, mass);

    const cylVol = Math.PI * r * r * h;
    const sphVol = (4 / 3) * Math.PI * r * r * r;
    const fc = cylVol / (cylVol + sphVol);
    const fh = 1 - fc;
    const expectedIy = mass * (0.5 * fc * r * r + 0.4 * fh * r * r);
    const expectedIx = mass * (fc * ((h * h) / 12 + 0.25 * r * r) + fh * (0.4 * r * r + 0.25 * h * h + 0.375 * h * r));

    assert.ok(relErr(cap[0], expectedIx) < 1e-12);
    assert.ok(relErr(cap[1], expectedIy) < 1e-12);
    assert.ok(relErr(cap[2], expectedIx) < 1e-12);

    const boundingBoxInertia = computeShapeInertia({ type: "box", size: [2 * r, h + 2 * r, 2 * r] }, mass);
    const totalHeightCylInertia = computeShapeInertia({ type: "cylinder", height: h + 2 * r, radiusTop: r, radiusBottom: r }, mass);
    const shaftCylInertia = computeShapeInertia({ type: "cylinder", height: h, radiusTop: r, radiusBottom: r }, mass);

    assert.ok(relErr(cap[0], boundingBoxInertia[0]) > 0.05, "Capsule must not approximate bounding box");
    assert.ok(relErr(cap[0], totalHeightCylInertia[0]) > 0.05, "Capsule must not equal full-height cylinder");
    assert.ok(relErr(cap[0], shaftCylInertia[0]) > 0.05, "Capsule must not equal shaft-only cylinder");
});

test("plane inertia rules: finite thin-plate vs infinite plane rejection", () => {
    const finite = computeShapeInertia({ type: "plane", sizeX: 4, sizeZ: 3, doubleSided: false }, 12);
    assert.ok(Math.abs(finite[0] - 9) < 1e-12);
    assert.ok(Math.abs(finite[1] - 25) < 1e-12);
    assert.ok(Math.abs(finite[2] - 16) < 1e-12);

    assert.throws(
        () => computeShapeInertia({ type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false }, 12),
        KhrValidationError,
    );

    assert.throws(
        () =>
            resolveBodyMassFromColliders(
                [
                    {
                        shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false },
                        localPosition: [0, 0, 0],
                        localQuaternion: [0, 0, 0, 1],
                    },
                ],
                10,
                null,
                null,
                "InfiniteFloorDyn",
            ),
        (err: unknown) => err instanceof KhrValidationError && err.message.includes("InfiniteFloorDyn"),
    );

    assert.throws(
        () => jacobiPrincipalInertia(1, 1, 10, 0, 0, 0),
        KhrValidationError,
    );
});

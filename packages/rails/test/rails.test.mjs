import test from "node:test";
import assert from "node:assert/strict";
import { splineFromPoints } from "@khr3/spline";
import { railMesh, railTrack } from "@khr3/rails";
import { exportKhrGlb, createKhrLoaderPlugin, extractColliderBuffers } from "@khr3/core";
import * as THREE from "three";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";

const bend = [[0, 0, 0], [8, 1, 20], [-8, 4, 55], [0, 5, 80]];
const loop = [[0, 1, 10], [9, 12, 30], [28, 8, 25], [30, 10, 0], [12, 3, -11], [0, 1, 10]];
const delta = (a, b) => a.map((v, i) => v - b[i]);
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
const near = (a, b, tol = 1e-10) => assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}`);

test("cant rotates about the grade, gauge stays normal to travel, rails keep their sides through an S", () => {
  const path = splineFromPoints(bend);
  const gauge = 1.067, cant = s => 0.12 * Math.sin(2 * Math.PI * s / path.length);
  const track = railTrack(path, { gauge, cant });
  const { positions } = railMesh(track, { width: 0.08 });
  track.samples.forEach(({ s, edges }, i) => {
    const f = path.at(s);
    const span = delta(edges[1], edges[0]);
    near(dot(span, f.left), gauge * Math.cos(cant(s)));
    near(dot(span, f.up), gauge * Math.sin(cant(s)));
    near(dot(span, f.tangent), 0);
    assert.ok(span[0] > 0);
    // Inner top vertices in the actual Float32 buffers, including both terminals.
    for (const side of [0, 1]) {
      const v = (i + side * track.samples.length) * 12 + (side ? 0 : 9);
      near(Math.hypot(...delta(edges[side], positions.subarray(v, v + 3))), 0, 5e-6);
    }
  });
});

test("indexed rails have outward winding, caps on open ends and a welded loop seam", () => {
  for (const points of [[[0,0,0], [0,0,10]], loop]) {
    const path = splineFromPoints(points);
    const { positions, indices } = railMesh(railTrack(path), { width: 0.1, height: 0.2 });
    const edges = new Map();
    let volume = 0;
    const point = i => new THREE.Vector3().fromArray(positions, i * 3);
    for (let i = 0; i < indices.length; i += 3) {
      const [a,b,c] = indices.subarray(i, i + 3);
      volume += point(a).dot(point(b).cross(point(c))) / 6;
      for (const [u,v] of [[a,b], [b,c], [c,a]]) {
        const key = u + ":" + v;
        assert.ok(!edges.has(key));
        edges.set(key, v + ":" + u);
      }
    }
    for (const reverse of edges.values()) assert.ok(edges.has(reverse));
    if (path.closed) assert.equal(positions.length, (path.samples.length - 1) * 24);
    else near(volume, 2 * 10 * 0.1 * 0.2, 1e-6);
  }
});

test("reject invalid dimensions, mismatched cant at the seam and a folded inner rail", () => {
  const path = splineFromPoints(loop);
  for (const gauge of [-1, Infinity, 0]) assert.throws(() => railTrack(path, { gauge }), RangeError);
  assert.throws(() => railTrack(path, { cant: NaN }), RangeError);
  assert.throws(() => railTrack(path, { cant: s => s / path.length }), /seam/);
  assert.throws(() => railMesh(railTrack(path), { width: 0 }), RangeError);
  assert.throws(() => railMesh(railTrack(path, { gauge: 100 })), /Folded/);
});

test("resolve rolls before sweeping and reject zero-width Float32 rails", () => {
  const path = splineFromPoints(loop);
  railMesh(railTrack(path, { cant: s => 2 * Math.PI * s / path.length }));
  const straight = splineFromPoints([[0, 0, 0], [0, 0, 1]]);
  assert.throws(() => railMesh(railTrack(straight, { cant: s => Math.PI * s })), /Undersampled/);
  const remote = splineFromPoints([[1e7, 0, 0], [1e7, 0, 10]]);
  assert.throws(() => railMesh(railTrack(remote)), /Float32/);
});

test("a KHR physics GLB round-trips into Rapier with two running surfaces and open space between", async () => {
  await RAPIER.init();
  for (const points of [bend, loop]) {
    const track = railTrack(splineFromPoints(points, { step: 0.3 }), { cant: 0.09 });
    const { positions, indices } = railMesh(track);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    geometry.setIndex(new THREE.BufferAttribute(indices, 1));
    const scene = new THREE.Scene();
    const mesh = new THREE.Mesh(geometry);
    scene.add(mesh);
    const bytes = await exportKhrGlb(scene, [{ node: mesh, collider: { meshNode: mesh, convexHull: false } }]);
    const loader = new GLTFLoader().register(createKhrLoaderPlugin());
    const asset = (await loader.parseAsync(bytes, "")).userData.khr;
    const buffer = extractColliderBuffers(asset.bodies[0].colliders[0], asset);
    assert.deepEqual(buffer.points, positions);
    assert.deepEqual(buffer.indices, indices);

    const world = new RAPIER.World({ x: 0, y: -9.81, z: 0 });
    try {
      world.createCollider(RAPIER.ColliderDesc.trimesh(buffer.points, buffer.indices));
      world.step();
      for (let i = 1; i < track.samples.length; i++) {
        const f = track.at((track.samples[i - 1].s + track.samples[i].s) / 2);
        const up = new THREE.Vector3(...f.up);
        function cast(x) {
          const origin = new THREE.Vector3(...f.pos).addScaledVector(new THREE.Vector3(...f.left), x).add(up);
          return world.castRay(new RAPIER.Ray(origin, up.clone().negate()), 1.5, true);
        }
        assert.equal(cast(0), null);
        for (const side of [-1, 1]) near(cast(side * (track.gauge / 2 + 0.035))?.timeOfImpact, 1, 0.005);
      }
    } finally {
      world.free();
    }
  }
});

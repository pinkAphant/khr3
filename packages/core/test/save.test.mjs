// A loaded asset saves back with its physics: same bodies, colliders, joints and userData.
import assert from "node:assert/strict";
import fs from "node:fs";
import test from "node:test";
import { fileURLToPath } from "node:url";
import { exportKhrAsset, loadKhrGlb } from "../dist/index.js";
import { parseGlbJson } from "../dist/glb.js";

const fixtures = new URL("./fixtures/", import.meta.url);
const round = (v) => JSON.parse(JSON.stringify(v, (_, x) => (typeof x === "number" ? Math.round(x * 1e4) / 1e4 + 0 : x)));

/** Everything physics sees, with indices replaced by what they point at. */
function describe(asset) {
  const pose = (o) => [o.position.toArray(), o.quaternion.toArray()];
  const body = (b) => ({ motion: b.motion ?? null, at: [b.position.toArray(), b.rotation.toArray()] });
  const geometry = ({ shape, mesh, node, ...rest }) => ({
    ...rest,
    shape: shape === undefined ? undefined : asset.shapes[shape],
    triangles: mesh === undefined && node === undefined ? undefined : "mesh",
  });
  const colliders = asset.bodies.flatMap((b) => b.colliders.map((c) => {
    const { geometry: g, physicsMaterial, collisionFilter } = c.data;
    return {
      name: c.name, sensor: c.sensor, body: body(b), at: pose(c), scale: c.scale.toArray(), geometry: geometry(g),
      material: asset.physics.physicsMaterials?.[physicsMaterial], filter: asset.physics.collisionFilters?.[collisionFilter],
    };
  }));
  const joints = asset.joints.map((j) => ({
    first: body(j.first), second: body(j.second), a: pose(j.a), b: pose(j.b),
    limits: j.limits, drives: j.drives, contacts: j.contacts,
  }));
  const data = [];
  for (const root of [asset.scene, ...asset.bodies.filter((b) => b.motion).map((b) => b.object)]) {
    root.traverse((o) => Object.keys(o.userData).length && data.push(JSON.stringify(o.userData)));
  }
  const sorted = (list) => round(list).map((x) => JSON.stringify(x)).sort();
  return { bodies: sorted(asset.bodies.filter((b) => b.motion).map(body)), colliders: sorted(colliders), joints: sorted(joints), userData: data.sort() };
}

for (const file of fs.readdirSync(fixtures).filter((name) => name.endsWith(".glb"))) {
  test(`save: ${file} comes back with the same physics and userData`, async () => {
    const source = fs.readFileSync(fileURLToPath(new URL(file, fixtures)));
    const first = await loadKhrGlb(source);
    const saved = await exportKhrAsset(first);
    assert.deepEqual(describe(await loadKhrGlb(saved)), describe(first));
    assert.equal(parseGlbJson(saved).nodes.length, parseGlbJson(source).nodes.length, "no node added or lost");
  });
}

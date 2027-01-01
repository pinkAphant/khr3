// Example: glTF `extras` arrive as Three.js `object.userData` and survive a save and reload unchanged.
import assert from "node:assert/strict";
import test from "node:test";
import { exportKhrGlb, loadKhrGlb } from "../dist/index.js";
import { BoxGeometry, Group, Mesh, MeshStandardMaterial, Scene } from "three";

// Nested values of every JSON type. khr3 reads none of them.
const extras = (level) => ({ level, n: 1.5, yes: false, nothing: null, list: [1, ["two"]], deep: { er: { est: level } } });

const LEVELS = ["scene", "fixed", "body", "mesh", "geometry", "material"];

function find(asset) {
  const named = (name) => asset.scene.getObjectByName(name) ?? asset.bodies.map((b) => b.object).find((o) => o.name === name);
  const mesh = named("body").getObjectByName("mesh");
  return { scene: asset.scene, fixed: named("fixed"), body: named("body"), mesh, geometry: mesh.geometry, material: mesh.material };
}

test("userData survives loading, and saving and loading again", async () => {
  const scene = new Scene(), fixed = new Group(), body = new Group();
  const mesh = new Mesh(new BoxGeometry(), new MeshStandardMaterial());
  fixed.name = "fixed";
  body.name = "body";
  mesh.name = "mesh";
  scene.add(fixed, body.add(mesh));
  [scene, fixed, body, mesh, mesh.geometry, mesh.material].forEach((thing, i) => (thing.userData = extras(LEVELS[i])));

  let asset = await loadKhrGlb(await exportKhrGlb(scene, [{ node: body, motion: { mass: 1 } }]));
  for (const pass of ["loaded", "saved and reloaded"]) {
    const found = find(asset);
    for (const level of LEVELS) {
      // GLTFLoader adds the authored name to userData. Nothing else may change.
      const { name, ...kept } = found[level].userData;
      assert.deepEqual(kept, extras(level), `${level}, ${pass}`);
    }
    const out = asset.scene.clone(true);
    out.add(find(asset).body.clone());
    asset = await loadKhrGlb(await exportKhrGlb(out, [{ node: out.getObjectByName("body"), motion: asset.bodies.find((b) => b.motion).motion }]));
  }
});

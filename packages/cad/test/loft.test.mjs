import test from "node:test";
import assert from "node:assert/strict";
import { Box3, Vector3 } from "three";
import { analyzeGeometry, compileCadDocument } from "@khr3/cad";
import { buildLoftedSolid } from "@khr3/cad/mesh";

const ring = z => [[0, 0, z], ["width", 0, z], ["width", 500, z], [0, 500, z]];
function document(colliderMode) {
  return {
    name: "Loft", units: "mm",
    params: [{ id: "width", label: "Width", unit: "cm", default: 80, min: 10, max: 200, step: 1 }],
    bodies: [{ id: "Hull", motion: {}, solids: [{
      kind: "loft", name: "Keel", rings: [ring(0), ring("width * 2")], density: 250, colliderMode,
    }] }],
  };
}

for (const mode of ["convexHull", "trimesh"]) {
  test("loft uses the same SI sections for visual, mass and " + mode, async () => {
    const doc = document(mode);
    const c = compileCadDocument(doc, { width: 125 });
    const visual = c.scene.getObjectByName("Keel");
    const info = analyzeGeometry(visual.geometry);
    assert.ok(Math.abs(info.signedVolume - 1.5625) < 1e-12);
    assert.deepEqual(info.boundaryEdgeKeys, []);
    assert.deepEqual(info.nonManifoldEdgeKeys, []);
    assert.equal(info.inconsistentOrientationEdgeCount, 0);
    assert.equal(c.specs[0].motion.mass, 390.625);
    const collider = c.specs.find(s => s.collider).collider;
    assert.equal(collider.convexHull, mode === "convexHull");
    for (const o of [visual, collider.meshNode]) {
      assert.deepEqual(new Box3().setFromObject(o).getSize(new Vector3()).toArray(), [1.25, 0.5, 2.5]);
      assert.deepEqual(o.scale.toArray(), [1, 1, 1]);
    }
    const bytes = await c.toGlb();
    const json = JSON.parse(Buffer.from(bytes, 20, new DataView(bytes).getUint32(12, true)).toString());
    assert.deepEqual(json.scenes[0].extras.khrCad.document, doc);
  });
}
test("rejects malformed sections and missing references", () => {
  assert.throws(() => buildLoftedSolid([]), /two cross-section/);
  assert.throws(() => buildLoftedSolid([ring(0), ring(1).slice(1)]), /vertex count/);
  const doc = document("trimesh");
  doc.bodies[0].solids[0].rings[0][0][0] = "missing";
  assert.throws(() => compileCadDocument(doc), /missing/);
});

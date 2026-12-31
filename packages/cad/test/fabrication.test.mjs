import test from "node:test";
import assert from "node:assert/strict";
import { Group, BoxGeometry, Mesh, Plane, Vector3 } from "three";
import { taggedPanel, panelCells, primitiveCollider, implicitCollider } from "@khr3/cad";
import { clipGeometryBelowPlane, countBufferGeometryTriangles, measureJointBounds } from "@khr3/cad/fabrication";
import { sanitizeGeometryForFlatGlbExport } from "@khr3/cad/finish";

test("tagged panel seam coordinates, millimetre snapping and grouped prism cells", () => {
  const surface = { positions: [[0,0,0],[1,0,0],[1,1,0],[0,1,0]],
    offsets: Array(4).fill([0,0,-1]), triangles: [[0,1,2],[0,2,3]], faceTags: ["door","door"] };
  assert.equal(taggedPanel(surface, "hood", 0.02), null);
  const panel = taggedPanel(surface, "door", 0.0201);
  const cells = panelCells(panel, [0.5,0,0], () => "leaf");
  assert.equal(cells.length, 1);
  assert.equal(cells[0].name, "leaf");
  assert.equal(cells[0].vertices.length, 24);
  assert.equal(cells[0].vertices[5], Math.fround(-0.02));
  const collider = implicitCollider({ shape: { type: "convexHull", vertices: cells[0].vertices }, collisionGroups: 123 });
  assert.equal(collider.shape.type, "box");
  assert.equal(collider.collisionGroups, 123);
});

test("native geometry, joint bounds, clipping and export all use the same frame", () => {
  const root = new Group();
  const mesh = new Mesh(new BoxGeometry(2, 4, 6));
  mesh.position.set(1,2,3);
  mesh.name = "door";
  root.add(mesh);
  assert.deepEqual(primitiveCollider(mesh, root).localPosition, [1,2,3]);
  assert.deepEqual(measureJointBounds(root, ["door"]).get("door").size, [2,4,6]);
  const out = clipGeometryBelowPlane(mesh.geometry, new Plane(new Vector3(0,1,0), 0));
  out.computeBoundingBox();
  assert.equal(out.boundingBox.max.y - out.boundingBox.min.y, 2);
  assert.ok(countBufferGeometryTriangles(sanitizeGeometryForFlatGlbExport(out)) > 0);
  mesh.geometry.translate(1,0,0);
  assert.equal(primitiveCollider(mesh, root), undefined);
});

import test from "node:test";
import assert from "node:assert/strict";
import { Group, Mesh, PlaneGeometry, BoxGeometry } from "three";
import { resolveCadMeasurements, resolveCadParams } from "@khr3/cad";
import {
  computeSignedGeometryVolume, integrateObjectMassProperties,
  roundHullMassProperties, boxMassProperties,
} from "@khr3/cad/mass";

test("resolve forward references, mixed units and dimensional overrides", () => {
  assert.throws(() => resolveCadMeasurements({ sides: { unit: "count", input: { unit: "ratio", value: 8 } } }), /Incompatible/);
  const fields = {
    width: { unit: "mm", input: "radius / 2" },
    radius: { unit: "cm", input: "diameter / 2" },
    diameter: { unit: "m", input: { unit: "mm", value: 800 } },
  };
  assert.deepEqual(resolveCadMeasurements(fields), { diameter: 0.8, radius: 40, width: 200 });
  const doc = { name: "Wheel", units: "ft", bodies: [], params: Object.entries(fields).map(([id, f]) =>
    ({ id, label: id, unit: f.unit, min: 0, max: 1000, default: 1 })) };
  assert.deepEqual(resolveCadParams(doc, { width: "radius/2", radius: "diameter/2" }),
    { width: 250, radius: 50, diameter: 1 });
  assert.throws(() => resolveCadParams(doc, { width: "radius", radius: "width" }), /Circular/);
  assert.throws(() => resolveCadParams(doc, { width: "radius * diameter" }), /Incompatible/);
  assert.throws(() => resolveCadParams(doc, { width: "missing" }), /Unknown/);
});

test("integrates closed solids and thin shells in the assembly frame", () => {
  const root = new Group();
  root.position.set(11, 2, -3);
  const box = new Mesh(new BoxGeometry(2, 1, 3));
  const sheet = new Mesh(new PlaneGeometry(2, 3));
  sheet.position.x = 2;
  root.add(box, sheet);
  assert.equal(computeSignedGeometryVolume(box.geometry), 6);
  assert.equal(computeSignedGeometryVolume(sheet.geometry), 0);
  const m = integrateObjectMassProperties(root, root, { shellThicknessM: 0.25, densityKgPerM3: 10 });
  assert.equal(m.massKg, 75);
  assert.equal(m.closedMeshCount, 1);
  assert.equal(m.openMeshCount, 1);
  assert.ok(Math.abs(m.center[0] - 0.4) < 1e-12);
  sheet.visible = false;
  assert.equal(integrateObjectMassProperties(root, root).massKg, 6);
  assert.deepEqual(boxMassProperties([2, 1, 3], 10), { mass: 60, inertiaDiagonal: [50, 65, 25] });
});

test("unit-density moments match a cylinder and a sphere enclosed by a tapered capsule", () => {
  const c = roundHullMassProperties({ type: "cylinder", height: 2, radiusBottom: 1, radiusTop: 1 });
  assert.equal(c.volume, 2 * Math.PI);
  assert.ok(Math.abs(c.ixx - c.volume * 7 / 12) < 1e-12);
  assert.equal(c.iyy, Math.PI);
  const cap = roundHullMassProperties({ type: "capsule", height: 1, radiusBottom: 2, radiusTop: 1 });
  assert.equal(cap.centerY, -0.5);
  assert.equal(cap.volume, 32 * Math.PI / 3);
  assert.equal(cap.ixx, cap.iyy);
});

test("display units cannot introduce binary drift into derived station locations", () => {
  function resolve(value, unit) {
    return resolveCadMeasurements({
      length: { unit: "m", input: { value, unit } },
      nose: { unit: "m", input: "length * 0.37" },
      rib: { unit: "mm", input: "nose / 3" },
    });
  }
  const mm = 7140 * 1.08;
  assert.deepEqual(resolve(mm, "mm"), resolve(mm / 10, "cm"));
  assert.deepEqual(resolve(mm, "mm"), resolve(7.7112, "m"));
  assert.equal(resolve(1e-20, "cm").length, 1e-22);
});

test("ambiguous explicit measurements are rejected", () => {
  for (const other of [{ expr: "1" }, { param: "a" }]) {
    assert.throws(() => resolveCadMeasurements({ x: {unit:"m", input:{value:1, unit:"mm", ...other}} }), /Invalid CAD expression/);
  }
});

import { measureStock } from "@khr3/cad/mass";
test("visible multi-material stock is measured in the assembly frame", () => {
  const root = new Group();
  root.position.x = 12;
  root.rotation.z = 1;
  const left = new Mesh(new BoxGeometry(1,1,1)), right = new Mesh(new BoxGeometry(2,1,1));
  right.position.x = 1.5;
  const hidden = new Mesh(new BoxGeometry(8,8,8));
  hidden.visible = false;
  root.add(left, right, hidden);
  const result = measureStock(root, mesh => mesh === left ? 500 : 1000);
  assert.ok(Math.abs(result.massKg - 2500) < 1e-9);
  assert.ok(Math.abs(result.bounds.max.x - 2.5) < 1e-9);
  assert.equal(result.meshVolumes.length, 2);
  assert.throws(() => measureStock(root, () => -1), /density/);
});

test("rounded tapered cylinder authoring preserves both caps through GLB and in-memory compilation", async () => {
  const { compileCadDocument } = await import("@khr3/cad");
  const { insetCylinder, loadKhrGlb } = await import("@khr3/core");
  for (const [bottom, top] of [[1, 0.3], [0.3, 1], [1000, 0.01]]) {
    const height = 1, border = 0.05;
    const [half, lo, hi, r] = insetCylinder(height, bottom, top, border);
    assert.equal(half + r, height / 2);
    const slope = (top - bottom) / height;
    // Both inset endpoints must have signed distance -r from the original side.
    for (const [y, radius] of [[-half, lo], [half, hi]]) {
      assert.ok(radius > 0);
      assert.ok(Math.abs((radius - bottom - slope * (y + height / 2)) / Math.hypot(1, slope) + r) < 1e-12);
    }
    const solid = { kind: "cylinder", height, radiusBottom: bottom, radiusTop: top, borderRadius: border };
    const cad = compileCadDocument({ name: "cup", bodies: [{ id: "a", solids: [solid] }] });
    const loaded = await loadKhrGlb(await cad.toGlb());
    assert.deepEqual(loaded.shapes, cad.compile().shapes);
    assert.equal(loaded.shapes[0].extras.khr3.borderRadius, border);
    assert.deepEqual(loaded.shapes[0].cylinder, { height, radiusBottom: bottom, radiusTop: top });
  }
  assert.equal(insetCylinder(1, 0.1, 0.01, 0.05), null);
});

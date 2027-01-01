import test from "node:test";
import assert from "node:assert/strict";
import { compileCadDocument, evalCadMeasurement } from "@khr3/cad";
import { compileDeclarative, parseDeclarativeSchema } from "@khr3/cad/declarative";
import { parseGlbJson } from "@khr3/core/glb";

const schema = `
name: pallet
units: mm
aliases: { size: length }
params:
  width: [40, 10, 200, 1, cm]
  length: [800, 100, 4000, 10, mm]
archetypes:
  base:
    bodies:
      - id: Board
        motion: dynamic
        density: 400
        solids:
          - { name: Deck, box: [width, 100, length] }
  shelf:
    extends: base
    extras: { role: shelf }
`;

test("mixed unit aliases, inheritance and editable derived parameters survive GLB", async () => {
  const { compiled, document } = compileDeclarative(schema, `
archetype: shelf
size: {value: 1, unit: m}
width: "length / 2"
`);
  assert.equal(compiled.siValues.width, 0.5);
  assert.equal(compiled.values.width, 50);
  assert.equal(document.params[1].displayUnit, "m");
  assert.equal(document.extras.role, "shelf");
  const edited = compileCadDocument(document, {length: {value: 120, unit: "cm"}});
  assert.equal(edited.siValues.width, 0.6);
  const raw = parseGlbJson(await edited.toGlb());
  const data = raw.scenes[raw.scene].extras.khrCad;
  assert.equal(data.document.params[0].expression, "length / 2");
  assert.deepEqual(compileCadDocument(data.document, data.overrides).siValues, edited.siValues);
  assert.equal(compileCadDocument(data.document, {width: 80}).siValues.width, 0.8);
});

test("invalid dimensional dependencies and template cycles are rejected", () => {
  for (const [recipe, pattern] of [
    [{width: "missing * 2"}, /Unknown CAD parameter/],
    [{width: "length", length: "width"}, /Circular/],
    [{width: {value: 3, unit: "kg"}}, /Incompatible/],
  ]) assert.throws(() => compileDeclarative(schema, recipe), pattern);
  const doc = parseDeclarativeSchema(schema);
  doc.archetypes.base.extends = "shelf";
  assert.throws(() => compileDeclarative(doc), /cycl|circul/i);
});

test("presentation units never change canonical GLB bytes", async () => {
  const native = compileDeclarative(schema, {length: 1000});
  const explicit = compileDeclarative(schema, {length: {value: 1, unit: "m"}});
  assert.equal(explicit.document.params[1].displayUnit, "m");
  assert.deepEqual(await explicit.compiled.toGlb(), await native.compiled.toGlb());
  assert.equal(explicit.document.params[1].displayUnit, "m");
  const edited = input => compileCadDocument(native.document, {length: input}).toGlb();
  assert.deepEqual(await edited(1250), await edited({value: 125, unit: "cm"}));
});

test("only explicit metadata bindings evaluate, including schema constants", () => {
  const source = parseDeclarativeSchema(schema);
  source.constants = { divisor: 2 };
  source.extras = { tags: ["$width", null, { $cad: "width / divisor", unit: "m" }] };
  const {document, compiled} = compileDeclarative(source, {archetype:"base"});
  assert.deepEqual(compiled.scene.userData.tags, ["$width", null, 0.2]);
  assert.deepEqual(compileCadDocument(document, {width:60}).scene.userData.tags, ["$width", null, 0.3]);
});

test("a YAML document is read whole or refused", () => {
  for (const [text, pattern] of [
    ["name: a\n  oops: 1\nunits: mm", /oops: 1/],
    ["name: |\n  two\n  lines\nunits: mm", /two/],
    ["name: a\nname: b", /Duplicate/],
    ["bodies:\n  - id: A\n    id: B", /Duplicate/],
  ]) assert.throws(() => parseDeclarativeSchema(text), pattern, text);
});

test("rounding works in the units the author writes", () => {
  const doc = { name: "d", units: "mm", params: [{ id: "w", label: "w", unit: "mm", default: 37.4, min: 1, max: 100 }], bodies: [] };
  for (const [expr, want] of [["round(w)", 37], ["floor(w)", 37], ["ceil(w)", 38], ["round(w) + 1", 38]]) {
    assert.ok(Math.abs(evalCadMeasurement(doc, expr, "mm") - want / 1000) < 1e-12, expr);
  }
  assert.ok(Math.abs(evalCadMeasurement(doc, "round(w)", "m") - 0.037) < 1e-12, "a length in a mm document rounds to whole mm");
});

test("rotations in degrees are unit quaternions to double precision", () => {
  const { document } = compileDeclarative({ name: "q", bodies: [{ id: "A", deg: [10, 20, 30], solids: [{ kind: "box", size: [1, 1, 1] }] }] });
  assert.ok(Math.abs(Math.hypot(...document.bodies[0].quat) - 1) < 1e-15);
});

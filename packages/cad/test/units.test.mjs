import test from "node:test";
import assert from "node:assert/strict";
import { createElement } from "react";
import { Box3, Vector3 } from "three";
import { compileCadDocument, dragCadParam } from "../dist/index.js";
import { KhrCad } from "../../r3f/dist/index.js";
import { mount, parseKhrGlb, physics, Stepper } from "../../r3f/test/helpers/r3f.mjs";

const param = (id, unit, value) => ({ id, label: id, unit, default: value, min: 0, max: 1e6, step: 1 });
function rig(mixed) {
  const u = mixed ? 1000 : 1;
  return {
    name: "Rig",
    units: mixed ? "mm" : "m",
    params: [
      {
        ...param("width", mixed ? "cm" : "m", mixed ? 80 : 0.8),
        step: mixed ? 1 : 0.01,
        handle: { frame: "Slide", position: ["width / 2", 0, 0], tangent: [mixed ? 5 : 0.5, 0, 0] },
      },
      param("wall", "m", 0.125),
      param("weight", mixed ? "g" : "kg", mixed ? 2000 : 2),
      param("turn", mixed ? "deg" : "rad", mixed ? 90 : Math.PI / 2),
      param("seconds", "s", 2),
    ],
    bodies: [
      { id: "Base", solids: [{ kind: "box", size: [u, u, u], at: [0, -2 * u, 0] }] },
      {
        id: "Slide",
        at: [0, u, 0],
        motion: {
          mass: "$weight",
          centerOfMass: [0, u / 8, 0],
          inertiaDiagonal: [u * u, 2 * u * u, "weight * width ** 2"],
          linearVelocity: ["width / seconds", 0, 0],
          angularVelocity: [0, "turn / seconds", 0],
        },
        solids: [
          { kind: "box", name: "Block", size: ["width * sin(turn)", { param: "wall", Add: u / 8 }, "sqrt(wall ** 2)"] },
        ],
        sockets: [{ id: "Grip", at: ["width - wall + " + u / 8, 0, 0] }],
        joint: {
          parent: "Base",
          kind: "prismatic",
          anchor: { worldPivot: [0, u, 0], worldAxis: [1, 0, 0] },
          range: [0, "$width"],
          drive: { positionTarget: "width/2", velocityTarget: u / 2 },
        },
      },
    ],
    triggers: [{ id: "Sense", shape: { kind: "sphere", radius: "wall" }, at: [u, 0, 0] }],
  };
}
const size = (scene) => new Box3().setFromObject(scene.getObjectByName("Slide")).getSize(new Vector3()).toArray();
const gltf = (bytes) => JSON.parse(Buffer.from(bytes, 20, new DataView(bytes).getUint32(12, true)).toString());
test("mixed parameters and overrides produce identical SI geometry, KHR physics and GLB round trips", async () => {
  const outputs = [];
  for (const mixed of [false, true]) {
    const doc = rig(mixed);
    const copy = structuredClone(doc);
    const c = compileCadDocument(doc, { width: mixed ? 100 : 1 });
    assert.deepEqual(size(c.scene), [1, 0.25, 0.125]);
    assert.deepEqual(c.joints[0].limitsRadOrM, [0, 1]);
    assert.deepEqual(c.joints[0].worldPivot, [0, 1, 0]);
    assert.deepEqual(c.landmarks[0].worldPosition, [0.5, 1, 0]);
    assert.equal(dragCadParam(c.landmarks[0].descriptor, [0.05, 0, 0]), mixed ? 110 : 1.1);
    assert.deepEqual(c.scene.getObjectByName("Grip").position.toArray(), [1, 0, 0]);
    c.scene.traverse((o) => assert.deepEqual(o.scale.toArray(), [1, 1, 1]));
    const bytes = await c.toGlb();
    const parsed = await parseKhrGlb(bytes);
    const body = parsed.bodies.find((b) => b.object.name === "Slide");
    assert.equal(body.motion.mass, 2);
    assert.deepEqual(body.motion.centerOfMass, [0, 0.125, 0]);
    assert.deepEqual(body.motion.inertiaDiagonal, [1, 2, 2]);
    assert.deepEqual(body.motion.angularVelocity, [0, Math.PI / 4, 0]);
    assert.deepEqual(body.motion.linearVelocity, [0.5, 0, 0]);
    const { document, values } = parsed.scene.userData.khrCad;
    assert.deepEqual(document, copy);
    assert.deepEqual(doc, copy);
    assert.deepEqual(values, c.values);
    const again = compileCadDocument(document, values);
    assert.deepEqual(again.landmarks, c.landmarks);
    assert.deepEqual(gltf(await again.toGlb(false)), gltf(await c.toGlb(false)));
    outputs.push(gltf(await c.toGlb(false)));
  }
  assert.deepEqual(outputs[0], outputs[1]);
});

test("real Rapier bodies have equal mass, dimensions and trajectory in inches and meters", async () => {
  const results = [];
  for (const units of ["m", "in"]) {
    const width = units === "m" ? 0.254 : 10;
    const document = {
      name: "Drop",
      units,
      bodies: [
        {
          id: "Cube",
          motion: "dynamic",
          density: { value: 1, unit: "g/cm3" },
          solids: [{ kind: "box", size: [width, width, width] }],
        },
      ],
    };
    let asset;
    const sim = await mount(
      physics([createElement(Stepper), createElement(KhrCad, { document, onAsset: (a) => (asset = a) })]),
    );
    try {
      const rb = asset.bodies[0].ref.current;
      assert.ok(Math.abs(rb.mass() - 1000 * 0.254 ** 3) < 1e-4);
      await sim.advance(30);
      assert.ok(rb.translation().y < 0);
      results.push([rb.mass(), rb.collider(0).halfExtents().x, rb.translation().y, rb.principalInertia().x]);
    } finally {
      await sim.unmount();
    }
  }
  assert.deepEqual(results[0], results[1]);
});
test("incompatible fields, arithmetic and unit names fail before export", () => {
  for (const x of [
    "weight",
    "turn",
    "width + seconds",
    "width * wall",
    "sin(weight)",
    "min(turn, width)",
    { param: "width", Sub: "weight" },
    { value: 1, unit: "N" },
    { value: 1, unit: "bogus" },
  ]) {
    const d = rig(true);
    d.bodies[1].solids[0].size[0] = x;
    assert.throws(() => compileCadDocument(d), /dimension|unit/i);
  }
  const d = rig(true);
  d.bodies[1].joint.rangeDeg = [0, 90];
  assert.throws(() => compileCadDocument(d), /joint measurements/);
  assert.throws(() => compileCadDocument({ ...d, units: "kg" }), /length unit/);
});

test("explicit overrides, degree slots and angular limits share one SI value", () => {
  const d = rig(true);
  d.bodies[1].joint = {
    parent: "Base",
    kind: "revolute",
    rangeDeg: [0, "turn"],
    drive: { positionTargetDeg: "turn / 2" },
  };
  const c = compileCadDocument(d, { width: { value: 1000, unit: "mm" }, turn: { value: Math.PI / 2, unit: "rad" } });
  assert.equal(c.values.width, 100);
  assert.equal(c.siValues.width, 1);
  assert.equal(c.siValues.turn, Math.PI / 2);
  assert.deepEqual(c.joints[0].limitsRadOrM, [0, Math.PI / 2]);
  assert.throws(() => compileCadDocument(d, { width: { value: 1, unit: "s" } }), /dimensions/);
  d.bodies[1].joint = { parent: "Base", kind: "revolute", range: [0, "turn"], drive: { positionTarget: "turn / 2" } };
  assert.deepEqual(compileCadDocument(d).joints, c.joints);
});

test("explicit socket and trigger metadata bindings follow overrides through GLB reload", async () => {
  const doc = rig(true);
  const extras = { tuning: { radius: { $cad: "width / 2", unit: "m" }, label: "$width" } };
  doc.extras = extras;
  doc.bodies[1].extras = extras;
  doc.bodies[1].sockets[0].extras = extras;
  doc.triggers[0].extras = extras;
  const c = compileCadDocument(doc, { width: 120 });
  for (const scene of [c.scene, c.toBundle(false).scene]) {
    for (const node of [scene, ...["Slide", "Grip", "Sense"].map(name => scene.getObjectByName(name))]) {
      assert.deepEqual(node.userData.tuning, { radius: 0.6, label: "$width" });
      assert.equal(node.userData.extras, undefined);
    }
  }
  const parsed = await parseKhrGlb(await c.toGlb());
  for (const name of ["Grip", "Sense"]) {
    const root = name === "Grip" ? parsed.bodies.find(b => b.object.name === "Slide").object : parsed.scene;
    assert.deepEqual(root.getObjectByName(name).userData.tuning, { radius: 0.6, label: "$width" });
  }
  assert.deepEqual(parsed.scene.userData.khrCad.document.triggers[0].extras, extras);
  extras.tuning.radius.$cad = "weight";
  assert.throws(() => compileCadDocument(doc), /dimensions/);
});

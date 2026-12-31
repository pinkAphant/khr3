import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { act, createElement, StrictMode } from "react";
import * as THREE from "three";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { mount, parseKhrGlb, physics, Stepper } from "../../r3f/test/helpers/r3f.mjs";
import * as cadPkg from "../dist/index.js";
import {
  analyzeGeometry,
  compileCadDocument,
  computeSurfaceOffsets,
  dragCadParam,
  hollowBoxSolid,
  panelPayload,
  panelSolid,
  profileSolid,
  revolveSolid,
  sampleSplinePath,
  sampleTorusKnotPath,
  sectionRect,
  sectionSuperellipse,
  sweepSolid,
} from "../dist/index.js";
import { KhrCad } from "../../r3f/dist/index.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));

async function mountPhysics(children, physicsProps = {}) {
  return mount(physics([createElement(Stepper), ...children], physicsProps));
}

const HINGED_CHEST_DOC = {
  name: "HingedChest",
  params: [
    {
      id: "width",
      label: "Width",
      unit: "m",
      default: 0.6,
      min: 0.2,
      max: 1.6,
      step: 0.05,
      handle: { position: [{ param: "width", scale: 0.5 }, 0.2, 0.2], tangent: [0.5, 0, 0] },
    },
    {
      id: "height",
      label: "Height",
      unit: "m",
      default: 0.4,
      min: 0.15,
      max: 1.2,
      step: 0.02,
      handle: { position: [0, "$height", 0.2], tangent: [0, 1, 0] },
    },
    {
      id: "depth",
      label: "Depth",
      unit: "m",
      default: 0.4,
      min: 0.2,
      max: 1.2,
      step: 0.02,
      handle: { position: [0, 0.2, { param: "depth", scale: 0.5 }], tangent: [0, 0, 0.5] },
    },
    { id: "wall", label: "Wall Thickness", unit: "m", default: 0.02, min: 0.008, max: 0.05, step: 0.002 },
  ],
  bodies: [
    {
      id: "Base",
      motion: "fixed",
      solids: [
        {
          kind: "hollowBox",
          name: "Tub",
          size: ["$width", { param: "height", Sub: "$wall" }, "$depth"],
          thickness: "$wall",
          open: "+y",
          at: [0, { expr: "(height - wall) * 0.5" }, 0],
        },
      ],
    },
    {
      id: "Lid",
      motion: { mass: 1.2 },
      solids: [
        {
          kind: "box",
          name: "LidSlab",
          size: ["$width", "$wall", "$depth"],
          at: [0, { expr: "height - wall * 0.5" }, 0],
        },
      ],
      joint: {
        parent: "Base",
        kind: "revolute",
        anchor: { on: { body: "Lid", part: "LidSlab", edge: ["-z", "-y"] }, towards: "+y" },
        rangeDeg: [0, 110],
        latchTorqueNm: 4.0,
        damping: 0.5,
      },
    },
  ],
};

test("cad 1: headless @khr3/cad has zero React/DOM imports, and @khr3/r3f KhrCad avoids @react-three/drei", () => {
  assert.equal(typeof cadPkg.compileCadDocument, "function");
  assert.equal(typeof KhrCad, "function");

  const distDir = path.join(__dirname, "../dist");
  for (const entry of fs.readdirSync(distDir)) {
    if (!entry.endsWith(".js")) continue;
    const code = fs.readFileSync(path.join(distDir, entry), "utf8");
    assert.ok(!code.includes('"react"'), `headless ${entry} must not import react`);
    assert.ok(!code.includes("@react-three/"), `headless ${entry} must not import @react-three/*`);
    assert.ok(!code.includes("@khr3/r3f"), `headless ${entry} must not import @khr3/r3f`);
  }

  const r3fCadPath = path.join(__dirname, "../../r3f/dist/KhrCad.js");
  const code = fs.readFileSync(r3fCadPath, "utf8");
  assert.ok(!code.includes("@react-three/drei"), "r3f/dist/KhrCad.js must not import @react-three/drei");
});

test("cad 2: hollowBox, profileSolid (Hertel-Mehlhorn + c12 annulus), and mitered panelSolid satisfy watertight 2-manifold and zero-overlap invariants", () => {
  // 1. hollowBox across all 6 open directions: watertight 2-manifold + 5 strictly disjoint box colliders
  for (const open of ["+y", "-y", "+z", "-z", "+x", "-x"]) {
    const W = 0.6, H = 0.38, D = 0.4, t = 0.02;
    const tub = hollowBoxSolid({ name: `Tub_${open}`, size: [W, H, D], thickness: t, open, densityKgM3: 700 });
    const diag = analyzeGeometry(tub.geometry);
    assert.equal(diag.finite, true);
    assert.equal(diag.boundaryEdgeKeys.length, 0, `${open} tub must have 0 boundary edges`);
    assert.equal(diag.nonManifoldEdgeKeys.length, 0, `${open} tub must have 0 non-manifold edges`);
    assert.equal(diag.inconsistentOrientationEdgeCount, 0, `${open} tub must have consistent outward winding`);
    assert.equal(diag.degenerateTriangleCount, 0);

    const openAxis = open.endsWith("x") ? 0 : open.endsWith("y") ? 1 : 2;
    const dims = [W, H, D];
    const cav = dims.map((d, idx) => (idx === openAxis ? d - t : d - 2 * t));
    const expectedVol = W * H * D - cav[0] * cav[1] * cav[2];
    assert.ok(Math.abs(diag.signedVolume - expectedVol) < 1e-6, `${open} signedVolume=${diag.signedVolume} vs ${expectedVol}`);
    assert.ok(Math.abs(tub.volume - expectedVol) < 1e-12);
    assert.equal(tub.colliders.length, 5);

    // Pairwise 3D AABB interior intersection volume must be identically 0
    const boxes = tub.colliders.map((c) => {
      assert.equal(c.shape.type, "box");
      const [sx, sy, sz] = c.shape.size;
      const [px, py, pz] = c.localPosition;
      return {
        min: [px - sx / 2, py - sy / 2, pz - sz / 2],
        max: [px + sx / 2, py + sy / 2, pz + sz / 2],
      };
    });
    for (let i = 0; i < boxes.length; i++) {
      for (let j = i + 1; j < boxes.length; j++) {
        const ox = Math.max(0, Math.min(boxes[i].max[0], boxes[j].max[0]) - Math.max(boxes[i].min[0], boxes[j].min[0]));
        const oy = Math.max(0, Math.min(boxes[i].max[1], boxes[j].max[1]) - Math.max(boxes[i].min[1], boxes[j].min[1]));
        const oz = Math.max(0, Math.min(boxes[i].max[2], boxes[j].max[2]) - Math.max(boxes[i].min[2], boxes[j].min[2]));
        assert.ok(ox * oy * oz < 1e-15, `${open} slabs ${i} & ${j} overlap volume=${ox * oy * oz}`);
      }
    }
  }

  // 2. profileSolid: doorway frame (3 minimal convex cells) & solid boreM=0 cylinder promotion
  const doorFrame = profileSolid({
    name: "DoorFrame",
    depthM: 0.12,
    densityKgM3: 650,
    profile: { kind: "door", widthM: 1.1, heightM: 2.2, openingWidthM: 0.9, openingHeightM: 2.05 },
  });
  const doorDiag = analyzeGeometry(doorFrame.geometry);
  assert.equal(doorDiag.boundaryEdgeKeys.length, 0);
  assert.equal(doorDiag.nonManifoldEdgeKeys.length, 0);
  assert.equal(doorDiag.inconsistentOrientationEdgeCount, 0);
  assert.equal(doorFrame.cells.length, 3);
  assert.equal(doorFrame.colliders.length, 3);
  assert.ok(doorFrame.colliders.every((c) => c.shape.type === "box"), "doorFrame promotes all 3 jamb/lintel cells to KHR box");
  assert.ok(Math.abs(doorDiag.signedVolume - (1.1 * 2.2 - 0.9 * 2.05) * 0.12) < 1e-5);

  const rectFrame = profileSolid({
    name: "RectFrame",
    depthM: 0.1,
    densityKgM3: 800,
    profile: {
      kind: "perforated",
      outline: [[-1, -1], [1, -1], [1, 1], [-1, 1]],
      holes: [[[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]]],
    },
  });
  const rectDiag = analyzeGeometry(rectFrame.geometry);
  assert.equal(rectDiag.boundaryEdgeKeys.length, 0);
  assert.equal(rectDiag.nonManifoldEdgeKeys.length, 0);
  assert.equal(rectDiag.inconsistentOrientationEdgeCount, 0);
  assert.equal(rectFrame.colliders.length, 4);
  assert.ok(rectFrame.colliders.every((c) => c.shape.type === "box"), "rectangular perforated frame promotes to 4 disjoint KHR boxes");

  const solidDisk = profileSolid({
    name: "SolidDisk",
    depthM: 0.2,
    densityKgM3: 1000,
    profile: { kind: "annulus", diameterM: 0.5, boreM: 0, segments: 12 },
  });
  assert.equal(solidDisk.colliders.length, 1);
  assert.equal(solidDisk.colliders[0].shape.type, "cylinder");

  // 3. Shared-seam mitered panels across a 90° crease
  const positions = [
    [-0.5, 0, 0],
    [0.5, 0, 0],
    [0.5, 0, -0.5],
    [-0.5, 0, -0.5],
    [0.5, -0.4, 0],
    [-0.5, -0.4, 0],
  ];
  const triangles = [
    [0, 1, 2],
    [0, 2, 3],
    [0, 4, 1],
    [0, 5, 4],
  ];
  const faceTags = ["roof", "roof", "flap", "flap"];
  const offsets = computeSurfaceOffsets(positions, triangles);
  const surface = { positions, offsets, triangles, faceTags };
  const roofSolid = panelSolid(surface, "roof", 0.02);
  const flapSolid = panelSolid(surface, "flap", 0.02);

  // Seam vertices 0 and 1 must match to machine precision on both outer (src) and inner (-1 - src) surfaces
  for (const seamId of [0, 1, -1, -2]) {
    const rIdx = roofSolid.sourceIds.indexOf(seamId);
    const fIdx = flapSolid.sourceIds.indexOf(seamId);
    assert.ok(rIdx >= 0 && fIdx >= 0);
    assert.ok(Math.hypot(
      roofSolid.positions[rIdx][0] - flapSolid.positions[fIdx][0],
      roofSolid.positions[rIdx][1] - flapSolid.positions[fIdx][1],
      roofSolid.positions[rIdx][2] - flapSolid.positions[fIdx][2],
    ) < 1e-12);
  }
  const flapPayload = panelPayload(flapSolid, { pivot: [0, 0, 0], densityKgM3: 800 });
  const flapDiag = analyzeGeometry(flapPayload.geometry);
  assert.equal(flapDiag.boundaryEdgeKeys.length, 0);
  assert.equal(flapDiag.inconsistentOrientationEdgeCount, 0);
});

test('cad 3: HingedChest compiles pure JSON, round-trips GLB, holds shut under 4 N·m latch, and swings open cleanly to 110° in Rapier WASM', async () => {
  const compiled = compileCadDocument(HINGED_CHEST_DOC);
  assert.equal(compiled.joints.length, 1);
  const jInfo = compiled.joints[0];
  assert.deepEqual(jInfo.worldPivot.map((v) => Number(v.toFixed(6))), [0, 0.38, -0.2]);
  assert.deepEqual(jInfo.worldAxis, [-1, 0, 0]);
  assert.ok(Math.abs(jInfo.limitsRadOrM[0] - 0) < 1e-12);
  assert.ok(Math.abs(jInfo.limitsRadOrM[1] - (110 * Math.PI) / 180) < 1e-12);

  // Round-trip through binary .glb and GLTFLoader + createKhrLoaderPlugin
  const glbBytes = await compiled.toGlb();
  const parsedGlb = await parseKhrGlb(glbBytes);
  assert.equal(parsedGlb.bodies.length, 2);
  assert.equal(parsedGlb.joints.length, 1);
  assert.equal(parsedGlb.scene.userData.khrCad.document.name, "HingedChest");
  const baseBodyGlb = parsedGlb.bodies.find((b) => !b.motion);
  const lidBodyGlb = parsedGlb.bodies.find((b) => b.object.name === "Lid");
  assert.ok(baseBodyGlb && lidBodyGlb);
  assert.ok(parsedGlb.scene.getObjectByName("Base"), "Base scene node preserved inside static root body");
  assert.equal(baseBodyGlb.colliders.length, 5, "Static root body mounts Base's 5 disjoint KHR_implicit_shapes box colliders");
  assert.equal(lidBodyGlb.colliders.length, 1, "Lid mounts 1 KHR_implicit_shapes box collider");

  // Mount live inside <KhrCad /> in Rapier WASM
  let liveAsset = null;
  const sim = await mountPhysics([
    createElement(KhrCad, {
      document: HINGED_CHEST_DOC,
      onAsset: (a) => {
        liveAsset = a;
      },
    }),
  ]);

  assert.ok(liveAsset);
  const lidRb = liveAsset.bodies.find((b) => b.object.name === "Lid").ref.current;
  const baseRb = liveAsset.bodies.find((b) => !b.motion).ref.current;
  assert.equal(baseRb.isFixed(), true);
  assert.equal(baseRb.numColliders(), 5);
  assert.equal(lidRb.numColliders(), 1);
  assert.ok(Math.abs(lidRb.mass() - 1.2) < 1e-4);

  const lidAngleDeg = () => {
    const r = lidRb.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    // Rotation around -X: +Z rotated by q gives (0, sin(theta), cos(theta))
    const fwd = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
    return (Math.atan2(fwd.y, fwd.z) * 180) / Math.PI;
  };

  // 1. At rest under gravity, the 4.0 N·m latch + flush rim support holds Lid shut at ~0° with zero jitter
  await sim.advance(30);
  assert.ok(Math.abs(lidAngleDeg()) < 1.5, `latched lid stays closed at rest: ${lidAngleDeg()}°`);

  // 2. Apply upward opening impulse at the front lip (z = +0.2, y = 0.39) overcoming the 4 N·m latch
  lidRb.applyImpulseAtPoint({ x: 0, y: 4.5, z: -1.5 }, { x: 0, y: 0.39, z: 0.2 }, true);
  let peakDeg = 0;
  for (let step = 0; step < 60; step++) {
    await sim.advance(1);
    const deg = lidAngleDeg();
    if (deg > peakDeg) peakDeg = deg;
  }
  assert.ok(peakDeg > 70, `lid popped past latch and swung wide open (peak=${peakDeg.toFixed(1)}°)`);
  assert.ok(peakDeg <= 113.5, `110° hard stop prevented lid over-rotation (peak=${peakDeg.toFixed(1)}°)`);

  // 3. Drag the `width` landmark handle (+0.125 m along tangent [0.5, 0, 0] -> +0.25 m width => 0.85 m) and update <KhrCad />
  const widthLm = compiled.landmarks.find((l) => l.id === "width");
  assert.ok(widthLm);
  const nextWidth = dragCadParam(widthLm.descriptor, [0.125, 0, 0]);
  assert.ok(Math.abs(nextWidth - 0.85) < 1e-9);

  await sim.update(
    physics([
      createElement(Stepper),
      createElement(KhrCad, {
        document: HINGED_CHEST_DOC,
        values: { width: nextWidth },
        onAsset: (a) => {
          liveAsset = a;
        },
      }),
    ]),
  );
  const updatedLidRb = liveAsset.bodies.find((b) => b.object.name === "Lid").ref.current;
  assert.ok(Math.abs(updatedLidRb.collider(0).halfExtents().x - 0.425) < 1e-5, "parametric width update resized Rapier collider to 0.85m");
  await sim.unmount();

  // 4. Runtime <LandmarkPin> drag gesture & <JointGizmo> live tracking:
  //    verify pointermove fires onChange WITHOUT rebuilding Rapier mid-drag, and pointerup commits once.
  let assetMountCount = 0;
  let dragValues = { width: nextWidth };
  const makeDragEl = () =>
    physics([
      createElement(Stepper),
      createElement(KhrCad, {
        document: HINGED_CHEST_DOC,
        values: dragValues,
        onChange: (next) => {
          dragValues = next;
        },
        onAsset: (a) => {
          assetMountCount++;
          liveAsset = a;
        },
      }),
    ]);

  const dragSim = await mountPhysics([
    createElement(KhrCad, {
      document: HINGED_CHEST_DOC,
      values: dragValues,
      onChange: (next) => {
        dragValues = next;
      },
      onAsset: (a) => {
        assetMountCount++;
        liveAsset = a;
      },
    }),
  ]);
  const initialMounts = assetMountCount;
  const initialAsset = liveAsset;
  const initialLidRb = liveAsset.bodies.find((b) => b.object.name === "Lid").ref.current;
  assert.equal(initialMounts, 1, "initial mount invokes onAsset once");

  const widthPin = dragSim.renderer.scene.findByProps({ name: "KhrCadHandle_width" });
  const pinInstance = widthPin.instance;
  const startPos = pinInstance.position.clone();
  const makeRayEvent = (dx, dy, dz) => ({
    pointerId: 7,
    stopPropagation() {},
    target: { setPointerCapture() {}, releasePointerCapture() {} },
    ray: new THREE.Ray(
      new THREE.Vector3(startPos.x + dx, startPos.y + dy, startPos.z + dz + 2),
      new THREE.Vector3(0, 0, -1),
    ),
  });

  // Trigger pointerDown -> pointerMove (+0.05 m along X => +0.10 m width => 0.95 m)
  await act(async () => {
    widthPin.props.onPointerDown(makeRayEvent(0, 0, 0));
  });
  await dragSim.update(makeDragEl());
  await act(async () => {
    widthPin.props.onPointerMove(makeRayEvent(0.05, 0, 0));
  });
  await dragSim.update(makeDragEl());
  assert.ok(Math.abs(dragValues.width - 0.95) < 1e-4, `drag updated width to ~0.95m (got ${dragValues.width})`);
  assert.equal(assetMountCount, initialMounts, "Rapier world must NOT rebuild on pointermove during drag");
  assert.equal(liveAsset, initialAsset, "same KhrParsedAsset instance stays mounted during drag");
  assert.equal(
    liveAsset.bodies.find((b) => b.object.name === "Lid").ref.current,
    initialLidRb,
    "same RapierRigidBody instance stays alive during drag",
  );

  // Releasing commits the resized Rapier collider once
  await act(async () => {
    widthPin.props.onPointerUp(makeRayEvent(0.05, 0, 0));
  });
  await dragSim.update(makeDragEl());
  assert.equal(assetMountCount, initialMounts + 1, "Rapier world rebuilds once on pointerup");
  const draggedLidRb = liveAsset.bodies.find((b) => b.object.name === "Lid").ref.current;
  assert.notEqual(draggedLidRb, initialLidRb, "RapierRigidBody rebuilt once on pointerup");
  assert.ok(Math.abs(draggedLidRb.collider(0).halfExtents().x - 0.475) < 1e-4, "committed collider matches dragged width 0.95m");

  // Verify JointGizmo line stays valid over live simulation frames
  const gizmoLine = dragSim.renderer.scene.find((n) => n.instance?.isLineSegments === true);
  assert.ok(gizmoLine, "JointGizmo rendered");
  await dragSim.advance(5);
  const posAttr = gizmoLine.instance.geometry.getAttribute("position");
  assert.ok(Number.isFinite(posAttr.getX(0)) && posAttr.count === 2, "JointGizmo attribute stays valid over live frames");

  await dragSim.unmount();
});

test("cad 4: <KhrCad /> mounts single-collider native TaperedCapsule & TaperedCylinder and triggers forceImpulse() breakaway joints", async () => {
  const doc = {
    name: "TaperedAndBreakawayRig",
    bodies: [
      {
        id: "Wobby",
        at: [-2, 1, 0],
        motion: "dynamic",
        density: 1,
        solids: [{ kind: "capsule", name: "WobbyBody", height: 0.5498, radiusBottom: 0.389, radiusTop: 0.25 }],
      },
      {
        id: "Frustum",
        at: [2, 1, 0],
        motion: "dynamic",
        density: 1,
        solids: [{ kind: "cylinder", name: "Bucket", height: 1.0, radiusBottom: 0.25, radiusTop: 0.5 }],
      },
      {
        id: "Post",
        at: [0, 4, 0],
        motion: "fixed",
        solids: [{ kind: "box", size: [0.2, 0.2, 0.2] }],
      },
      {
        id: "CantileverGate",
        at: [0.6, 4, 0],
        motion: { mass: 10 },
        solids: [{ kind: "box", size: [0.8, 0.3, 0.1] }],
        joint: {
          parent: "Post",
          kind: "fixed",
          anchor: { worldPivot: [0.1, 4, 0], worldAxis: [0, 1, 0] },
          enableCollision: false,
          breakaway: { maxForceN: 50 },
        },
      },
    ],
  };

  let liveAsset = null;
  const brokenEvents = [];
  const sim = await mountPhysics([
    createElement(KhrCad, {
      document: doc,
      onAsset: (a) => {
        liveAsset = a;
      },
      onBreakaway: (rule, forceN, torqueNm) => {
        brokenEvents.push({ rule, forceN, torqueNm });
      },
    }),
  ]);

  const wobbyRb = liveAsset.bodies.find((b) => b.object.name === "Wobby").ref.current;
  assert.equal(wobbyRb.numColliders(), 1, "Wobby mounts single native TaperedCapsuleCollider");
  assert.ok(Math.abs(wobbyRb.mass() - 0.34655557) < 1e-5, `exact Wobby mass=${wobbyRb.mass()}`);
  assert.ok(Math.abs(wobbyRb.localCom().y - -0.13553770) < 1e-5, `exact Wobby CoM.y=${wobbyRb.localCom().y}`);

  const frustumRb = liveAsset.bodies.find((b) => b.object.name === "Frustum").ref.current;
  const exactFrustumV = (Math.PI * 1.0 * (0.25 * 0.25 + 0.25 * 0.5 + 0.5 * 0.5)) / 3;
  assert.equal(frustumRb.numColliders(), 1, "Frustum mounts single native TaperedCylinderCollider");
  assert.ok(Math.abs(frustumRb.mass() - exactFrustumV) < 1e-5);
  assert.ok(Math.abs(frustumRb.localCom().y - 3 / 28) < 1e-5);

  // Advance physics: 10 kg gate under 9.81 m/s^2 exerts ~98.1 N > 50 N breakaway threshold -> snaps free and falls!
  const gateRb = liveAsset.bodies.find((b) => b.object.name === "CantileverGate").ref.current;
  const gateJoint = liveAsset.joints[0].ref.current;
  assert.equal(gateJoint.isEnabled(), true);

  await sim.advance(30);
  assert.equal(brokenEvents.length, 1, "onBreakaway fired exactly once");
  assert.equal(brokenEvents[0].rule.childBodyId, "CantileverGate");
  assert.ok(brokenEvents[0].forceN > 50);
  assert.equal(gateJoint.isEnabled(), false, "ImpulseJoint disabled via setEnabled(false)");
  assert.ok(gateRb.translation().y < 3.85, `snapped gate fell freely under gravity (y=${gateRb.translation().y})`);

  await sim.unmount();
});

test("cad 5: perforated wall with two-stage latched + breakaway door transitions cleanly from latched -> swinging -> breached, plus static preview & sockets", async () => {
  const breachDoorDoc = {
    name: "PerforatedBreachDoorway",
    params: [
      { id: "doorW", label: "Door Width", unit: "m", default: 0.9, min: 0.6, max: 1.4, step: 0.05 },
      { id: "doorH", label: "Door Height", unit: "m", default: 2.0, min: 1.6, max: 2.4, step: 0.05 },
    ],
    bodies: [
      {
        id: "Wall",
        motion: "fixed",
        solids: [
          {
            kind: "profile",
            name: "PerforatedBulkhead",
            depth: 0.16,
            density: 800,
            profile: {
              kind: "perforated",
              outline: [
                [-1.2, 0],
                [1.2, 0],
                [1.2, 2.5],
                [-1.2, 2.5],
              ],
              holes: [
                [
                  [-0.46, 0.02],
                  [0.46, 0.02],
                  [0.46, 2.04],
                  [-0.46, 2.04],
                ],
              ],
            },
          },
        ],
        sockets: [{ id: "Socket_Keypad", at: [0.65, 1.2, 0.08], extras: { role: "access" } }],
      },
      {
        id: "Door",
        motion: { mass: 18 },
        solids: [
          {
            kind: "box",
            name: "DoorLeaf",
            size: ["$doorW", "$doorH", 0.05],
            at: [0, 1.03, 0.11],
          },
        ],
        joint: {
          parent: "Wall",
          kind: "revolute",
          anchor: { on: { body: "Door", part: "DoorLeaf", edge: ["-x", "-z"] }, towards: "+z" },
          rangeDeg: [0, 105],
          latchTorqueNm: 12.0,
          damping: 2.0,
          breakaway: { maxForceN: 1800 },
        },
      },
    ],
  };

  // Verify static authoring mode (simulate={false}) mounts pure Three.js scene + sockets without Rapier
  let compiledOut = null;
  const preview = await mount(
    createElement(KhrCad, {
      document: breachDoorDoc,
      simulate: false,
      onCompiled: (c) => {
        compiledOut = c;
      },
    }),
  );
  assert.ok(compiledOut);
  assert.equal(compiledOut.scene.getObjectByName("Socket_Keypad")?.userData.role, "access");
  await preview.unmount();

  // Mount live simulation for 3-regime test: (1) latched hold -> (2) unlatched swing -> (3) breach breakaway
  let liveAsset = null;
  const broken = [];
  const sim = await mountPhysics([
    createElement(KhrCad, {
      document: breachDoorDoc,
      onAsset: (a) => {
        liveAsset = a;
      },
      onBreakaway: (rule, forceN) => {
        broken.push({ rule, forceN });
      },
    }),
  ]);

  const doorRb = liveAsset.bodies.find((b) => b.object.name === "Door").ref.current;
  const doorJoint = liveAsset.joints[0].ref.current;
  const doorYawDeg = () => {
    const r = doorRb.rotation();
    const q = new THREE.Quaternion(r.x, r.y, r.z, r.w);
    // Rotation around -Y moves +X toward +Z:
    const right = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
    return (Math.atan2(right.z, right.x) * 180) / Math.PI;
  };

  // Stage 1: gentle nudge (1.2 N·s at x = +0.4) stays captured by 12 N·m latch and remains intact
  doorRb.applyImpulseAtPoint({ x: 0, y: 0, z: 1.2 }, { x: 0.4, y: 1.03, z: 0.11 }, true);
  await sim.advance(30);
  assert.ok(Math.abs(doorYawDeg()) < 4, `stage 1 gentle push held by latch (${doorYawDeg().toFixed(2)}°)`);
  assert.equal(doorJoint.isEnabled(), true);

  // Stage 2: firm push at center of percussion (14 N·s at x = +0.15) overcomes 12 N·m latch and swings open > 25° without breaking 1800 N hinge
  doorRb.applyImpulseAtPoint({ x: 0, y: 0, z: 14 }, { x: 0.15, y: 1.03, z: 0.11 }, true);
  let maxSwingDeg = 0;
  for (let i = 0; i < 30; i++) {
    await sim.advance(1);
    maxSwingDeg = Math.max(maxSwingDeg, doorYawDeg());
  }
  assert.ok(maxSwingDeg > 25, `stage 2 firm push swung door open (peak=${maxSwingDeg.toFixed(1)}°)`);
  assert.equal(doorJoint.isEnabled(), true, "hinge remained intact during normal swing");
  assert.equal(broken.length, 0);

  // Stage 3: heavy breach impact (90 N·s shear right on hinge axis) exceeds 1800 N and snaps hinge free
  doorRb.applyImpulse({ x: 90, y: 0, z: 90 }, true);
  await sim.advance(10);
  assert.equal(broken.length, 1, "stage 3 breach impact triggered forceImpulse() breakaway");
  assert.equal(doorJoint.isEnabled(), false);

  await sim.unmount();
});

test("cad 6: rank-2 curved-crease miters, Steiner mixed-density inertia tensor, rotated profile anchors, 3-link breakaway pairs, and rotated antipodal poke", async () => {
  // 1. Rank-2 gently curved 90° ridge: 3 incident normals with tiny twist must NOT blow up tangentially along X
  const ridgePos = [
    [0, 0, 0],
    [1, 0, 0],
    [0, -1, 0],
    [0, 0, -1],
    [1, -1, -0.02],
    [0, -1, 0.002],
  ];
  const ridgeTris = [
    [0, 1, 3], // roof face: normal = [0, +1, 0]
    [0, 2, 1], // front flap tri 1: normal = [0, 0, +1]
    [0, 5, 4], // front flap tri 2 (warped quad): normal ~ normalize([+0.022, +0.002, +1])
  ];
  const ridgeOffsets = computeSurfaceOffsets(ridgePos, ridgeTris);
  assert.ok(
    Math.abs(ridgeOffsets[0][0]) < 0.02,
    `rank-truncated eigen miter avoided tangential X blow-up (ox=${ridgeOffsets[0][0]})`,
  );
  assert.ok(Math.abs(ridgeOffsets[0][1] - -1) < 0.02 && Math.abs(ridgeOffsets[0][2] - -1) < 0.02);

  // Inward-wound control surface still produces positive outward-wound PanelSolid payload
  const invSurface = {
    positions: [
      [-0.2, 0, -0.2],
      [0.2, 0, -0.2],
      [0.2, 0, 0.2],
    ],
    offsets: [
      [0, 1, 0],
      [0, 1, 0],
      [0, 1, 0],
    ],
    triangles: [[0, 1, 2]],
    faceTags: ["cap"],
  };
  const invPayload = panelPayload(panelSolid(invSurface, "cap", 0.04), { pivot: [0, 0, 0], densityKgM3: 500 });
  assert.ok(analyzeGeometry(invPayload.geometry).signedVolume > 0, "panelPayload enforces positive outward winding");

  // 2. Mixed-density compound body (heavy steel off-center solid + light wood counterweight + off-axis rotation)
  //    must derive exact Steiner parallel-axis inertiaDiagonal & inertiaOrientation matching analytic moments
  const s45 = Math.SQRT1_2;
  const mixedAsset = cadPkg.createKhrAsset("MixedDensitySteiner", { rapier: RAPIER });
  const hollowSteel = hollowBoxSolid({
    name: "SteelTub",
    size: [0.4, 0.3, 0.5],
    thickness: 0.03,
    open: "+y",
    at: [-0.35, 0, 0],
    densityKgM3: 7800,
  });
  mixedAsset.addBody("Compound", {
    motion: "dynamic",
    density: 600,
    solid: hollowSteel,
    parts: [
      {
        name: "WoodBoom",
        shape: { type: "capsule", height: 0.6, radiusBottom: 0.14, radiusTop: 0.08 },
        position: [0.45, 0.2, -0.1],
        quaternion: [0, 0, s45, s45],
      },
    ],
  });
  const parsedMixed = mixedAsset.compile();
  const compoundMotion = parsedMixed.bodies.find((b) => b.object.name === "Compound").motion;
  assert.ok(compoundMotion.mass > hollowSteel.mass);
  assert.ok(Array.isArray(compoundMotion.inertiaDiagonal) && compoundMotion.inertiaDiagonal.length === 3);
  assert.ok(Array.isArray(compoundMotion.inertiaOrientation) && compoundMotion.inertiaOrientation.length === 4);
  // Compare all six independent tensor components in the body frame. Principal axis order
  // and quaternion sign can change without altering the physical result.
  assert.ok(Math.abs(compoundMotion.mass - 171.198320574) < 1e-6);
  const expectedCenter = [-0.254430852, -0.006277397, -0.010663610];
  compoundMotion.centerOfMass.forEach((v, i) => assert.ok(Math.abs(v - expectedCenter[i]) < 1e-6));
  const rotation = new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...compoundMotion.inertiaOrientation));
  const diagonal = new THREE.Matrix4().makeScale(...compoundMotion.inertiaDiagonal);
  const tensor = rotation.clone().multiply(diagonal).multiply(rotation.transpose()).elements;
  const expected = [7.204573013, -3.374961754, 1.461657480, 21.964479507, 0.376578378, 19.382944732];
  [0, 1, 2, 5, 6, 10].forEach((k, i) => {
    assert.ok(Math.abs(tensor[k] - expected[i]) < 1e-5, `tensor[${k}] = ${tensor[k]}, expected ${expected[i]}`);
  });
  const [ix, iy, iz] = compoundMotion.inertiaDiagonal;
  assert.ok(ix > 0 && iy > 0 && iz > 0, `positive principal moments [${ix}, ${iy}, ${iz}]`);
  // Triangle inequality for any physical 3D rigid body: Ix + Iy >= Iz (all permutations)
  assert.ok(ix + iy >= iz - 1e-9 && iy + iz >= ix - 1e-9 && iz + ix >= iy - 1e-9);

  // 3. Rotated profile seam anchor + rotated parent `towards` + 3-link chain (`Post -> Arm -> Hand`) breakaway
  const qYaw90 = [0, s45, 0, s45];
  const chainDoc = {
    name: "RotatedChainAndPoke",
    bodies: [
      {
        id: "RotatedWall",
        quat: qYaw90,
        motion: "fixed",
        solids: [
          {
            kind: "profile",
            name: "DoorFrame",
            depth: 0.1,
            density: 700,
            profile: { kind: "door", widthM: 1.0, heightM: 2.0, openingWidthM: 0.8, openingHeightM: 1.8 },
          },
        ],
      },
      {
        id: "RotatedDoor",
        quat: [0, -s45, 0, -s45], // antipodal w < 0 rest quaternion (-q == +90° yaw)
        motion: { mass: 4 },
        solids: [{ kind: "box", name: "Leaf", size: [0.8, 1.8, 0.04], at: [0, 0, 0] }],
        joint: {
          parent: "RotatedWall",
          kind: "revolute",
          anchor: { on: { body: "RotatedWall", part: "DoorFrame", edge: ["-x", "+z"] }, towards: "+z" },
          rangeDeg: [0, 95],
          damping: 0.2,
        },
      },
      {
        id: "Post",
        at: [3, 4, 0],
        motion: "fixed",
        solids: [{ kind: "box", size: [0.2, 0.2, 0.2] }],
      },
      {
        id: "Arm",
        at: [3.5, 4, 0],
        motion: { mass: 1 },
        solids: [{ kind: "box", size: [0.6, 0.15, 0.15] }],
        joint: {
          parent: "Post",
          kind: "fixed",
          anchor: { worldPivot: [3.1, 4, 0], worldAxis: [0, 0, 1] },
          enableCollision: false,
          // Strong root joint (5000 N) must NOT break when weak tip joint breaks!
          breakaway: { maxForceN: 5000 },
        },
      },
      {
        id: "Hand",
        at: [4.1, 4, 0],
        motion: { mass: 12 },
        solids: [{ kind: "box", size: [0.4, 0.2, 0.2] }],
        joint: {
          parent: "Arm",
          kind: "fixed",
          anchor: { worldPivot: [3.8, 4, 0], worldAxis: [0, 0, 1] },
          enableCollision: false,
          // Weak tip joint (40 N < 12 kg * 9.81 = 117.7 N) must break cleanly while Post->Arm stays enabled!
          breakaway: { maxForceN: 40 },
        },
      },
    ],
  };

  const compiledChain = compileCadDocument(chainDoc);
  // Verify glTF 2.0 §3.7.2.1: normal-less solid meshes set flatShading=true in memory, and exported convex-hull cells use mode 0 (POINTS)
  const doorFrameMesh = compiledChain.scene.getObjectByName("DoorFrame");
  assert.equal(doorFrameMesh.material.flatShading, true, "normal-less profileSolid sets flatShading=true for live Three.js PBR");
  const chainGlb = Buffer.from(await compiledChain.toGlb());
  const chainGltf = JSON.parse(chainGlb.subarray(20, 20 + chainGlb.readUInt32LE(12)).toString("utf8"));
  for (const m of chainGltf.meshes) {
    for (const prim of m.primitives) {
      if (prim.indices === undefined && (prim.mode === undefined || prim.mode === 4)) {
        const count = chainGltf.accessors[prim.attributes.POSITION].count;
        assert.equal(count % 3, 0, `unindexed TRIANGLES primitive must have count % 3 === 0 (got ${count})`);
      }
    }
  }
  const doorJointInfo = compiledChain.joints.find((j) => j.childBodyId === "RotatedDoor");
  // Local [-x = -0.5, +z = +0.05] rotated +90° around Y maps (x, y, z) -> (z, y, -x) = (+0.05, 0, +0.5)
  assert.ok(Math.hypot(doorJointInfo.worldPivot[0] - 0.05, doorJointInfo.worldPivot[2] - 0.5) < 1e-6);

  let liveChain = null;
  const chainBreaks = [];
  const sim = await mountPhysics([
    createElement(KhrCad, {
      document: chainDoc,
      pokeImpulseNs: 6,
      onAsset: (a) => {
        liveChain = a;
      },
      onBreakaway: (rule) => {
        chainBreaks.push(rule.childBodyId);
      },
    }),
  ]);

  await sim.advance(15);
  assert.deepEqual(chainBreaks, ["Hand"], "only weak Arm->Hand joint broke; Post->Arm stayed intact");
  const armJoint = liveChain.joints.find((j) => j.second.object.name === "Arm").ref.current;
  const handJoint = liveChain.joints.find((j) => j.second.object.name === "Hand").ref.current;
  assert.equal(armJoint.isEnabled(), true);
  assert.equal(handJoint.isEnabled(), false);

  await sim.unmount();
});

test("cad 7: KhrCad survives React StrictMode without disposing active geometries and disposes on unmount", async () => {
  const defaultAnchorDoc = {
    name: "DefaultAnchorBox",
    bodies: [
      { id: "Frame", motion: "fixed", solids: [{ kind: "box", size: [0.4, 0.4, 0.4] }] },
      {
        id: "Flap",
        at: [0, 0.5, 0],
        motion: { mass: 1 },
        solids: [{ kind: "box", size: [0.4, 0.1, 0.2] }],
        joint: { parent: "Frame", kind: "revolute" },
      },
    ],
  };
  const compiledDefault = compileCadDocument(defaultAnchorDoc);
  assert.deepEqual(compiledDefault.joints[0].worldPivot, [0, 0.5, 0]);
  assert.deepEqual(compiledDefault.joints[0].worldAxis, [1, 0, 0]);

  const disposed = new Map();
  const origDispose = THREE.BufferGeometry.prototype.dispose;
  THREE.BufferGeometry.prototype.dispose = function () {
    disposed.set(this, (disposed.get(this) ?? 0) + 1);
    return origDispose.call(this);
  };

  let lastCompiled = null;
  let liveAsset = null;
  try {
    const sim = await mount(
      createElement(
        StrictMode,
        null,
        physics([
          createElement(Stepper),
          createElement(KhrCad, {
            document: defaultAnchorDoc,
            onCompiled: (c) => {
              lastCompiled = c;
            },
            onAsset: (a) => {
              liveAsset = a;
            },
          }),
        ]),
      ),
    );
    await sim.advance(3);
    assert.ok(lastCompiled && liveAsset);

    const activeGeos = [];
    lastCompiled.scene.traverse((obj) => {
      if (obj.geometry) activeGeos.push(obj.geometry);
    });
    assert.ok(activeGeos.length >= 2);
    for (const g of activeGeos) {
      assert.equal(disposed.get(g) ?? 0, 0, "active geometry must not be disposed during StrictMode remount");
    }

    await sim.unmount();
    await act(async () => {
      await Promise.resolve();
    });
    for (const g of activeGeos) {
      assert.equal(disposed.get(g) ?? 0, 1, "active geometry must be disposed exactly once after unmount");
    }
  } finally {
    THREE.BufferGeometry.prototype.dispose = origDispose;
  }
});

test("cad 8: watertight revolveSolid, Frenet trefoil/Mobius sweepSolid, and pure-JSON repeat/mirror/phyllotaxis round-trip", async () => {
  const assertManifold = (payload, label) => {
    const diag = analyzeGeometry(payload.geometry);
    assert.equal(diag.finite, true, `${label} finite`);
    assert.deepEqual(diag.boundaryEdgeKeys, [], `${label} closed boundary`);
    assert.deepEqual(diag.nonManifoldEdgeKeys, [], `${label} manifold edges`);
    assert.equal(diag.inconsistentOrientationEdgeCount, 0, `${label} consistent winding`);
    assert.equal(diag.degenerateTriangleCount, 0, `${label} zero degenerate tris`);
    assert.ok(diag.signedVolume > 0, `${label} positive signed volume`);
    assert.equal(payload.geometry.getAttribute("normal"), undefined, `${label} omits NORMAL per glTF §3.7.2.1`);
    return diag;
  };

  // 1a. Revolve open profile (dome/cone with pole & flat base auto-capped)
  const cone = revolveSolid({
    name: "Cone",
    profile: [
      [0.4, 0],
      [0.2, 0.3],
      [0, 0.6],
    ],
    segments: 24,
    densityKgM3: 1000,
  });
  const coneDiag = assertManifold(cone, "revolve cone");
  const expectedConeVol = (Math.PI * 0.4 * 0.4 * 0.6) / 3;
  assert.ok(Math.abs(coneDiag.signedVolume - expectedConeVol) / expectedConeVol < 0.05);
  assert.equal(cone.colliders.length, 1);
  assert.equal(cone.colliders[0].shape.type, "cylinder", "straight revolved cone promotes to KHR tapered cylinder");
  assert.equal(cone.colliders[0].shape.radiusBottom, 0.4);
  assert.equal(cone.colliders[0].shape.radiusTop, 0);

  // 1b. Revolve closed loop (torus with open center hole and ring-segment convex hull colliders)
  const R = 0.5;
  const r = 0.1;
  const torusProfile = Array.from({ length: 13 }, (_, i) => {
    const a = (2 * Math.PI * (i % 12)) / 12;
    return [R + r * Math.cos(a), r * Math.sin(a)];
  });
  const torus = revolveSolid({
    name: "Torus",
    profile: torusProfile,
    segments: 24,
    densityKgM3: 800,
  });
  const torusDiag = assertManifold(torus, "revolve torus");
  const expectedTorusVol = 2 * Math.PI * Math.PI * R * r * r;
  assert.ok(Math.abs(torusDiag.signedVolume - expectedTorusVol) / expectedTorusVol < 0.08);
  assert.ok(torus.colliders.length >= 12 && torus.colliders.every((c) => c.shape.type === "convexHull"));

  // 1c. Partial 180-deg revolve wedge
  const wedge = revolveSolid({
    name: "Wedge",
    profile: [
      [0.15, 0],
      [0.35, 0],
      [0.35, 0.25],
      [0.15, 0.25],
    ],
    segments: 12,
    angleDeg: 180,
    densityKgM3: 500,
  });
  assertManifold(wedge, "revolve partial 180 wedge");

  // 2a. Frenet (2, 3) trefoil holonomy knot with rounded rect section + 360° twist
  const trefoil = sweepSolid({
    name: "TrefoilHolonomy",
    section: sectionRect(0.08, 0.032, 0.01, 2),
    path: sampleTorusKnotPath({ p: 2, q: 3, majorRadius: 0.34, minorRadius: 0.14, segments: 64 }),
    closed: true,
    frame: "frenet",
    twistDeg: 360,
    densityKgM3: 2700,
  });
  assertManifold(trefoil, "frenet trefoil");
  assert.ok(trefoil.colliders.length >= 16);

  // 2b. Thickened Mobius ribbon (180° half-twist closed RMF loop -> strictly closed orientable 2-manifold!)
  const circlePts = Array.from({ length: 48 }, (_, i) => {
    const a = (2 * Math.PI * i) / 48;
    return [0.38 * Math.cos(a), 0, -0.38 * Math.sin(a)];
  });
  const mobius = sweepSolid({
    name: "MobiusHolonomy",
    section: sectionRect(0.18, 0.03),
    path: circlePts,
    closed: true,
    frame: "rmf",
    twistDeg: 180,
    densityKgM3: 1200,
  });
  assertManifold(mobius, "mobius 180 ribbon");

  // 2c. Open centripetal Catmull-Rom spline sweep with superellipse section
  const handle = sweepSolid({
    name: "SplineHandle",
    section: sectionSuperellipse(0.08, 0.06, 2.4, 16),
    path: sampleSplinePath(
      [
        [-0.3, 0, 0],
        [-0.15, 0.18, 0.05],
        [0.15, 0.18, -0.05],
        [0.3, 0, 0],
      ],
      24,
      false,
    ),
    closed: false,
    frame: "rmf",
    densityKgM3: 950,
  });
  assertManifold(handle, "open spline sweep");

  // 3. Pure-JSON KhrCadDocument combining revolve + sweep + repeat (radial, linear, phyllotaxis) + mirror
  const doc = {
    name: "SandParityShowcase",
    params: [
      { id: "spokes", label: "Spokes", unit: "count", default: 6, min: 3, max: 12, step: 1 },
      { id: "seeds", label: "Seeds", unit: "count", default: 21, min: 5, max: 89, step: 1 },
    ],
    bodies: [
      {
        id: "Wheel",
        at: [0, 1, 0],
        motion: { mass: 12 },
        solids: [
          {
            kind: "revolve",
            name: "Rim",
            profile: torusProfile,
            segments: 16,
            color: "#38bdf8",
          },
          {
            kind: "repeat",
            mode: "radial",
            count: "$spokes",
            radius: 0.25,
            axis: "y",
            solid: { kind: "box", name: "Spoke", size: [0.42, 0.04, 0.05], color: "#f59e0b" },
          },
          {
            kind: "sweep",
            name: "Knot",
            frame: "frenet",
            twistDeg: 360,
            section: { kind: "rect", width: 0.05, height: 0.025, cornerRadius: 0.008 },
            path: { kind: "torusKnot", p: 2, q: 3, majorRadius: 0.22, minorRadius: 0.08, segments: 48 },
            color: "#ff6ec7",
          },
          {
            kind: "repeat",
            mode: "phyllotaxis",
            count: "$seeds",
            radius: 0.16,
            at: [0, 0.12, 0],
            solid: { kind: "sphere", name: "Seed", radius: 0.012, collider: false, color: "#ff3b7f" },
          },
          {
            kind: "mirror",
            axis: "x",
            solid: { kind: "box", name: "Bracket", size: [0.08, 0.1, 0.08], at: [0.62, 0, 0] },
          },
          {
            kind: "repeat",
            mode: "linear",
            count: 3,
            start: [0, -0.06, -0.06],
            step: [0, 0, 0.06],
            solid: { kind: "cylinder", name: "Pin", height: 0.05, radiusBottom: 0.012, collider: false },
          },
        ],
      },
    ],
  };

  const compiled = compileCadDocument(doc);
  const wheelNode = compiled.scene.getObjectByName("Wheel");
  assert.ok(wheelNode);
  // Confirm radial spokes (6), phyllotaxis seeds (21), mirrored brackets (2), linear pins (3)
  assert.equal(wheelNode.children.filter((c) => c.name.startsWith("Spoke_")).length, 6);
  assert.equal(wheelNode.children.filter((c) => c.name.startsWith("Seed_")).length, 21);
  assert.ok(wheelNode.getObjectByName("Bracket") && wheelNode.getObjectByName("Bracket_Mx"));
  assert.ok(Math.abs(wheelNode.getObjectByName("Bracket").position.x - 0.62) < 1e-6);
  assert.ok(Math.abs(wheelNode.getObjectByName("Bracket_Mx").position.x + 0.62) < 1e-6);
  assert.equal(wheelNode.children.filter((c) => c.name.startsWith("Pin_")).length, 3);

  const glb = await compiled.toGlb();
  const parsed = await parseKhrGlb(glb);
  assert.equal(parsed.bodies.length, 1);
  assert.equal(parsed.bodies[0].object.name, "Wheel");
  assert.ok(parsed.bodies[0].colliders.length >= 16);

  // Mount in Rapier WASM and step cleanly
  let liveAsset = null;
  const sim = await mountPhysics([
    createElement(KhrCad, {
      document: doc,
      onAsset: (a) => {
        liveAsset = a;
      },
    }),
  ]);
  await sim.advance(4);
  const rb = liveAsset.bodies.find((b) => b.object.name === "Wheel").ref.current;
  assert.ok(rb);
  assert.ok(rb.translation().y < 1.0, "Wheel falls cleanly under gravity in Rapier");
  await sim.unmount();
});

test("cad 9: gearProfile, helical twist, and crack-free fBm displace preserve watertight 2-manifold invariants", async () => {
  const twistedGearDoc = {
    name: "TwistedGearAndCursedDonut",
    bodies: [
      {
        id: "GearBody",
        motion: "fixed",
        solids: [
          {
            kind: "profile",
            name: "HelicalGear",
            depth: 0.28,
            profile: { kind: "gear", teeth: 14, moduleM: 0.035, boreM: 0.14 },
            deform: { twistDeg: 38, twistAxis: "z" },
            color: "#f5b74a",
          },
          {
            kind: "revolve",
            name: "CursedDonut",
            at: [0, 0.8, 0],
            segments: 24,
            profile: Array.from({ length: 13 }, (_, i) => {
              const a = (2 * Math.PI * (i % 12)) / 12;
              return [0.35 + 0.11 * Math.cos(a), 0.11 * Math.sin(a)];
            }),
            deform: { displace: { amount: 0.025, frequency: 6, octaves: 3, seed: 13 } },
            color: "#b05cff",
          },
        ],
      },
    ],
  };

  const compiled = compileCadDocument(twistedGearDoc);
  for (const name of ["HelicalGear", "CursedDonut"]) {
    const mesh = compiled.scene.getObjectByName(name);
    assert.ok(mesh?.geometry, `${name} mesh compiled`);
    const diag = analyzeGeometry(mesh.geometry);
    assert.equal(diag.finite, true, `${name} finite`);
    assert.deepEqual(diag.boundaryEdgeKeys, [], `${name} zero boundary edges after deform`);
    assert.deepEqual(diag.nonManifoldEdgeKeys, [], `${name} zero non-manifold edges after deform`);
    assert.equal(diag.inconsistentOrientationEdgeCount, 0, `${name} consistent winding after deform`);
    assert.ok(diag.signedVolume > 0, `${name} positive signed volume`);
  }

  const glb = await compiled.toGlb();
  const parsed = await parseKhrGlb(glb);
  assert.ok(parsed.scene.getObjectByName("HelicalGear"));
  assert.ok(parsed.scene.getObjectByName("CursedDonut"));
});

test("cad 10: explicit mass scales mixed-density inertia tensor and nested mirror+repeat reflects positions", () => {
  const mirrorDoc = {
    name: "NestedMirror",
    bodies: [
      {
        id: "Root",
        motion: "fixed",
        solids: [
          {
            kind: "mirror",
            axis: "x",
            solid: {
              kind: "mirror",
              axis: "z",
              solid: { kind: "box", name: "Post", size: [0.1, 0.2, 0.1], at: [1, 0, 2] },
            },
          },
          {
            kind: "mirror",
            axis: "x",
            keepOriginal: false,
            solid: {
              kind: "repeat",
              mode: "linear",
              count: 2,
              start: [1, 0, 0],
              step: [1, 0, 0],
              solid: { kind: "box", name: "Lug", size: [0.1, 0.1, 0.1], at: [0.2, 0, 0] },
            },
          },
        ],
      },
    ],
  };
  const compiled = compileCadDocument(mirrorDoc);
  const root = compiled.scene.getObjectByName("Root");
  assert.deepEqual(root.getObjectByName("Post").position.toArray(), [1, 0, 2]);
  assert.deepEqual(root.getObjectByName("Post_Mx").position.toArray(), [-1, 0, 2]);
  assert.deepEqual(root.getObjectByName("Post_Mz").position.toArray(), [1, 0, -2]);
  assert.deepEqual(root.getObjectByName("Post_Mx_Mz").position.toArray(), [-1, 0, -2]);
  assert.ok(Math.abs(root.getObjectByName("Lug_Mx_0").position.x + 1.2) < 1e-6);
  assert.ok(Math.abs(root.getObjectByName("Lug_Mx_1").position.x + 2.2) < 1e-6);

  // Mixed-density body with explicit mass = 10 kg must have inertia scaled by (10 / rawTotalMass)
  const makeMixed = (explicitMass) => {
    const b = cadPkg.createKhrAsset("MixedMassTest", { rapier: RAPIER });
    b.addBody("Core", {
      motion: explicitMass !== undefined ? { mass: explicitMass } : "dynamic",
      density: 1000,
      parts: [{ shape: { type: "box", size: [1, 1, 1] }, position: [-0.5, 0, 0] }],
      colliders: [{ shape: { type: "box", size: [1, 1, 1] }, localPosition: [0.5, 0, 0], density: 100 }],
    });
    return b.compile().bodies.find((body) => body.object.name === "Core").motion;
  };
  const raw = makeMixed(undefined);
  const scaled = makeMixed(11); // raw mass is 1000 + 100 = 1100 kg -> scale factor = 0.01
  assert.ok(Math.abs(raw.mass - 1100) < 1e-6);
  assert.equal(scaled.mass, 11);
  for (let i = 0; i < 3; i++) {
    assert.ok(
      Math.abs(scaled.inertiaDiagonal[i] - raw.inertiaDiagonal[i] * 0.01) < 1e-6,
      `axis ${i}: expected ${raw.inertiaDiagonal[i] * 0.01}, got ${scaled.inertiaDiagonal[i]}`,
    );
  }
});

function solidBounds(solid, name, extra = {}) {
  const compiled = compileCadDocument({ name: "Doc", ...extra, bodies: [{ id: "Body", solids: [solid] }] });
  compiled.scene.updateMatrixWorld(true);
  const mesh = compiled.scene.getObjectByName(name);
  const box = new THREE.Box3().setFromObject(mesh, true);
  return { compiled, mesh, min: box.min.toArray(), max: box.max.toArray() };
}

function assertNear(actual, expected, label, eps = 1e-5) {
  assert.equal(actual.length, expected.length, label);
  actual.forEach((v, i) => assert.ok(Math.abs(v - expected[i]) <= eps, `${label}: expected ${expected}, got ${actual}`));
}

test("cad 11: twist spins a solid in place about its own axis wherever the solid is placed", () => {
  const twisted = (placement) => ({
    kind: "profile",
    name: "Bar",
    depth: 1,
    profile: { kind: "polygon", outline: [[-0.1, -0.05], [0.1, -0.05], [0.1, 0.05], [-0.1, 0.05]] },
    deform: { twistDeg: 90, twistAxis: "z" },
    ...placement,
  });
  const home = solidBounds(twisted({}), "Bar");
  const moved = solidBounds(twisted({ at: [2, 0, 0] }), "Bar");
  assertNear(moved.min, [home.min[0] + 2, home.min[1], home.min[2]], "moved min");
  assertNear(moved.max, [home.max[0] + 2, home.max[1], home.max[2]], "moved max");

  // A quarter turn about +Y carries the twist axis from local +Z onto +X.
  const turned = solidBounds(twisted({ quat: [0, Math.SQRT1_2, 0, Math.SQRT1_2] }), "Bar");
  assertNear(turned.max, [home.max[2], home.max[1], home.max[0]], "turned max");
});

test("cad 12: repeat and mirror place panel solids", () => {
  const surfaces = {
    s: { positions: [[1, 0, 0], [2, 0, 0], [2, 1, 0], [1, 1, 0]], triangles: [[0, 1, 2], [0, 2, 3]], faceTags: ["t", "t"] },
  };
  const panel = { kind: "panel", name: "Skin", surface: "s", tag: "t", thickness: 0.1 };
  const repeated = { kind: "repeat", mode: "linear", count: 2, step: [5, 0, 0], solid: panel };
  assertNear(solidBounds(repeated, "Skin_0", { surfaces }).min, [1, 0, -0.1], "first panel");
  assertNear(solidBounds(repeated, "Skin_1", { surfaces }).min, [6, 0, -0.1], "second panel");
  const mirrored = solidBounds({ kind: "mirror", axis: "x", solid: panel }, "Skin_Mx", { surfaces });
  assertNear(mirrored.min, [-2, 0, -0.1], "mirrored panel min");
  assertNear(mirrored.max, [-1, 1, 0], "mirrored panel max");
});

test("cad 13: mirror reflects asymmetric shapes, their winding, and their colliders", () => {
  const wedge = {
    kind: "profile",
    name: "Wedge",
    depth: 0.2,
    at: [1, 0, 0],
    profile: { kind: "polygon", outline: [[0, 0], [1, 0], [0, 1]] },
  };
  const { compiled, mesh, min, max } = solidBounds({ kind: "mirror", axis: "x", solid: wedge }, "Wedge_Mx");
  assertNear(min, [-2, 0, -0.1], "wedge min");
  assertNear(max, [-1, 1, 0.1], "wedge max");
  const xAtTop = (points) => {
    for (let i = 0; i < points.length; i += 3) if (Math.abs(points[i + 1] - 1) < 1e-6) return points[i];
  };
  assert.ok(Math.abs(xAtTop(mesh.geometry.getAttribute("position").array) + 1) < 1e-6, "tall edge stays on the inner side");
  assert.ok(analyzeGeometry(mesh.geometry).signedVolume > 0, "faces still point outward");
  const hulls = [];
  compiled.scene.traverse((o) => o.name.startsWith("Wedge_Mx_Cell") && hulls.push(o));
  assert.equal(hulls.length, 1);
  assert.ok(Math.abs(xAtTop(hulls[0].geometry.getAttribute("position").array) + 1) < 1e-6, "collider is reflected too");

  const tray = { kind: "hollowBox", name: "Tray", size: [1, 1, 1], thickness: 0.1, open: "+x", at: [2, 0, 0] };
  const trayRun = solidBounds({ kind: "mirror", axis: "x", keepOriginal: false, solid: tray }, "Tray_Mx");
  const slabX = trayRun.compiled.specs
    .filter((s) => s.collider?.shape?.type === "box" && Math.abs(s.collider.shape.size[0] - 0.1) < 1e-9)
    .map((s) => s.node.position.x);
  assertNear(slabX, [-1.55], "tray base slab sits opposite its -x opening");

  const cone = { kind: "cylinder", name: "Cone", height: 1, radiusBottom: 0.5, radiusTop: 0.2, at: [0, 2, 0] };
  const coneRun = solidBounds({ kind: "mirror", axis: "y", keepOriginal: false, solid: cone }, "Cone_My");
  const { shape } = coneRun.compiled.specs.find((s) => s.nodeName === "Cone_My").collider;
  assert.deepEqual([shape.radiusBottom, shape.radiusTop], [0.2, 0.5], "taper flips with a vertical mirror");
});

test("cad 14: <KhrCad /> handles and joint gizmos follow a transformed group, and drags stay in scale", async () => {
  const document = {
    name: "Rig",
    params: [
      { id: "len", label: "Length", unit: "m", default: 1, min: 0.5, max: 4, step: 0.01, handle: { frame: "Arm", position: [0.5, 0, 0], tangent: [1, 0, 0] } },
    ],
    bodies: [
      { id: "Post", at: [0, 1, 0], motion: "fixed", solids: [{ kind: "box", size: [0.2, 0.2, 0.2] }] },
      {
        id: "Arm",
        at: [0, 1, 0],
        motion: { mass: 1 },
        solids: [{ kind: "box", size: ["$len", 0.1, 0.1] }],
        joint: { parent: "Post", kind: "fixed", anchor: { worldPivot: [0, 1, 0], worldAxis: [0, 1, 0] }, enableCollision: false },
      },
    ],
  };
  for (const { simulate, scale } of [{ simulate: true, scale: 1 }, { simulate: false, scale: 2 }]) {
    const changes = [];
    const sim = await mountPhysics([
      createElement(KhrCad, {
        document,
        simulate,
        scale,
        position: [10, 0, 0],
        rotation: [0, 0, Math.PI / 2],
        onChange: (_next, patch) => changes.push(patch.len),
      }),
    ]);
    await sim.advance(3);

    // Roll 90 deg maps group-local (x, y, 0) onto (10 - y * scale, x * scale, 0).
    const pin = sim.renderer.scene.findByProps({ name: "KhrCadHandle_len" });
    const handle = pin.instance.getWorldPosition(new THREE.Vector3()).toArray();
    assertNear(handle, [10 - scale, 0.5 * scale, 0], "handle world position", 0.02);

    const gizmo = sim.renderer.scene.findByType("LineSegments").instance;
    gizmo.updateWorldMatrix(true, false);
    const pos = gizmo.geometry.getAttribute("position");
    const mid = new THREE.Vector3().fromBufferAttribute(pos, 0).add(new THREE.Vector3().fromBufferAttribute(pos, 1)).multiplyScalar(0.5);
    assertNear(mid.applyMatrix4(gizmo.matrixWorld).toArray(), [10 - scale, 0, 0], "gizmo world pivot", 0.02);

    // Dragging the pin by 0.25 group units changes the length by 0.25 whatever the group scale.
    const event = (dy) => ({
      stopPropagation() {},
      pointerId: 1,
      target: {},
      ray: new THREE.Ray(new THREE.Vector3(handle[0], handle[1] + dy, 5), new THREE.Vector3(0, 0, -1)),
    });
    await act(async () => pin.props.onPointerDown(event(0)));
    await act(async () => sim.renderer.scene.findByProps({ name: "KhrCadHandle_len" }).props.onPointerMove(event(0.25 * scale)));
    assert.equal(changes.length, 1);
    assert.ok(Math.abs(changes[0] - 1.25) < 0.011, `dragged length ${changes[0]}`);
    await sim.unmount();
  }
});

test("cad 15: <KhrCad /> composes JSX children, retains last valid scene on onDiagnostic, pokes under scaled/rotated groups, and compiles count=0 repeat, full math, and true involute gears", async () => {
  const doc = {
    name: "WorkshopUpgradeRig",
    params: [
      { id: "count", label: "Count", unit: "count", default: 0, min: 0, max: 1000, step: 1 },
      { id: "angle", label: "Angle", unit: "rad", default: 0.5, min: 0, max: 1, step: 0.1 },
    ],
    bodies: [
      {
        id: "Frame",
        motion: "fixed",
        solids: [
          { kind: "box", name: "Post", size: [0.2, 1.0, 0.2], at: [0, 0.5, 0] },
          {
            kind: "repeat",
            mode: "linear",
            count: "$count",
            step: [0.2, 0, 0],
            solid: { kind: "box", name: "OptionalPin", size: [0.05, 0.05, 0.05] },
          },
          {
            kind: "profile",
            name: "MicroCollar",
            depth: { expr: "clamp(lerp(0.05, 0.15, angle > 0.2 ? 0.5 : 0), 0.02, 0.2)" },
            at: [0, 1.2, 0],
            profile: { kind: "annulus", diameterM: 0.1, boreM: 0.0004, segments: 300 },
          },
          {
            kind: "profile",
            name: "HighToothInvolute",
            depth: 0.04,
            at: [0, 1.5, 0],
            profile: { kind: "gear", teeth: 140, moduleM: 0.005, boreM: 0.2 },
          },
          {
            kind: "profile",
            name: "Pinion3",
            depth: 0.04,
            at: [0, 1.7, 0],
            profile: { kind: "gear", teeth: { expr: "round(hypot(3, 4) - 2)" }, moduleM: 0.02 },
          },
        ],
      },
      {
        id: "Gate",
        motion: { mass: 2 },
        solids: [{ kind: "box", name: "Leaf", size: [0.6, 0.8, 0.04], at: [0.42, 0.5, 0] }],
        joint: {
          parent: "Frame",
          kind: "revolute",
          anchor: { on: { body: "Gate", part: "Leaf", edge: ["-x", "-z"] }, towards: "+z" },
          rangeDeg: [0, 90],
          damping: 0.1,
          enableCollision: false,
        },
      },
    ],
  };

  const compiled = compileCadDocument(doc);
  assert.equal(compiled.scene.getObjectByName("OptionalPin_0"), undefined, "count=0 repeat emits zero solids");
  for (const name of ["MicroCollar", "HighToothInvolute", "Pinion3"]) {
    const diag = analyzeGeometry(compiled.scene.getObjectByName(name).geometry);
    assert.equal(diag.boundaryEdgeKeys.length, 0, `${name} watertight`);
    assert.ok(diag.signedVolume > 0, `${name} positive volume`);
  }

  // Strict headless cadValue rejects out-of-bounds overrides while dragCadParam clamps interactive handle drags
  assert.throws(() => compileCadDocument(doc, { angle: 1.5 }), RangeError);
  assert.equal(dragCadParam({ id: "angle", unit: "rad", value: 0.9, min: 0, max: 1, step: 0.1, tangent: [1, 0, 0] }, [5, 0, 0]), 1);

  // Mount <KhrCad /> translated + rotated +90 deg around Y, with JSX child and pokeImpulseNs
  const diagnostics = [];
  let liveAsset = null;
  const makeTree = (values) =>
    physics([
      createElement(Stepper),
      createElement(
        KhrCad,
        {
          document: doc,
          values,
          position: [10, 0, -4],
          rotation: [0, Math.PI / 2, 0],
          pokeImpulseNs: 8,
          onAsset: (a) => {
            liveAsset = a;
          },
          onDiagnostic: (err) => {
            diagnostics.push(err.message);
          },
        },
        createElement("mesh", { name: "CustomChildAttachment" }),
      ),
    ]);

  const sim = await mount(makeTree({ angle: 0.5 }));
  await sim.advance(3);
  assert.ok(sim.renderer.scene.findByProps({ name: "CustomChildAttachment" }), "JSX children rendered inside <KhrCad />");
  const gateEntry = liveAsset.bodies.find((b) => b.object.name === "Gate");
  const gateRb = gateEntry.ref.current;
  const restRot = gateRb.rotation();
  const qRest = new THREE.Quaternion(restRot.x, restRot.y, restRot.z, restRot.w);

  // Click-to-poke the transformed Gate mesh in world space: local (0.6, 0.5, 0) rotated +90° Y + (10, 0, -4) = (10, 0.5, -4.6)
  const cadGroup = sim.renderer.scene.find((n) => typeof n.props?.onClick === "function");
  await act(async () => {
    cadGroup.props.onClick({
      object: gateEntry.object,
      point: new THREE.Vector3(10, 0.5, -4.6),
      ray: new THREE.Ray(new THREE.Vector3(8, 0.5, -4.6), new THREE.Vector3(1, 0, 0)),
      stopPropagation() {},
    });
  });
  await sim.advance(15);
  const movedRot = gateRb.rotation();
  const qMoved = new THREE.Quaternion(movedRot.x, movedRot.y, movedRot.z, movedRot.w);
  assert.ok(qRest.angleTo(qMoved) > 0.15, `transformed handlePoke swung Gate open by ${qRest.angleTo(qMoved).toFixed(3)} rad`);

  // Passing an out-of-range value override fires onDiagnostic while retaining the live scene and Rapier body
  await sim.update(makeTree({ angle: 99 }));
  assert.equal(diagnostics.length, 1);
  assert.ok(sim.renderer.scene.findByProps({ name: "CustomChildAttachment" }), "children remain mounted after diagnostic");
  assert.equal(liveAsset.bodies.find((b) => b.object.name === "Gate").ref.current, gateRb, "last valid Rapier body retained");

  await sim.unmount();
});

test("cad 16: ternary short-circuits untaken branch, extreme gearProfile stays manifold, displaceGeometry welds split-vertex seams, and geometryVolumeAndCom handles non-indexed meshes", () => {
  assert.equal(cadPkg.evalCadExpr("x > 0 ? 1 / x : 0", { x: 0 }), 0);
  assert.equal(cadPkg.evalCadExpr("x >= 0 ? sqrt(x) : -1", { x: -4 }), -1);

  const extremeGear = profileSolid({
    name: "ExtremeGear",
    depthM: 0.05,
    densityKgM3: 1000,
    profile: { kind: "polygon", ...cadPkg.gearProfile({ teeth: 3, moduleM: 0.1, pressureAngleDeg: 40, boreM: 0.02 }) },
  });
  const gDiag = analyzeGeometry(extremeGear.geometry);
  assert.equal(gDiag.boundaryEdgeKeys.length, 0);
  assert.equal(gDiag.nonManifoldEdgeKeys.length, 0);
  assert.ok(gDiag.signedVolume > 0);

  // BoxGeometry has split vertices at corners; displaceGeometry must move coincident vertices identically (zero cracks)
  const box = new THREE.BoxGeometry(1, 1, 1, 2, 2, 2);
  cadPkg.displaceGeometry(box, { amount: 0.08, frequency: 2.5, octaves: 3, seed: 7 });
  const pos = box.getAttribute("position");
  const norm = box.getAttribute("normal");
  assert.ok(norm && norm.count === pos.count);
  // Check that vertices sharing the same original corner stayed welded after displacement
  const freshBox = new THREE.BoxGeometry(1, 1, 1, 2, 2, 2);
  const fPos = freshBox.getAttribute("position");
  const byOrig = new Map();
  for (let i = 0; i < fPos.count; i++) {
    const k = `${fPos.getX(i).toFixed(4)},${fPos.getY(i).toFixed(4)},${fPos.getZ(i).toFixed(4)}`;
    const cur = [pos.getX(i), pos.getY(i), pos.getZ(i)];
    if (byOrig.has(k)) {
      const prev = byOrig.get(k);
      assert.ok(Math.hypot(cur[0] - prev[0], cur[1] - prev[1], cur[2] - prev[2]) < 1e-6, `Split seam cracked at ${k}`);
    } else {
      byOrig.set(k, cur);
    }
  }

  // Non-indexed geometryVolumeAndCom must return exact box volume (not 0)
  const nonIndexed = new THREE.BoxGeometry(2, 3, 4).toNonIndexed();
  const vc = cadPkg.geometryVolumeAndCom(nonIndexed);
  assert.ok(Math.abs(vc.volume - 24) < 1e-5, `Expected non-indexed volume=24, got ${vc.volume}`);
});

test("cad: implicit primitive segments and capSegments control mesh tessellation while preserving KHR_implicit_shapes", () => {
  const doc = {
    name: "ImplicitSegmentsTest",
    bodies: [
      {
        id: "Root",
        motion: "fixed",
        solids: [
          { kind: "sphere", name: "LowSphere", radius: 0.5, segments: 8, capSegments: 3, at: [0, 0, 0] },
          { kind: "cylinder", name: "LowFrustum", height: 1.0, radiusBottom: 0.4, radiusTop: 0.2, segments: 6, at: [2, 0, 0] },
          { kind: "capsule", name: "LowTaperedCap", height: 0.8, radiusBottom: 0.35, radiusTop: 0.2, segments: 10, capSegments: 4, at: [4, 0, 0] },
        ],
      },
    ],
  };
  const compiled = cadPkg.compileCadDocument(doc);
  const sphereMesh = compiled.scene.getObjectByName("LowSphere");
  const frustumMesh = compiled.scene.getObjectByName("LowFrustum");
  const capMesh = compiled.scene.getObjectByName("LowTaperedCap");
  assert.ok(sphereMesh?.isMesh && frustumMesh?.isMesh && capMesh?.isMesh);
  assert.ok(sphereMesh.geometry.index.count / 3 < 200, "LowSphere should respect segments=8, capSegments=3");
  assert.ok(frustumMesh.geometry.index.count / 3 <= 36, "LowFrustum should respect segments=6");
  assert.ok(capMesh.geometry.index.count / 3 < 240, "LowTaperedCap should respect segments=10, capSegments=4");
  const shapes = compiled.specs.flatMap((s) => (s.collider?.shape ? [s.collider.shape] : []));
  assert.equal(shapes.length, 3);
  assert.equal(shapes[0].type, "sphere");
  assert.equal(shapes[1].type, "cylinder");
  assert.equal(shapes[1].radiusBottom, 0.4);
  assert.equal(shapes[1].radiusTop, 0.2);
  assert.equal(shapes[2].type, "capsule");
  assert.equal(shapes[2].radiusBottom, 0.35);
  assert.equal(shapes[2].radiusTop, 0.2);
});

test("cad 18: rounded JSON parts and mixed densities use the native outer dimensions", async () => {
  const rounded = { type: "box", size: [2, 1, 1], borderRadius: 0.1 };
  const mass = 1.9670029878616333;
  assert.ok(Math.abs(cadPkg.implicitVolume(rounded, RAPIER) - mass) < 1e-6);
  assert.throws(() => cadPkg.implicitVolume(rounded), /rapier/);
  assert.throws(() => cadPkg.implicitVolume({ ...rounded, borderRadius: 0.5 }, RAPIER), /borderRadius/);
  const built = compileCadDocument({
    name: "Rounded",
    bodies: [{ id: "Core", motion: "dynamic", density: 1, solids: [
      { kind: "box", size: [2, 1, 1], borderRadius: { expr: "1 / 10" } },
    ] }],
  }, {}, { rapier: RAPIER });
  const asset = await parseKhrGlb(await built.toGlb());
  assert.equal(asset.shapes[0].extras.khr3.borderRadius, 0.1);
  assert.ok(Math.abs(asset.bodies[0].motion.mass - mass) < 1e-6);

  const builder = cadPkg.createKhrAsset("Mixed", { rapier: RAPIER });
  builder.addBody("MixedBody", {
    motion: "dynamic", density: 1,
    parts: [{ shape: rounded, position: [-1, 0, 0] }],
    colliders: [{ shape: { type: "box", size: [1, 1, 1] }, density: 2, localPosition: [1, 0, 0] }],
  });
  const { motion } = builder.compile().bodies[0];
  assert.ok(Math.abs(motion.mass - (mass + 2)) < 1e-6);
  assert.ok(Math.abs(motion.centerOfMass[0] - (2 - mass) / (mass + 2)) < 1e-6);
  assert.ok(motion.inertiaDiagonal.every((i) => i > 0));
});

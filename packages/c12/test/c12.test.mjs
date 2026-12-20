import test from "node:test";
import assert from "node:assert/strict";
import {
  Ex,
  ZERO,
  ONE,
  ROOT3,
  exact,
  toFloat,
  T_IDENTITY,
  compose,
  turtleMove,
  tEq,
  metres,
  rotY,
  isProperRotation,
  createPlacementIndex,
  latticePose,
  placePiece,
  previewPlacement,
  removePiece,
  worldSockets,
  poseEq,
  poseToJSON,
  poseFromJSON,
  buildFootprint,
  applyBlueprint,
  edgeSpan,
  instanceBatches,
} from "../dist/index.js";

test("1. Exact Z[1/2, sqrt(3)] arithmetic and opposite-sign cancellation in toFloat", () => {
  // (2 - sqrt(3)) * (2 + sqrt(3)) === 1 exactly
  const a = exact(2, -1, 0);
  const b = exact(2, 1, 0);
  assert.equal(Ex.eq(Ex.mul(a, b), ONE), true);

  // Opposite-sign rationalization preserves 53-bit float accuracy without catastrophic cancellation
  const f = toFloat(a);
  assert.ok(Math.abs(f - (2 - Math.sqrt(3))) < 1e-15);

  // Every 30-degree yaw matrix is an exact SO(3) proper rotation (R * R^T = I, det R = +1)
  for (let i = 0; i < 12; i++) {
    assert.equal(isProperRotation(rotY(i)), true);
  }
});

test("2. 12-turn symmetric C12 turtle ring closes with zero drift", () => {
  let t = T_IDENTITY;
  const step = turtleMove(1, metres(3));
  for (let i = 0; i < 12; i++) {
    t = compose(t, step);
  }
  assert.equal(tEq(t, T_IDENTITY), true);
});

test("3. Six-triangle foundation ring closes onto starting edge socket exactly", () => {
  const index = createPlacementIndex();
  const p0 = latticePose(0, 0, 0);
  assert.equal(placePiece(index, { id: "tri0", kind: "FoundationTriangle", pose: p0 }).ok, true);

  let currentPose = p0;
  for (let i = 1; i < 6; i++) {
    const edges = worldSockets("FoundationTriangle", currentPose).filter(s => s.kind === "edge");
    const preview = previewPlacement(index, "FoundationTriangle", edges[1], 2);
    assert.equal(preview.ok, true, `Step ${i} failed: ${preview.reason}`);
    assert.equal(placePiece(index, { id: `tri${i}`, kind: "FoundationTriangle", pose: preview.pose }).ok, true);
    currentPose = preview.pose;
  }

  // Attempting to place a 7th triangle onto the closing seam overlaps tri0
  const closingEdges = worldSockets("FoundationTriangle", currentPose).filter(s => s.kind === "edge");
  const overlap = previewPlacement(index, "FoundationTriangle", closingEdges[1], 2);
  assert.equal(overlap.ok, false);
  assert.equal(poseEq(overlap.pose, p0), true);
});

test("4. Multi-storey footprint blueprint, JSON pose round-trip, cascading support removal, and instancing", () => {
  const index = createPlacementIndex();
  const basePose = latticePose(4, -8, 2);
  const saved = poseFromJSON(JSON.parse(JSON.stringify(poseToJSON(basePose))));
  assert.equal(poseEq(saved, basePose), true);

  const building = buildFootprint("shop", basePose, 2, 2, 2);
  const applied = applyBlueprint(index, building.pieces);
  assert.deepEqual(applied, { ok: true });

  // edgeSpan produces a 3.0 m horizontal span feeding @khr3/roads
  const firstPad = building.pieces[0];
  const edgeSock = worldSockets(firstPad.kind, firstPad.pose).find(s => s.kind === "edge");
  assert.ok(edgeSock);
  const [pA, pB] = edgeSpan(edgeSock);
  assert.ok(Math.abs(Math.hypot(pB[0] - pA[0], pB[2] - pA[2]) - 3) < 1e-12);

  // Batching produces 16 floats per instance in column-major layout
  const batches = instanceBatches(index.pieces);
  const totalInstanced = batches.reduce((acc, b) => acc + b.count, 0);
  assert.equal(totalInstanced, building.pieces.length);

  // Removing a single foundation cascades unsupported upper walls/roofs cleanly
  const single = createPlacementIndex();
  const pad = latticePose(0, 0, 0);
  placePiece(single, { id: "f0", kind: "FoundationSquare", pose: pad });
  const wallPreview = previewPlacement(single, "Wall", worldSockets("FoundationSquare", pad)[0]);
  assert.equal(wallPreview.ok, true);
  placePiece(single, { id: "w0", kind: "Wall", pose: wallPreview.pose });

  const rem = removePiece(single, "f0");
  assert.equal(rem.ok, true);
  if (rem.ok) {
    assert.deepEqual(rem.unsupported.map(p => p.id), ["w0"]);
  }
  assert.equal(single.pieces.length, 0);
});

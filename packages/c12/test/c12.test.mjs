import test from "node:test";
import assert from "node:assert/strict";
import {
  Ex,
  ZERO,
  ONE,
  ROOT3,
  HALF_STORY,
  STORY,
  exact,
  toFloat,
  vec,
  T_IDENTITY,
  compose,
  turtleMove,
  tEq,
  meters,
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
  createSite,
  plantBuilding,
  placeInSite,
  removeFromSite,
  snapRay,
  siteInstanceBatches,
  checkFoundationSkirtTerrain,
} from "../dist/index.js";

test("1. Exact Z[1/2, sqrt(3)] arithmetic and opposite-sign cancellation in toFloat", () => {
  const a = exact(2, -1, 0);
  const b = exact(2, 1, 0);
  assert.equal(Ex.eq(Ex.mul(a, b), ONE), true);

  const f = toFloat(a);
  assert.ok(Math.abs(f - (2 - Math.sqrt(3))) < 1e-15);

  for (let i = 0; i < 12; i++) {
    assert.equal(isProperRotation(rotY(i)), true);
  }
});

test("2. 12-turn symmetric C12 turtle ring closes with zero drift", () => {
  let t = T_IDENTITY;
  const step = turtleMove(1, meters(3));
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

  const closingEdges = worldSockets("FoundationTriangle", currentPose).filter(s => s.kind === "edge");
  const overlap = previewPlacement(index, "FoundationTriangle", closingEdges[1], 2);
  assert.equal(overlap.ok, false);
  assert.equal(poseEq(overlap.pose, p0), true);
});

test("4. Multi-story footprint blueprint, JSON pose round-trip, cascading support removal, and instancing", () => {
  const index = createPlacementIndex();
  const basePose = latticePose(4, -8, 2);
  const saved = poseFromJSON(JSON.parse(JSON.stringify(poseToJSON(basePose))));
  assert.equal(poseEq(saved, basePose), true);

  const building = buildFootprint("shop", basePose, 2, 2, 2);
  const applied = applyBlueprint(index, building.pieces);
  assert.deepEqual(applied, { ok: true });

  const firstPad = building.pieces[0];
  const edgeSock = worldSockets(firstPad.kind, firstPad.pose).find(s => s.kind === "edge");
  assert.ok(edgeSock);
  const [pA, pB] = edgeSpan(edgeSock);
  assert.ok(Math.abs(Math.hypot(pB[0] - pA[0], pB[2] - pA[2]) - 3) < 1e-12);

  const batches = instanceBatches(index.pieces);
  const totalInstanced = batches.reduce((acc, b) => acc + b.count, 0);
  assert.equal(totalInstanced, building.pieces.length);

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

test("5. Rust HalfWall vertical stacking, split-level 1.5 m shelf, edge-span overlap rejection, and RoofSlope + RoofGable", () => {
  const index = createPlacementIndex();
  const pad = latticePose(0, 0, 0);
  assert.equal(placePiece(index, { id: "f0", kind: "FoundationSquare", pose: pad }).ok, true);

  const edge0 = worldSockets("FoundationSquare", pad)[0];
  const edge1 = worldSockets("FoundationSquare", pad)[1];

  // Lower HalfWall [0, 1.5 m)
  const hw0 = previewPlacement(index, "HalfWall", edge0, 0);
  assert.equal(hw0.ok, true);
  placePiece(index, { id: "hw0", kind: "HalfWall", pose: hw0.pose });

  // Full Wall [0, 3.0 m) on the SAME edge must fail vertical overlap
  assert.equal(previewPlacement(index, "Wall", edge0, 0).ok, false);

  // Split-level Floor shelf at y = 1.5 m supported by hw0's top edge
  const halfShelfPose = { pos: vec(ZERO, HALF_STORY, ZERO), yaw: 0 };
  assert.equal(placePiece(index, { id: "shelf", kind: "Floor", pose: halfShelfPose }).ok, true);

  // Upper HalfWall [1.5 m, 3.0 m) stacked onto hw0's upper socket
  const hw0UpperSock = worldSockets("HalfWall", hw0.pose)[0];
  const hw1 = previewPlacement(index, "HalfWall", hw0UpperSock, 0);
  assert.equal(hw1.ok, true);
  placePiece(index, { id: "hw1", kind: "HalfWall", pose: hw1.pose });

  // RoofSlope at y = 3.0 m supported by stacked HalfWalls (1.5 m + 1.5 m = 3.0 m)
  const padTopSock = worldSockets("FoundationSquare", pad).find(s => s.kind === "top");
  assert.ok(padTopSock);
  const roof = previewPlacement(index, "RoofSlope", padTopSock, 1);
  assert.equal(roof.ok, true);
  placePiece(index, { id: "rs0", kind: "RoofSlope", pose: roof.pose });

  // Full wall on edge1 + RoofGable at y = 3.0 m on top of that wall
  const wSide = previewPlacement(index, "Wall", edge1, 0);
  assert.equal(wSide.ok, true);
  placePiece(index, { id: "wSide", kind: "Wall", pose: wSide.pose });
  const wSideTop = worldSockets("Wall", wSide.pose)[0];
  const gable = previewPlacement(index, "RoofGable", wSideTop, 0);
  assert.equal(gable.ok, true);
  placePiece(index, { id: "g0", kind: "RoofGable", pose: gable.pose });
});

test("6. Interchangeable WindowWall/WindowLeaf, WallFrame/GarageDoor/DoubleDoor, and square + triangle LadderHatches", () => {
  const index = createPlacementIndex();
  const sqPad = latticePose(0, 0, 0);
  placePiece(index, { id: "sq0", kind: "FoundationSquare", pose: sqPad });
  const sqEdges = worldSockets("FoundationSquare", sqPad).filter(s => s.kind === "edge");

  // Snap triangle foundation onto edge 2
  const triPrev = previewPlacement(index, "FoundationTriangle", sqEdges[2], 0);
  assert.equal(triPrev.ok, true);
  placePiece(index, { id: "tri0", kind: "FoundationTriangle", pose: triPrev.pose });

  // WindowWall + WindowLeaf on edge 0
  const ww = previewPlacement(index, "WindowWall", sqEdges[0], 0);
  assert.equal(ww.ok, true);
  placePiece(index, { id: "ww0", kind: "WindowWall", pose: ww.pose });
  const wwInsertSock = worldSockets("WindowWall", ww.pose)[0];
  const wl = previewPlacement(index, "WindowLeaf", wwInsertSock, 1);
  assert.equal(wl.ok, true);
  placePiece(index, { id: "wl0", kind: "WindowLeaf", pose: wl.pose });
  // Duplicate WindowLeaf blocked
  assert.equal(previewPlacement(index, "WindowLeaf", wwInsertSock, 0).ok, false);

  // WallFrame + GarageDoor on edge 1 (blocks DoubleDoor while GarageDoor occupies frame)
  const wf = previewPlacement(index, "WallFrame", sqEdges[1], 0);
  assert.equal(wf.ok, true);
  placePiece(index, { id: "wf0", kind: "WallFrame", pose: wf.pose });
  const wfInsertSock = worldSockets("WallFrame", wf.pose)[0];
  const gd = previewPlacement(index, "GarageDoor", wfInsertSock, 0);
  assert.equal(gd.ok, true);
  placePiece(index, { id: "gd0", kind: "GarageDoor", pose: gd.pose });
  assert.equal(previewPlacement(index, "DoubleDoor", wfInsertSock, 0).ok, false);

  // Shared wall on edge 2 supports BOTH FloorFrame (square) and FloorTriangleFrame (triangle)
  const sharedWall = previewPlacement(index, "Wall", sqEdges[2], 0);
  assert.equal(sharedWall.ok, true);
  placePiece(index, { id: "wShared", kind: "Wall", pose: sharedWall.pose });

  const sqTop = worldSockets("FoundationSquare", sqPad).find(s => s.kind === "top");
  const ff = previewPlacement(index, "FloorFrame", sqTop, 0);
  assert.equal(ff.ok, true);
  placePiece(index, { id: "ff0", kind: "FloorFrame", pose: ff.pose });
  const ffHatchSock = worldSockets("FloorFrame", ff.pose).find(s => s.kind === "top" && Ex.eq(s.mid.y, STORY));
  assert.ok(ffHatchSock);
  const lh = previewPlacement(index, "LadderHatch", ffHatchSock, 1);
  assert.equal(lh.ok, true);
  placePiece(index, { id: "lh0", kind: "LadderHatch", pose: lh.pose });

  const triTop = worldSockets("FoundationTriangle", triPrev.pose).find(s => s.kind === "top");
  const ftf = previewPlacement(index, "FloorTriangleFrame", triTop, 0);
  assert.equal(ftf.ok, true);
  placePiece(index, { id: "ftf0", kind: "FloorTriangleFrame", pose: ftf.pose });
  const ftfHatchSock = worldSockets("FloorTriangleFrame", ftf.pose).find(s => s.kind === "top" && Ex.eq(s.mid.y, STORY));
  assert.ok(ftfHatchSock);
  const lht = previewPlacement(index, "LadderHatchTriangle", ftfHatchSock, 1);
  assert.equal(lht.ok, true);
  placePiece(index, { id: "lht0", kind: "LadderHatchTriangle", pose: lht.pose });

  // Removing WallFrame cascades GarageDoor cleanly
  const rem = removePiece(index, "wf0");
  assert.equal(rem.ok, true);
  if (rem.ok) {
    assert.deepEqual(rem.unsupported.map(p => p.id), ["gd0"]);
  }
});

test("7. Continuous SE(3)-rooted C12Site: plant at 17 degrees anywhere, zero-drift local ring, cross-building SAT", () => {
  const site = createSite();
  const yaw17 = (17 * Math.PI) / 180;
  const planted = plantBuilding(site, "baseA", "tri0", "FoundationTriangle", [17.34, 4.2, -83.9], yaw17);
  assert.equal(planted.ok, true);
  if (!planted.ok) return;

  // Close a 6-triangle ring inside the 17-degree rotated building with zero drift
  let cur = latticePose(0, 0, 0);
  for (let i = 1; i < 6; i++) {
    const edges = worldSockets("FoundationTriangle", cur).filter(s => s.kind === "edge");
    const prev = previewPlacement(planted.building.index, "FoundationTriangle", edges[1], 2);
    assert.equal(prev.ok, true);
    assert.equal(placeInSite(site, "baseA", { id: `tri${i}`, kind: "FoundationTriangle", pose: prev.pose }).ok, true);
    cur = prev.pose;
  }

  // Attempting to plant a second independent building at 41 degrees overlapping baseA fails cross-building 2D SAT
  const yaw41 = (41 * Math.PI) / 180;
  const overlapPlant = plantBuilding(site, "baseB", "sq0", "FoundationSquare", [18.1, 4.2, -83.5], yaw41);
  assert.equal(overlapPlant.ok, false);

  // Planting 10 m away succeeds cleanly
  const farPlant = plantBuilding(site, "baseB", "sq0", "FoundationSquare", [28.0, 4.2, -83.9], yaw41);
  assert.equal(farPlant.ok, true);

  const batches = siteInstanceBatches(site);
  assert.equal(batches.reduce((n, b) => n + b.count, 0), 7);

  removeFromSite(site, "baseB", "sq0");
  assert.equal(site.buildings.has("baseB"), false);
});

test("8. snapRay magnetic cursor picker, camera-side wall facing, hysteresis lock, and deep-skirt terrain check", () => {
  const site = createSite();
  // Mild hillside z * 0.12 (12% grade): 3 m pad has 0.36 m relief — well within [yMin, yMin + 3.0] deep skirt, zero heightfield chopping
  const hillTerrain = (_x, z) => z * 0.12;

  // Free-plant FoundationSquare via snapRay on open terrain at 23 degrees continuous player heading
  const yaw23 = (23 * Math.PI) / 180;
  const freeSnap = snapRay(site, [0, 2.2, -4], [0, -0.45, 0.89], "FoundationSquare", {
    groundHit: [0, hillTerrain(0, 0), 0],
    playerYawRad: yaw23,
    sampleTerrainHeight: hillTerrain,
  });
  assert.equal(freeSnap.mode, "free");
  assert.equal(freeSnap.ok, true);
  if (freeSnap.mode !== "free") return;

  assert.equal(
    plantBuilding(site, "b0", "f0", "FoundationSquare", freeSnap.origin, freeSnap.yawRad, hillTerrain).ok,
    true,
  );

  // Steep cliff drop (5 m over 3 m) fails deep-skirt terrain check when bottom sticks out, and completely buried top fails too
  const sqPoly = [[-1.5, -1.5], [1.5, -1.5], [1.5, 1.5], [-1.5, 1.5]];
  const cliffCheck = checkFoundationSkirtTerrain(sqPoly, 1.0, (_x, z) => z * 2.5);
  assert.equal(cliffCheck.ok, false);
  const buriedCheck = checkFoundationSkirtTerrain(sqPoly, -0.5, () => 0.0);
  assert.equal(buriedCheck.ok, false);
  const flushCheck = checkFoundationSkirtTerrain(sqPoly, 0.0, () => 0.0);
  assert.equal(flushCheck.ok, true);
  // Uphill dirt lapping inside half the floor (pumpkin dirt!) is valid as long as downhill top sticks out and bottom stays buried
  const hillsidePartialDirt = checkFoundationSkirtTerrain(sqPoly, 0.0, (_x, z) => z * 0.4);
  assert.equal(hillsidePartialDirt.ok, true);

  // Magnetic wall snap: camera standing on -Z side looking toward the foundation's south/near edge
  const camOrigin = [Math.sin(yaw23) * -4.0, 2.0, Math.cos(yaw23) * -4.0];
  const targetEdgeWorld = [Math.sin(yaw23) * -1.5, freeSnap.origin[1], Math.cos(yaw23) * -1.5];
  const rayDir = [
    targetEdgeWorld[0] - camOrigin[0],
    targetEdgeWorld[1] - camOrigin[1],
    targetEdgeWorld[2] - camOrigin[2],
  ];
  const wallSnap = snapRay(site, camOrigin, rayDir, "Wall");
  assert.equal(wallSnap.mode, "socket");
  assert.equal(wallSnap.ok, true);
  if (wallSnap.mode !== "socket") return;

  // Wall auto-orients to face the player camera (yaw 6 in local frame); turn=1 flips it 180 degrees to yaw 0
  assert.equal(wallSnap.pose.yaw, 6);
  const flippedSnap = snapRay(site, camOrigin, rayDir, "Wall", { turn: 1 });
  assert.equal(flippedSnap.mode, "socket");
  if (flippedSnap.mode === "socket") {
    assert.equal(flippedSnap.pose.yaw, 0);
  }

  // Hysteresis keeps the locked socket selected when the ray drifts slightly toward an adjacent corner
  const nudgedDir = [rayDir[0] + 0.18, rayDir[1], rayDir[2]];
  const lockedSnap = snapRay(site, camOrigin, nudgedDir, "Wall", {
    lockedSocketKey: wallSnap.socketKey,
    hysteresisMeters: 0.35,
  });
  assert.equal(lockedSnap.mode, "socket");
  if (lockedSnap.mode === "socket") {
    assert.equal(lockedSnap.socketKey, wallSnap.socketKey);
  }

  // Pitching camera up past freePlantReach lifts root foundation deckY cleanly within [yMin, yMin + 3.0]
  const pitchedSite = createSite();
  const pitchedFree = snapRay(pitchedSite, [0, 1.8, -4.5], [0, 0.25, 0.968], "FoundationSquare", {
    sampleTerrainHeight: () => 0.0,
    freePlantReach: 4.5,
  });
  assert.equal(pitchedFree.mode, "free");
  assert.equal(pitchedFree.ok, true);
  if (pitchedFree.mode === "free") {
    assert.ok(pitchedFree.origin[1] > 1.8 && pitchedFree.origin[1] <= 3.0);
  }
});

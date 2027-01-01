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
  canPlace,
  latticePose,
  placePiece,
  previewPlacement,
  removePiece,
  worldSockets,
  poseEq,
  poseToJSON,
  poseFromJSON,
  buildFootprint,
  buildHouseBlueprint,
  applyBlueprint,
  edgeSpan,
  instanceBatches,
  structuralInstanceBatches,
  isAperturePieceKind,
  isStructuralPieceKind,
  createSite,
  plantBuilding,
  placeInSite,
  removeFromSite,
  snapRay,
  siteInstanceBatches,
  siteStructuralBatches,
  siteApertureEntities,
  checkFoundationSkirtTerrain,
  solveFoundationDeckY,
  poseFromYaw,
  obbsOverlap3D,
  createBuildingInterior,
  mountAperture,
  canPlaceFurnishing,
  placeFurnishing,
  furnishBuilding,
  resolveConditionalPieces,
  previewConditionalDelta,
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
  assert.equal(building.pieces.every(p => isStructuralPieceKind(p.kind)), true);
  assert.equal(building.apertures.length, 1);
  assert.equal(building.apertures[0].kind, "DoorLeaf");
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

test("9. Pure { solid, clearance } query rejects 1.44 -> 1.60 m height under 1.50 m HalfWall ceiling and 0.48 -> 0.56 m in 0.52 m cubby", () => {
  // Build a 2-bay room: left bay (x = 0) has a 1.50 m HalfWall split-level ceiling; right bay (x = 3 m) has full 3.00 m ceiling!
  const splitIdx = createPlacementIndex();
  const leftPad = latticePose(0, 0, 0);
  const rightPad = latticePose(12, 0, 0);
  placePiece(splitIdx, { id: "fL", kind: "FoundationSquare", pose: leftPad });
  placePiece(splitIdx, { id: "fR", kind: "FoundationSquare", pose: rightPad });

  // Outer enclosure walls + HalfWall supporting a 1.50 m split-level Floor ceiling over leftPad
  const lEdges = worldSockets("FoundationSquare", leftPad).filter(s => s.kind === "edge");
  const rEdges = worldSockets("FoundationSquare", rightPad).filter(s => s.kind === "edge");
  placePiece(splitIdx, { id: "hwBackL", kind: "HalfWall", pose: { pos: lEdges[2].mid, yaw: lEdges[2].yaw } });
  const hwSock = worldSockets("HalfWall", { pos: lEdges[2].mid, yaw: lEdges[2].yaw })[0];
  placePiece(splitIdx, { id: "hwUpperBackL", kind: "HalfWall", pose: { pos: hwSock.mid, yaw: hwSock.yaw } });
  placePiece(splitIdx, { id: "wLeft", kind: "Wall", pose: { pos: lEdges[3].mid, yaw: lEdges[3].yaw } });
  placePiece(splitIdx, { id: "dwFrontL", kind: "Doorway", pose: { pos: lEdges[0].mid, yaw: lEdges[0].yaw } });
  placePiece(splitIdx, { id: "wBackR", kind: "Wall", pose: { pos: rEdges[2].mid, yaw: rEdges[2].yaw } });
  placePiece(splitIdx, { id: "wRight", kind: "Wall", pose: { pos: rEdges[1].mid, yaw: rEdges[1].yaw } });
  placePiece(splitIdx, { id: "wFrontR", kind: "Wall", pose: { pos: rEdges[0].mid, yaw: rEdges[0].yaw } });

  // 1.50 m HalfWall ceiling slab over leftPad (x = 0), full 3.00 m Roof over both
  placePiece(splitIdx, { id: "halfCeilingL", kind: "Floor", pose: { pos: vec(ZERO, HALF_STORY, ZERO), yaw: 0 } });
  placePiece(splitIdx, { id: "roofL", kind: "Roof", pose: { pos: vec(ZERO, STORY, ZERO), yaw: 0 } });
  placePiece(splitIdx, { id: "roofR", kind: "Roof", pose: { pos: vec(meters(3), STORY, ZERO), yaw: 0 } });

  const splitInterior = createBuildingInterior(splitIdx);

  // 1.44 m tall closed unit whose lid/top opens to 1.60 m total height
  const tallUnit144to160 = {
    id: "unit_144_160",
    preferredAnchor: "wall",
    solid: [{ center: [0, 0.72, 0], size: [0.60, 1.44, 0.50] }],
    clearance: [{ center: [0, 1.52, 0], size: [0.60, 0.16, 0.50] }], // extends total height to 1.60 m!
  };

  // Under the 1.50 m HalfWall ceiling (x = 0), 1.44 m solid clears (< 1.46 m), 1.60 m clearance collides!
  const underHalfWall = canPlaceFurnishing(splitInterior, tallUnit144to160, poseFromYaw([0, 0, -1.0], 0));
  assert.equal(underHalfWall.ok, false);
  if (!underHalfWall.ok) {
    assert.equal(underHalfWall.blockerKind, "structure");
    assert.equal(underHalfWall.blockerId, "halfCeilingL");
    assert.equal(underHalfWall.clearanceConflict, true);
  }

  // Auto-furnisher using the exact same query rejects the 1.50 m HalfWall bay and places it in the 3.00 m bay (x > 1.5 m)!
  const splitFurnished = furnishBuilding(splitInterior, {
    seed: 11,
    roomZones: [{ zone: "main", weight: 1 }],
    catalog: { unit_144_160: tallUnit144to160 },
    loadouts: { main: [{ item: "unit_144_160", count: [1, 1], anchor: "wall" }] },
  });
  assert.equal(splitFurnished.placed.length, 1);
  assert.ok(splitFurnished.placed[0].pose.position[0] > 1.5, "Must place 1.60 m clearance unit in full-height 3.00 m bay, never under 1.50 m HalfWall ceiling");

  // Also verify 0.48 m -> 0.56 m hosted surface unit vs 0.52 m cubby in a multi-room gabled house
  const house = buildHouseBlueprint("cottage", latticePose(0, 0, 0), 2, 2, { stories: 1, roof: "gable" });
  assert.equal(house.pieces.some(p => isAperturePieceKind(p.kind)), false);
  const hIdx = createPlacementIndex();
  assert.deepEqual(applyBlueprint(hIdx, house.pieces), { ok: true });
  assert.equal(structuralInstanceBatches(hIdx.pieces).some(b => isAperturePieceKind(b.kind)), false);

  const interior = createBuildingInterior(hIdx, house.apertures);
  const shelfSpec = {
    id: "cubby_rack",
    solid: [
      { center: [0, 0.05, 0], size: [0.90, 0.10, 0.46] },
      { center: [-0.43, 0.36, 0], size: [0.04, 0.52, 0.46] },
      { center: [0.43, 0.36, 0], size: [0.04, 0.52, 0.46] },
      { center: [0, 0.63, 0], size: [0.90, 0.02, 0.46] }, // 0.52 m above y = 0.10!
    ],
    surfaces: [
      { name: "cubby_052", y: 0.10, sizeXZ: [0.80, 0.44] },
      { name: "open_top", y: 0.64, sizeXZ: [0.88, 0.44] },
    ],
  };
  const compact048to056 = {
    id: "unit_048_056",
    solid: [{ center: [0, 0.24, 0], size: [0.44, 0.48, 0.36] }],
    clearance: [{ center: [0, 0.52, 0], size: [0.44, 0.08, 0.36] }], // total 0.56 m
  };

  assert.equal(placeFurnishing(interior, "rack_0", "cubby_rack", shelfSpec, poseFromYaw([-1.5, 0, -2.65], 0)).ok, true);
  const cubbyTry = canPlaceFurnishing(interior, compact048to056, poseFromYaw([-1.5, 0.10, -2.65], 0), {
    hostItemId: "rack_0",
    hostSurfaceName: "cubby_052",
  });
  assert.equal(cubbyTry.ok, false);
  if (!cubbyTry.ok) {
    assert.equal(cubbyTry.clearanceConflict, true);
  }
  const topTry = placeFurnishing(interior, "u0", "unit_048_056", compact048to056, poseFromYaw([-1.5, 0.64, -2.65], 0), {
    hostItemId: "rack_0",
    hostSurfaceName: "open_top",
  });
  assert.equal(topTry.ok, true);
});

test("10. Asymmetric clearance-vs-solid rule (0.33 m vs 0.45 m => max 0.45 m, not 0.78 m), airlock corner doors, and C12Site aperture separation", () => {
  const b = buildFootprint("hall", latticePose(0, 0, 0), 2, 2, 1);
  const idx = createPlacementIndex();
  assert.deepEqual(applyBlueprint(idx, b.pieces), { ok: true });
  const interior = createBuildingInterior(idx, b.apertures);

  // Unit A has +0.33 m front access clearance; Unit B has +0.45 m front access clearance facing Unit A
  const unitA = {
    id: "cabinet_033",
    solid: [{ center: [0, 0.45, 0], size: [1.20, 0.90, 0.60] }],
    clearance: [{ center: [0, 0.45, 0.465], size: [1.20, 0.90, 0.33] }], // reaches z = +0.63
  };
  const unitB = {
    id: "fixture_045",
    solid: [{ center: [0, 0.45, 0], size: [1.00, 0.90, 0.60] }],
    clearance: [{ center: [0, 0.45, 0.525], size: [1.00, 0.90, 0.45] }], // reaches local +Z = +0.75
  };

  // Place Unit B at z = 0 facing -Z (yaw = pi => solid spans z in [-0.30, +0.30], 0.45 m clearance reaches z = -0.75)
  assert.equal(placeFurnishing(interior, "b0", "fixture_045", unitB, poseFromYaw([-1.2, 0, 0.4], Math.PI)).ok, true);

  // Gap = 0.38 m between solid faces (< 0.45 m): Unit B's 0.45 m clearance hits Unit A's solid -> rejected!
  assert.equal(canPlaceFurnishing(interior, unitA, poseFromYaw([-1.2, 0, 0.4 - 0.60 - 0.38], 0)).ok, false);

  // Gap = 0.46 m between solid faces (> max(0.33, 0.45) = 0.45 m, even though < 0.33 + 0.45 = 0.78 m!): SUCCEEDS!
  assert.equal(canPlaceFurnishing(interior, unitA, poseFromYaw([-1.2, 0, 0.4 - 0.60 - 0.46], 0)).ok, true);

  // Two genuinely crossing corner DoubleDoors in a 1x1 WallFrame airlock coexist (verify their clearances REALLY overlap!),
  // while a solid block in either door's swing is rejected
  const airlockIdx = createPlacementIndex();
  const pad = latticePose(0, 0, 0);
  placePiece(airlockIdx, { id: "af0", kind: "FoundationSquare", pose: pad });
  const edges = worldSockets("FoundationSquare", pad).filter(s => s.kind === "edge");
  placePiece(airlockIdx, { id: "awf0", kind: "WallFrame", pose: { pos: edges[0].mid, yaw: edges[0].yaw } });
  placePiece(airlockIdx, { id: "awf1", kind: "WallFrame", pose: { pos: edges[1].mid, yaw: edges[1].yaw } });
  placePiece(airlockIdx, { id: "aw2", kind: "Wall", pose: { pos: edges[2].mid, yaw: edges[2].yaw } });
  placePiece(airlockIdx, { id: "aw3", kind: "Wall", pose: { pos: edges[3].mid, yaw: edges[3].yaw } });

  const airlock = createBuildingInterior(airlockIdx);
  const dd0 = mountAperture(airlock, { id: "add0", kind: "DoubleDoor", pose: { pos: edges[0].mid, yaw: edges[0].yaw } });
  const dd1 = mountAperture(airlock, { id: "add1", kind: "DoubleDoor", pose: { pos: edges[1].mid, yaw: edges[1].yaw } });
  assert.equal(dd0.ok, true);
  assert.equal(dd1.ok, true);
  // Prove the two clearance boxes genuinely cross in 3D space (not separated by an air gap)
  assert.equal(obbsOverlap3D(dd0.aperture.volume.clearanceBoxes[0], dd1.aperture.volume.clearanceBoxes[0]), true);

  const solidBlock = { id: "block", solid: [{ center: [0, 0.35, 0], size: [0.6, 0.7, 0.6] }] };
  assert.equal(canPlaceFurnishing(airlock, solidBlock, poseFromYaw([0, 0, 0.95], 0)).ok, false);
  assert.equal(canPlaceFurnishing(airlock, solidBlock, poseFromYaw([-0.9, 0, -0.9], 0)).ok, true);

  // C12Site separates siteStructuralBatches from siteApertureEntities
  const site = createSite();
  plantBuilding(site, "b1", "f0", "FoundationSquare", [0, 0, 0], 0);
  const dwSnap = snapRay(site, [0, 1.5, 4], [0, -0.2, -1], "Doorway");
  placeInSite(site, "b1", { id: "dw0", kind: "Doorway", pose: dwSnap.pose });
  const dlSnap = snapRay(site, [0, 1.2, 4], [0, -0.1, -1], "DoorLeaf");
  placeInSite(site, "b1", { id: "dl0", kind: "DoorLeaf", pose: dlSnap.pose });

  assert.equal(siteStructuralBatches(site).some(batch => batch.kind === "DoorLeaf"), false);
  assert.equal(siteApertureEntities(site).length, 1);
});

test("11. Uniform N x N C12Scale (4.0 x 4.0 m) scales triangle rings, skirts, site inheritance, and 2.0 m HalfWall clearance", () => {
  const triPose = latticePose(0, 0, 0);
  const triEdge = worldSockets("FoundationTriangle", triPose).find(s => s.kind === "edge");
  assert.ok(triEdge);
  const [a4, b4] = edgeSpan(triEdge, false, 4.0);
  assert.ok(Math.abs(Math.hypot(b4[0] - a4[0], b4[2] - a4[2]) - 4.0) < 1e-12);

  // checkFoundationSkirtTerrain & solveFoundationDeckY honor options.scale
  const sqPoly4 = [[-2, -2], [2, -2], [2, 2], [-2, 2]];
  assert.equal(checkFoundationSkirtTerrain(sqPoly4, 3.8, () => 0.0, { scale: 4.0 }).ok, true);
  assert.equal(checkFoundationSkirtTerrain(sqPoly4, 4.2, () => 0.0, { scale: 4.0 }).ok, false);
  assert.equal(solveFoundationDeckY(sqPoly4, 3.8, () => 0.0, { scale: 4.0 }), 3.8);

  // C12Site at uniform 4.0 m plants with 4.0 m foundation skirt and snaps 4.0 m modules
  const site4 = createSite(4.0);
  const planted = plantBuilding(site4, "b4", "f0", "FoundationSquare", [0, 3.8, 0], 0, () => 0.0);
  assert.equal(planted.ok, true, "3.8 m reveal fits inside uniform 4.0 m skirt");

  // BuildingRoot with omitted `scale` inherits `site.scale` across snapRay & batching
  const inheritedRoot = { id: "bInherit", origin: [20, 0, 0], yawRad: 0, index: createPlacementIndex([{ id: "f0", kind: "FoundationSquare", pose: latticePose(0, 0, 0) }]) };
  site4.buildings.set("bInherit", inheritedRoot);
  const nextPad = snapRay(site4, [0, 5.0, 7.0], [0, -0.35, -1], "FoundationSquare", {
    sampleTerrainHeight: () => 0.0,
  });
  assert.equal(nextPad.mode, "socket");
  assert.equal(nextPad.ok, true);
  if (nextPad.mode === "socket") {
    assert.ok(Math.abs(Math.hypot(nextPad.worldPose.position[0], nextPad.worldPose.position[2]) - 4.0) < 1e-9);
  }
  const inhSnap = snapRay(site4, [20, 2.0, 7.0], [0, -0.35, -1], "FoundationSquare");
  assert.equal(inhSnap.mode, "socket");
  assert.equal(inhSnap.ok, true);
  if (inhSnap.mode === "socket") {
    assert.ok(Math.abs(inhSnap.worldPose.position[2] - 4.0) < 1e-9);
  }

  // HalfWall ceiling scales to 0.5 * 4.0 = 2.00 m, so the 1.44 -> 1.60 m unit fits (unlike under 3.0 m's 1.50 m ceiling)
  const idx = createPlacementIndex();
  const pad = latticePose(0, 0, 0);
  placePiece(idx, { id: "f0", kind: "FoundationSquare", pose: pad });
  const e0 = worldSockets("FoundationSquare", pad)[0];
  placePiece(idx, { id: "hw0", kind: "HalfWall", pose: { pos: e0.mid, yaw: e0.yaw } });
  placePiece(idx, { id: "halfCeil", kind: "Floor", pose: { pos: vec(ZERO, HALF_STORY, ZERO), yaw: 0 } });

  const unit144to160 = {
    id: "unit_144_160",
    solid: [{ center: [0, 0.72, 0], size: [0.60, 1.44, 0.50] }],
    clearance: [{ center: [0, 1.52, 0], size: [0.60, 0.16, 0.50] }],
  };

  const int30 = createBuildingInterior(idx, [], 3.0);
  assert.equal(canPlaceFurnishing(int30, unit144to160, poseFromYaw([0, 0, 0], 0)).ok, false);

  const int40 = createBuildingInterior(idx, [], 4.0);
  assert.equal(canPlaceFurnishing(int40, unit144to160, poseFromYaw([0, 0, 0], 0)).ok, true);
});

test("12. Full-story 45-deg roofs, RoofTriangleSlope, ▲ ▽ ▲ auto-filled RoofTriangleInverted, conditional gables, and commutative Stairs+RoofSlope", () => {
  // 1. ▲ ▽ ▲ triangle roof row: placing two upright RoofTriangleSlopes automatically pops RoofTriangleInverted in ▽!
  const triIdx = createPlacementIndex();
  const t0 = latticePose(0, 0, 0);
  placePiece(triIdx, { id: "ft0", kind: "FoundationTriangle", pose: t0 });
  const t0Edges = worldSockets("FoundationTriangle", t0).filter(s => s.kind === "edge");
  // Snap inverted center triangle ▽ onto edge 1 (yaw 2), then second upright triangle ▲ onto ▽'s edge
  const invPrev = previewPlacement(triIdx, "FoundationTriangle", t0Edges[1], 1);
  assert.equal(invPrev.ok, true);
  placePiece(triIdx, { id: "ftInv", kind: "FoundationTriangle", pose: invPrev.pose });
  const invEdges = worldSockets("FoundationTriangle", invPrev.pose).filter(s => s.kind === "edge");
  // Pick the edge of ▽ that faces (+X, -Z) (yaw 4) to place the second upright ▲ shifted by +3 along X
  const rightEdge = invEdges.find(e => e.yaw === 4);
  assert.ok(rightEdge);
  const t2Prev = previewPlacement(triIdx, "FoundationTriangle", rightEdge, 2);
  assert.equal(t2Prev.ok, true);
  placePiece(triIdx, { id: "ft2", kind: "FoundationTriangle", pose: t2Prev.pose });

  // Supporting back walls at y = 0
  placePiece(triIdx, { id: "w0", kind: "Wall", pose: { pos: t0Edges[0].mid, yaw: t0Edges[0].yaw } });
  const t2Edges = worldSockets("FoundationTriangle", t2Prev.pose).filter(s => s.kind === "edge");
  placePiece(triIdx, { id: "w2", kind: "Wall", pose: { pos: t2Edges[0].mid, yaw: t2Edges[0].yaw } });

  // Place first RoofTriangleSlope ▲ on ft0
  const r0Pose = { pos: vec(t0.pos.x, STORY, t0.pos.z), yaw: 0 };
  assert.equal(placePiece(triIdx, { id: "rts0", kind: "RoofTriangleSlope", pose: r0Pose }).ok, true);
  assert.equal(resolveConditionalPieces(triIdx).length, 0);

  // Preview placing second RoofTriangleSlope ▲ on ft2 -> conditionalDelta signals RoofTriangleInverted popping in!
  const r2Pose = { pos: vec(t2Prev.pose.pos.x, STORY, t2Prev.pose.pos.z), yaw: 0 };
  const delta = previewConditionalDelta(triIdx, "RoofTriangleSlope", r2Pose);
  assert.equal(delta.added.length, 1);
  assert.equal(delta.added[0].kind, "RoofTriangleInverted");
  assert.equal(poseEq(delta.added[0].pose, { pos: vec(invPrev.pose.pos.x, STORY, invPrev.pose.pos.z), yaw: 6 }), true);

  assert.equal(placePiece(triIdx, { id: "rts2", kind: "RoofTriangleSlope", pose: r2Pose }).ok, true);
  const condAfter = resolveConditionalPieces(triIdx);
  assert.equal(condAfter.filter(c => c.kind === "RoofTriangleInverted").length, 1);

  // Removing rts2 automatically un-pops RoofTriangleInverted with zero orphan state!
  assert.equal(removePiece(triIdx, "rts2").ok, true);
  assert.equal(resolveConditionalPieces(triIdx).length, 0);

  // 1b. Two RoofSlopes flanking a 60-deg triangle wedge (Sq + ▽ + Sq) ALSO auto-fill RoofTriangleInverted
  // and suppress their side walls onto the filled triangle!
  const wedgeIdx = createPlacementIndex();
  const triWedge = latticePose(0, 0, 6); // ▽ pointing -Z (low apex at -Z, high ridge at +Z)
  placePiece(wedgeIdx, { id: "fw", kind: "FoundationTriangle", pose: triWedge });
  const wEdges = worldSockets("FoundationTriangle", triWedge).filter(s => s.kind === "edge");
  // Slanted edges of ▽ (yaw 6): yaw 8 (240 deg) and yaw 4 (120 deg)
  const eLeft = wEdges.find(e => e.yaw === 8);
  const eRight = wEdges.find(e => e.yaw === 4);
  assert.ok(eLeft && eRight);
  const sqLeft = previewPlacement(wedgeIdx, "FoundationSquare", eLeft, 0);
  const sqRight = previewPlacement(wedgeIdx, "FoundationSquare", eRight, 0);
  assert.equal(sqLeft.ok && sqRight.ok, true);
  placePiece(wedgeIdx, { id: "fsL", kind: "FoundationSquare", pose: sqLeft.pose });
  placePiece(wedgeIdx, { id: "fsR", kind: "FoundationSquare", pose: sqRight.pose });
  // Supporting walls under both squares
  const sqLEdges = worldSockets("FoundationSquare", sqLeft.pose).filter(s => s.kind === "edge");
  const sqREdges = worldSockets("FoundationSquare", sqRight.pose).filter(s => s.kind === "edge");
  placePiece(wedgeIdx, { id: "wsL", kind: "Wall", pose: { pos: sqLEdges[0].mid, yaw: sqLEdges[0].yaw } });
  placePiece(wedgeIdx, { id: "wsR", kind: "Wall", pose: { pos: sqREdges[0].mid, yaw: sqREdges[0].yaw } });
  // Place RoofSlope yaw 11 on left square and RoofSlope yaw 1 on right square -> both rise toward +Z ridge of ▽!
  assert.equal(placePiece(wedgeIdx, { id: "rsL", kind: "RoofSlope", pose: { pos: vec(sqLeft.pose.pos.x, STORY, sqLeft.pose.pos.z), yaw: 11 } }).ok, true);
  assert.equal(placePiece(wedgeIdx, { id: "rsR", kind: "RoofSlope", pose: { pos: vec(sqRight.pose.pos.x, STORY, sqRight.pose.pos.z), yaw: 1 } }).ok, true);
  const wedgeCond = resolveConditionalPieces(wedgeIdx);
  const wedgeInv = wedgeCond.filter(c => c.kind === "RoofTriangleInverted");
  assert.equal(wedgeInv.length, 1);
  assert.equal(poseEq(wedgeInv[0].pose, { pos: vec(triWedge.pos.x, STORY, triWedge.pos.z), yaw: 6 }), true);
  // Inner side walls facing the filled ▽ are suppressed; only outer side walls remain (1 right on rsL, 1 left on rsR)!
  assert.equal(wedgeCond.filter(c => c.kind === "RoofSideLeft" || c.kind === "RoofSideRight").length, 2);

  // 2. w = 4 multi-tier full-story gabled house auto-closes open gable ends with exact RoofSideLeft/RoofSideRight
  // and suppresses interior seams between adjacent RoofSlopes!
  const mansion = buildHouseBlueprint("mansion", latticePose(0, 0, 0), 4, 2, { stories: 1, roof: "gable" });
  const mIdx = createPlacementIndex();
  assert.deepEqual(applyBlueprint(mIdx, mansion.pieces), { ok: true });
  const mCond = resolveConditionalPieces(mIdx);
  // 4 roof columns (2 tiers x 2 sides), 2 rows deep => front row has 1 open side, back row has 1 open side = 8 outer side gables total (0 interior seams!)
  const leftSides = mCond.filter(c => c.kind === "RoofSideLeft");
  const rightSides = mCond.filter(c => c.kind === "RoofSideRight");
  assert.equal(leftSides.length, 4);
  assert.equal(rightSides.length, 4);

  // 3. Commutative Stairs + RoofSlope invariant (order-independent!):
  // Aligned yaw succeeds in BOTH orders; misaligned yaw fails in BOTH orders!
  for (const order of ["stairsFirst", "roofFirst"]) {
    const idx = createPlacementIndex();
    const p = latticePose(0, 0, 0);
    placePiece(idx, { id: "f0", kind: "FoundationSquare", pose: p });
    const es = worldSockets("FoundationSquare", p).filter(s => s.kind === "edge");
    // Supporting side wall on es[1] (+X edge) touches both aligned and misaligned roofs at y = STORY
    placePiece(idx, { id: "w0", kind: "Wall", pose: { pos: es[1].mid, yaw: es[1].yaw } });
    const stairPose = { pos: p.pos, yaw: 0 };
    const alignedRoof = { pos: vec(ZERO, STORY, ZERO), yaw: 0 };
    const misalignedRoof = { pos: vec(ZERO, STORY, ZERO), yaw: 6 };

    if (order === "stairsFirst") {
      assert.equal(placePiece(idx, { id: "st0", kind: "Stairs", pose: stairPose }).ok, true);
      assert.equal(canPlace(idx.pieces, "RoofSlope", misalignedRoof).ok, false);
      assert.equal(placePiece(idx, { id: "rs0", kind: "RoofSlope", pose: alignedRoof }).ok, true);
    } else {
      assert.equal(placePiece(idx, { id: "rs0", kind: "RoofSlope", pose: alignedRoof }).ok, true);
      assert.equal(canPlace(idx.pieces, "Stairs", { pos: p.pos, yaw: 6 }).ok, false);
      assert.equal(placePiece(idx, { id: "st0", kind: "Stairs", pose: stairPose }).ok, true);
    }
  }
});

test("13. Exact 3D triangular-prism collision, FloorFrame room cells, LowWall non-dividing, off-center furnishBuilding, and stairwell void rejection", () => {
  // Exact triangle prism: an object sitting OUTSIDE the slanted side of a FoundationTriangle/RoofTriangle
  // (where the old off-center rectangle stuck out) must NOT falsely collide with the triangle prism!
  const idx = createPlacementIndex();
  const sq = latticePose(0, 0, 0);
  placePiece(idx, { id: "sq0", kind: "FoundationSquare", pose: sq });
  const sqEdges = worldSockets("FoundationSquare", sq).filter(s => s.kind === "edge");
  const triPrev = previewPlacement(idx, "FoundationTriangle", sqEdges[0], 0); // snapped onto +Z edge of square
  placePiece(idx, { id: "tri0", kind: "FoundationTriangle", pose: triPrev.pose });
  placePiece(idx, { id: "wBack", kind: "Wall", pose: { pos: sqEdges[2].mid, yaw: sqEdges[2].yaw } });
  placePiece(idx, { id: "rTri", kind: "RoofTriangle", pose: { pos: vec(triPrev.pose.pos.x, STORY, triPrev.pose.pos.z), yaw: triPrev.pose.yaw } });

  const interior = createBuildingInterior(idx);
  // Point on square near (+1.1, +1.1): inside square, OUTSIDE the triangle's slanted side (which starts at z = 1.5)
  const tallPost = {
    id: "post",
    solid: [{ center: [0, 1.49, 0], size: [0.3, 2.98, 0.3] }],
  };
  assert.equal(canPlaceFurnishing(interior, tallPost, poseFromYaw([1.1, 0, 1.1], 0)).ok, true);

  // Off-center spec (centerX = +0.4, centerZ = +0.2) placed by furnishBuilding respects base.centerX/Z!
  const offCenterSpec = {
    id: "off_center",
    preferredAnchor: "wall",
    solid: [{ center: [0.4, 0.4, 0.2], size: [0.5, 0.8, 0.4] }],
  };
  const furnished = furnishBuilding(interior, {
    seed: 3,
    roomZones: [{ zone: "main", weight: 1 }],
    catalog: { off_center: offCenterSpec },
    loadouts: { main: [{ item: "off_center", count: [1, 1], anchor: "wall" }] },
  });
  assert.equal(furnished.placed.length, 1);

  // LowWall does NOT split a 2-bay room into two disconnected rooms
  const lowIdx = createPlacementIndex();
  const pA = latticePose(0, 0, 0);
  const pB = latticePose(12, 0, 0);
  placePiece(lowIdx, { id: "fA", kind: "FoundationSquare", pose: pA });
  placePiece(lowIdx, { id: "fB", kind: "FoundationSquare", pose: pB });
  const sharedEdge = worldSockets("FoundationSquare", pA).find(s => s.kind === "edge" && s.yaw === 3);
  placePiece(lowIdx, { id: "lw", kind: "LowWall", pose: { pos: sharedEdge.mid, yaw: sharedEdge.yaw } });
  const lowInterior = createBuildingInterior(lowIdx);
  assert.equal(lowInterior.rooms.length, 1);
  assert.equal(lowInterior.rooms[0].cells.length, 2);

  // Object bridging an empty center void (missing cell in a 3-cell U/corner) is rejected by midpoint/center support check
  const voidIdx = createPlacementIndex();
  placePiece(voidIdx, { id: "c0", kind: "FoundationSquare", pose: latticePose(0, 0, 0) });
  placePiece(voidIdx, { id: "c1", kind: "FoundationSquare", pose: latticePose(12, 0, 0) });
  placePiece(voidIdx, { id: "c2", kind: "FoundationSquare", pose: latticePose(0, 0, 12) });
  const voidInt = createBuildingInterior(voidIdx);
  // A 2.6 m x 2.6 m platform centered at (1.5, 0, 1.5) puts one corner in the missing (3, 3) quadrant -> rejected
  const widePlat = { id: "wide", solid: [{ center: [0, 0.2, 0], size: [2.6, 0.4, 2.6] }] };
  assert.equal(canPlaceFurnishing(voidInt, widePlat, poseFromYaw([1.5, 0, 1.5], 0)).ok, false);
});

test("14. validateFootprint road/world exclusion hook and red-ghost socket priority in snapRay", () => {
  const site = createSite(3.0);
  // Simulated road corridor running across z in [2.0, 7.0]
  const roadBlocker = ({ polyXZ }) => {
    const hitsRoad = polyXZ.some(([, z]) => z >= 2.0 && z <= 7.0);
    return hitsRoad ? { ok: false, reason: "Blocked by road" } : { ok: true };
  };

  // Free-plant directly on the road fails with "Blocked by road"
  const badPlant = plantBuilding(site, "bRoad", "f0", "FoundationSquare", [0, 0, 4.0], 0, undefined, {
    validateFootprint: roadBlocker,
  });
  assert.equal(badPlant.ok, false);
  if (!badPlant.ok) assert.equal(badPlant.reason, "Blocked by road");

  // Plant cleanly south of the road at (0, 0, 0) (z in [-1.5, 1.5])
  assert.equal(
    plantBuilding(site, "b0", "f0", "FoundationSquare", [0, 0, 0], 0, undefined, { validateFootprint: roadBlocker }).ok,
    true,
  );

  // Aiming at the north edge socket (z = +1.5, which would place a new foundation at z in [1.5, 4.5] into the road):
  // MUST return mode === "socket", ok === false, reason === "Blocked by road" (red ghost at socket, NOT jumping to free terrain!)
  const blockedSnap = snapRay(site, [0, 2.0, 4.0], [0, -2.0, -2.5], "FoundationSquare", {
    groundHit: [0, 0, 4.0],
    validateFootprint: roadBlocker,
  });
  assert.equal(blockedSnap.mode, "socket");
  assert.equal(blockedSnap.ok, false);
  assert.equal(blockedSnap.reason, "Blocked by road");
});

test("subpath exports resolve scalar, rotation, transform, and furnish cleanly", async () => {
  const scalarMod = await import("@khr3/c12/scalar");
  const rotationMod = await import("@khr3/c12/rotation");
  const transformMod = await import("@khr3/c12/transform");
  const furnishMod = await import("@khr3/c12/furnish");
  const rootMod = await import("@khr3/c12");

  assert.equal(scalarMod.toFloat(rotationMod.COS12[2]), 0.5);
  assert.equal(scalarMod.toFloat(rotationMod.SIN12[1]), 0.5);
  assert.equal(scalarMod.toFloat(rotationMod.COS12[3]), 0);
  assert.equal(transformMod.stepsToFloat(4), 1);
  assert.equal(typeof furnishMod.furnishBuilding, "function");
  assert.equal(rootMod.COS12, rotationMod.COS12);
  assert.equal(rootMod.toFloat, scalarMod.toFloat);
});

test("RoofSlope slanted rake edges support matching co-sloped roofs without allowing flat Roof cantilevering, and previewConditionalDelta covers all pieces", () => {
  const idx = createPlacementIndex();
  const base0 = latticePose(0, 0, 0);
  const baseRight = latticePose(12, 0, 0);
  placePiece(idx, { id: "f0", kind: "FoundationSquare", pose: base0 });
  const edges0 = worldSockets("FoundationSquare", base0).filter((s) => s.kind === "edge");
  // Place load-bearing eave wall (-Z, edges0[2]) so RoofSlope at y = STORY is supported at its low eave
  placePiece(idx, { id: "w0", kind: "Wall", pose: { pos: edges0[2].mid, yaw: edges0[2].yaw } });
  const slopePose0 = { pos: vec(ZERO, STORY, ZERO), yaw: 0 };
  placePiece(idx, { id: "rs0", kind: "RoofSlope", pose: slopePose0 });

  const neighborUpper = { pos: vec(baseRight.pos.x, STORY, baseRight.pos.z), yaw: 0 };
  // Co-sloped adjacent RoofSlope shares the slanted rake edge cleanly
  assert.equal(canPlace(idx.pieces, "RoofSlope", neighborUpper).ok, true);
  // Horizontal flat Roof cannot cantilever off the slanted 45-degree rake edge alone
  assert.equal(canPlace(idx.pieces, "Roof", neighborUpper).ok, false);

  // previewConditionalDelta reports suppressed RoofSideRight when placing a co-sloped RoofSlope next to RoofSlope
  const beforeSide = previewConditionalDelta(idx, "RoofSlope", neighborUpper);
  assert.ok(
    beforeSide.removedIds.some((id) => id.includes("RoofSideRight") || id.includes("RoofSideLeft")),
    `Expected placing adjacent RoofSlope to suppress gable side, got removedIds=${JSON.stringify(beforeSide.removedIds)}`,
  );
});

test("partitioned houses with w >= 2 and d >= 3 have zero sealed ground-floor rooms", () => {
  for (const [w, d] of [[2, 3], [3, 3], [4, 4]]) {
    const bp = buildHouseBlueprint(`part_${w}x${d}`, latticePose(0, 0, 0), w, d, {
      stories: 1,
      partitionRooms: true,
    });
    const groundCells = bp.pieces.filter((p) => p.kind === "FoundationSquare");
    assert.equal(groundCells.length, w * d);
    // Float centimeter keys: Exact coefficients are bigints whose denominators differ between cells and edges.
    const keyOf = (x, z) => `${Math.round(x * 100)},${Math.round(z * 100)}`;
    const posKey = (p) => keyOf(toFloat(p.x), toFloat(p.z));
    const walls = new Set(
      bp.pieces.filter((p) => p.kind === "Wall" || p.kind === "WindowWall").map((p) => posKey(p.pose.pos)),
    );
    const cellMap = new Map(groundCells.map((c) => [posKey(c.pose.pos), c]));
    const visited = new Set([posKey(groundCells[0].pose.pos)]);
    const queue = [groundCells[0]];
    while (queue.length > 0) {
      const { pose } = queue.shift();
      for (const { kind, mid } of worldSockets("FoundationSquare", pose)) {
        if (kind !== "edge" || walls.has(posKey(mid))) continue;
        // Neighbor cell sits across the edge at 2 * mid - pos
        const next = keyOf(2 * toFloat(mid.x) - toFloat(pose.pos.x), 2 * toFloat(mid.z) - toFloat(pose.pos.z));
        if (cellMap.has(next) && !visited.has(next)) {
          visited.add(next);
          queue.push(cellMap.get(next));
        }
      }
    }
    assert.equal(
      visited.size,
      groundCells.length,
      `Expected all ${groundCells.length} ground-floor cells reachable in ${w}x${d} house, reached ${visited.size}`,
    );
  }
});

test("furnishBuilding keeps placing items after an earlier furnishing is removed", () => {
  const house = buildHouseBlueprint("h", latticePose(0, 0), 2, 2);
  const interior = createBuildingInterior(createPlacementIndex(house.pieces));
  const schema = (seed) => ({
    seed,
    roomZones: [{ zone: "any", weight: 1 }],
    catalog: { crate: { id: "crate", solid: [{ center: [0, 0.25, 0], size: [0.5, 0.5, 0.5] }] } },
    loadouts: { any: [{ item: "crate", count: [2, 2] }] },
  });
  const first = furnishBuilding(interior, schema(3)).placed;
  assert.equal(first.length, 4);
  interior.furnishings.delete(first[0].id);
  assert.equal(furnishBuilding(interior, schema(4)).placed.length, 4);
  assert.equal(interior.furnishings.size, 7);
});

test("previewConditionalDelta matches a full rebuild for every roof, wall, and slab pose on a gabled house", () => {
  const { pieces } = buildHouseBlueprint("h", latticePose(0, 0, 1), 4, 5, { roof: "gable" });
  const byId = (list) => list.map((c) => c.id).sort();
  let changed = 0;
  for (let skip = 0; skip < pieces.length; skip++) {
    const { kind, pose } = pieces[skip];
    const index = createPlacementIndex(pieces.filter((_, i) => i !== skip));
    for (const previewKind of new Set([kind, "RoofSlope", "RoofTriangleSlope"])) {
      const before = resolveConditionalPieces(index);
      const after = resolveConditionalPieces(createPlacementIndex([...index.pieces, { id: "__preview__", kind: previewKind, pose }]));
      const had = new Set(byId(before)), has = new Set(byId(after));
      const delta = previewConditionalDelta(index, previewKind, pose);
      assert.deepEqual(byId(delta.added), byId(after).filter((id) => !had.has(id)));
      assert.deepEqual([...delta.removedIds].sort(), byId(before).filter((id) => !has.has(id)));
      changed += delta.added.length + delta.removedIds.length;
    }
  }
  assert.ok(changed > 100, `poses exercised real changes (${changed})`);
});

for (const indexed of [true, false]) {
  test(`swap a wall insert atomically (indexed=${indexed})`, async () => {
    const { replaceAperture } = await import("../dist/index.js");
    const index = createPlacementIndex();
    const pad = latticePose(0, 0, 0);
    const edge = worldSockets("FoundationSquare", pad).find(s => s.kind === "edge");
    const pose = {pos: edge.mid, yaw: edge.yaw};
    const insert = {id: "insert", kind: "DoubleDoor", pose, framePieceId: "frame"};
    assert.ok(placePiece(index, {id:"pad", kind:"FoundationSquare", pose:pad}).ok);
    assert.ok(placePiece(index, {id:"frame", kind:"WallFrame", pose}).ok);
    if (indexed) assert.ok(placePiece(index, insert).ok);
    const interior = createBuildingInterior(index, indexed ? [] : [insert]);
    const before = interior.apertures.get("insert");
    assert.ok(before);
    assert.equal(replaceAperture(interior, "missing", "DoubleDoor").ok, false);
    assert.equal(replaceAperture(interior, "insert", "DoorLeaf").ok, false);
    assert.equal(interior.apertures.get("insert"), before);
    assert.equal(index.frameInsertByEdgeKey.size, Number(indexed));
    for (const kind of ["GarageDoor", "DoubleDoor"]) {
      const result = replaceAperture(interior, "insert", kind);
      assert.ok(result.ok, result.reason);
      assert.equal(result.aperture.kind, kind);
      assert.deepEqual(result.aperture.c12Pose, pose);
      assert.equal(result.aperture.framePieceId, before.framePieceId);
      assert.equal(interior.apertures.size, 1);
      assert.equal(index.pieces.length, 2 + Number(indexed));
      assert.equal(index.pieces.find(p => p.id === "frame").kind, "WallFrame");
      assert.equal(index.pieces.find(p => p.id === "insert")?.kind, indexed ? kind : undefined);
    }
  });
}

test("a gable roof on an odd width is refused instead of built flat, and every exact value written can be read", () => {
  for (const w of [1, 3]) assert.throws(() => buildHouseBlueprint("h", latticePose(0, 0, 0), w, 2, { roof: "gable" }), /even width/);
  assert.deepEqual(Ex.fromJSON(Ex.toJSON(exact(1, 0, 1024))), exact(1, 0, 1024));
  assert.throws(() => Ex.toJSON(exact(1, 0, 1025)), RangeError);
});

import test from "node:test";
import assert from "node:assert/strict";
import {
  makeTerrain,
  terrainSurface,
  height,
  terrainNormal,
  terrainMesh,
  canPlaceOnTerrain,
  sampleRapierHeightfield,
  gradeTerrainAlongRoad,
  gradeTerrainUnderFootprint,
  roadHeightOverWater,
  carveRiver,
  traceRiver,
  riverFromPoints,
  carveRiverBed,
  groundTerrainPose,
  populateWorld,
} from "../dist/index.js";
import { buildRoadNetwork, connectBranch, connectRoad } from "../../roads/dist/index.js";
import { createSite, plantBuilding } from "../../c12/dist/index.js";

test("1. makeTerrain triangle surface hit, diagonal interpolation, and unit upward normal", () => {
  const tile = makeTerrain(42, {
    originX: 100,
    originZ: -20,
    columns: 5,
    rows: 3,
    spacing: 2,
    amplitude: 0,
  });
  tile.heights[1 * tile.columns + 2] = 4;
  assert.equal(terrainSurface(tile, 104, -18).height, 4);
  assert.equal(height(tile, 103, -18), 2);
  const n = terrainNormal(tile, 103, -18);
  assert.ok(n[1] > 0 && Math.abs(Math.hypot(n[0], n[1], n[2]) - 1) < 1e-6);
});

test("2. canPlaceOnTerrain detects interior depression even when all four footprint corners are level", () => {
  const ground = makeTerrain(1, {
    originX: 0,
    originZ: 0,
    columns: 5,
    rows: 5,
    spacing: 1,
    amplitude: 0,
  });
  const footprint = [[0, 0], [4, 0], [4, 4], [0, 4]];
  const limits = { maxSlope: Math.PI / 12, maxElevationDifference: 0.25 };
  assert.equal(canPlaceOnTerrain(ground, footprint, limits), true);

  ground.heights[2 * ground.columns + 2] = -1;
  assert.equal(canPlaceOnTerrain(ground, footprint, limits), false);
});

test("3. terrainMesh buffers and Rapier column-major heightfield transpose", () => {
  const tile = makeTerrain(9, {
    originX: -4,
    originZ: 8,
    columns: 4,
    rows: 3,
    spacing: 2,
    amplitude: 5,
  });
  const mesh = terrainMesh(tile);
  assert.equal(mesh.positions.length, 4 * 3 * 3);
  assert.equal(mesh.indices.length, 6 * 3 * 2);
  assert.equal(mesh.faceNormals.length, mesh.indices.length);

  const rapierHeights = sampleRapierHeightfield(tile);
  for (let r = 0; r < tile.rows; r++) {
    for (let c = 0; c < tile.columns; c++) {
      assert.equal(rapierHeights[c * tile.rows + r], tile.heights[r * tile.columns + c]);
    }
  }
});

test("4. gradeTerrainAlongRoad seals terrain tightly beneath curved banked @khr3/roads pavement with zero diagonal poke-through", () => {
  const tile = makeTerrain(77, {
    originX: -40,
    originZ: -10,
    columns: 41,
    rows: 51,
    spacing: 2,
    amplitude: 12,
    wavelength: 32,
  });
  const road = connectRoad(
    [[-3.5, 4, 0], [3.5, 4, 0]],
    [[10.5, 6, 80], [17.5, 6.4, 80]],
    { maxGrade: 0.08 },
  );
  const touched = gradeTerrainAlongRoad(tile, road, {
    shoulderWidth: 6,
    clearance: 0.06,
    maxEmbankmentSlope: 0.5,
  });
  assert.ok(touched > 0);

  // Sample 150 points across the carriageway (left edge, centerline, right edge):
  // interpolated heightfield triangle elevation must never poke above the pavement surface
  for (let i = 1; i < 50; i++) {
    const s = (road.length * i) / 50;
    const sec = road.at(s);
    for (const frac of [-0.9, 0, 0.9]) {
      const lat = sec.halfWidth * frac;
      const px = sec.pos[0] + sec.left[0] * lat;
      const pz = sec.pos[2] + sec.left[2] * lat;
      const pavementY = sec.pos[1] + lat * Math.tan(sec.bank);
      const groundY = height(tile, px, pz);
      assert.ok(
        groundY <= pavementY + 1e-3,
        `Terrain poked through road at s=${s.toFixed(1)}, lat=${lat.toFixed(2)}: ground=${groundY.toFixed(4)} > pavement=${pavementY.toFixed(4)}`,
      );
    }
  }
});

test("5. gradeTerrainUnderFootprint levels a 30-degree rotated C12 pad across cell diagonals so canPlaceOnTerrain passes at zero slope", () => {
  const tile = makeTerrain(19, {
    originX: -32,
    originZ: -32,
    columns: 33,
    rows: 33,
    spacing: 2,
    amplitude: 14,
    wavelength: 28,
  });
  // 6 m x 9 m C12 footprint rotated by 30 degrees (yaw12 = 1)
  const theta = Math.PI / 6;
  const c = Math.cos(theta), s = Math.sin(theta);
  const localCorners = [[-3, -4.5], [3, -4.5], [3, 4.5], [-3, 4.5]];
  const rotatedFootprint = localCorners.map(([lx, lz]) => [lx * c + lz * s, -lx * s + lz * c]);

  // Before grading, hilly terrain fails placement
  assert.equal(
    canPlaceOnTerrain(tile, rotatedFootprint, { maxSlope: 1e-4, maxElevationDifference: 1e-4 }),
    false,
  );

  const touched = gradeTerrainUnderFootprint(tile, rotatedFootprint, 3.5, {
    shoulderWidth: 6,
    maxEmbankmentSlope: 0.5,
  });
  assert.ok(touched > 0);

  // After grading with cell-diagonal apron + C^2 angle-of-repose embankment, EVERY clipped triangle is strictly flat at y = 3.5
  assert.equal(
    canPlaceOnTerrain(tile, rotatedFootprint, { maxSlope: 1e-6, maxElevationDifference: 1e-5 }),
    true,
  );
  assert.ok(Math.abs(height(tile, 0, 0) - 3.5) < 1e-6);
});

function rotateVecByQuat([vx, vy, vz], [qx, qy, qz, qw]) {
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

test("6. carveRiver traces monotonically downhill, carves a submerged parabolic channel with zero dry poke-through, and emits +Y water mesh", () => {
  const tile = makeTerrain(31, {
    originX: -80,
    originZ: -80,
    columns: 81,
    rows: 81,
    spacing: 2,
    amplitude: 16,
    wavelength: 72,
  });

  const river = carveRiver(tile, {
    seed: 31,
    initialHalfWidth: 2.5,
    wideningRate: 0.015,
    initialDepth: 1.4,
    freeboard: 0.35,
  });

  assert.ok(river.length > 30);
  assert.ok(river.samples.length >= 10);

  // 1. Water surface elevation never rises downstream, and channel widens downstream
  for (let i = 1; i < river.samples.length; i++) {
    assert.ok(
      river.samples[i].pos[1] <= river.samples[i - 1].pos[1] + 1e-9,
      `River flowed uphill at sample ${i}: ${river.samples[i].pos[1]} > ${river.samples[i - 1].pos[1]}`,
    );
    assert.ok(river.samples[i].halfWidth >= river.samples[i - 1].halfWidth - 1e-9);
  }

  // 2. Water ribbon mesh faces strictly +Y (counter-clockwise)
  const { positions, indices } = river.mesh;
  assert.ok(indices.length >= 6);
  for (let i = 0; i < indices.length; i += 3) {
    const i0 = indices[i] * 3, i1 = indices[i + 1] * 3, i2 = indices[i + 2] * 3;
    const ux = positions[i1] - positions[i0], uz = positions[i1 + 2] - positions[i0 + 2];
    const vx = positions[i2] - positions[i0], vz = positions[i2 + 2] - positions[i0 + 2];
    const ny = uz * vx - ux * vz;
    assert.ok(ny > 0, `Water triangle ${i / 3} is not wound +Y upward (ny=${ny})`);
  }

  // 3. Every wet sample across the channel has terrain strictly below waterY (zero dry islands/diagonals)
  for (let k = 1; k < 40; k++) {
    const s = (river.length * k) / 40;
    const sec = river.at(s);
    for (const frac of [-0.85, 0, 0.85]) {
      const lat = sec.halfWidth * frac;
      const px = sec.pos[0] + sec.left[0] * lat;
      const pz = sec.pos[2] + sec.left[2] * lat;
      if (px < -78 || px > 78 || pz < -78 || pz > 78) continue;
      const w = river.waterAt(px, pz);
      assert.ok(w !== null, `Expected wet river hit at s=${s.toFixed(1)}, frac=${frac}`);
      assert.ok(
        w.bedY < w.waterY - 0.02,
        `Dry terrain poked through river at s=${s.toFixed(1)}, frac=${frac}: bedY=${w.bedY} >= waterY=${w.waterY}`,
      );
      assert.ok(river.submersionAt(px, w.bedY + 0.01, pz) > 0);
    }
  }
});

test("7. groundTerrainPose enforces zero-floating skirt law on hillsides and yaw-invariant surface normal alignment", () => {
  const tile = makeTerrain(5, {
    originX: -30,
    originZ: -30,
    columns: 31,
    rows: 31,
    spacing: 2,
    amplitude: 0,
  });
  // Smooth 18% hillside tilted along X and Z: y = 0.14 * x + 0.11 * z
  for (let r = 0; r < tile.rows; r++) {
    const z = tile.originZ + r * tile.spacing;
    for (let c = 0; c < tile.columns; c++) {
      const x = tile.originX + c * tile.spacing;
      tile.heights[r * tile.columns + c] = 0.14 * x + 0.11 * z;
    }
  }

  // Ore boulder with 1.4 m radius and 0.8 m root skirt at uniform scale 1.2
  const boulderSpec = { baseRadius: 1.4, skirtDepth: 0.8, alignToNormal: 1, maxTiltRad: Math.PI / 4 };
  for (const yaw of [0, 0.73, 2.41, -1.9]) {
    const pose = groundTerrainPose(tile, 4, -6, yaw, boulderSpec, 1.2);
    assert.ok(pose !== null);
    const skirtBottom = pose.position[1] - boulderSpec.skirtDepth * 1.2;

    // Every point around the 1.68 m perimeter has skirtBottom <= terrain height (zero floating rim!)
    for (let i = 0; i < 24; i++) {
      const ang = (i * 2 * Math.PI) / 24;
      const px = 4 + Math.cos(ang) * boulderSpec.baseRadius * 1.2;
      const pz = -6 + Math.sin(ang) * boulderSpec.baseRadius * 1.2;
      assert.ok(skirtBottom <= height(tile, px, pz) + 1e-5);
    }

    // Local +Y rotated by pose.quaternion matches terrainNormal regardless of yaw
    const up = rotateVecByQuat([0, 1, 0], pose.quaternion);
    const n = terrainNormal(tile, 4, -6);
    assert.ok(Math.hypot(up[0] - n[0], up[1] - n[1], up[2] - n[2]) < 1e-6);
  }

  // Tree with alignToNormal: 0 stays strictly vertical (+Y)
  const treePose = groundTerrainPose(tile, 4, -6, 1.25, { baseRadius: 0.6, skirtDepth: 0.6, alignToNormal: 0 }, 1.0);
  assert.ok(treePose !== null);
  const treeUp = rotateVecByQuat([0, 1, 0], treePose.quaternion);
  assert.ok(Math.hypot(treeUp[0], treeUp[1] - 1, treeUp[2]) < 1e-12);

  // Insufficient skirt (0.05 m on 18% slope with 2 m radius) is rejected rather than floating
  const tooShallow = groundTerrainPose(tile, 4, -6, 0, { baseRadius: 2.0, skirtDepth: 0.05 }, 1.0);
  assert.equal(tooShallow, null);
});

test("8. populateWorld corridor zoning subdivides road & river lots that plug 1:1 into @khr3/c12 plantBuilding", () => {
  const tile = makeTerrain(108, {
    originX: -100,
    originZ: -20,
    columns: 101,
    rows: 81,
    spacing: 2,
    amplitude: 4,
    wavelength: 90,
  });

  const mainRoad = connectRoad(
    [[-3, 1.5, 0], [3, 1.5, 0]],
    [[-3, 1.5, 120], [3, 1.5, 120]],
  );
  const sideBranch = connectBranch(mainRoad, "left", 55, 61, [[55, 1.5, 61], [55, 1.5, 55]]);
  const roadNet = buildRoadNetwork([mainRoad, sideBranch.branch], [sideBranch]);
  gradeTerrainAlongRoad(tile, mainRoad, { shoulderWidth: 8 });
  gradeTerrainAlongRoad(tile, sideBranch.branch, { shoulderWidth: 8 });

  const river = riverFromPoints(tile, [[-55, 5], [-52, 60], [-58, 125]], {
    initialHalfWidth: 3,
    wideningRate: 0.01,
    initialDepth: 1.5,
    freeboard: 0.3,
  });
  carveRiverBed(tile, river, { bankWidth: 6 });

  const pop = populateWorld(tile, {
    seed: 108,
    channels: { east: "x" }, biomeRules: [{ id: "town", when: { east: [-25, null] } }, { id: "riverlands" }],
    corridors: { road: roadNet, river },
    zones: [
      {
        zone: "town_house",
        corridor: "road",
        biomes: { town: 1 },
        frontage: [9, 12],
        depth: [9, 12],
        moduleSnap: 3,
        corridorSetback: 3,
        sideMargin: 3,
        junctionClearance: 10,
      },
      {
        zone: "river_cabin",
        corridor: "river",
        biomes: { riverlands: 1 },
        frontage: [6, 9],
        depth: [6, 9],
        moduleSnap: 3,
        corridorSetback: 4,
        sideMargin: 4,
      },
    ],
  });

  const roadLots = pop.lots.filter(l => l.zone === "town_house");
  const riverLots = pop.lots.filter(l => l.zone === "river_cabin");
  assert.ok(roadLots.length >= 4, `Expected >= 4 town_house lots, got ${roadLots.length}`);
  assert.ok(riverLots.length >= 2, `Expected >= 2 river_cabin lots, got ${riverLots.length}`);

  // Plant a real @khr3/c12 FoundationSquare building at every zoned lot's buildPad!
  const site = createSite();
  for (const lot of pop.lots) {
    assert.equal(lot.buildPad.width % 3, 0);
    assert.equal(lot.buildPad.depth % 3, 0);
    assert.equal(roadNet.intersects(lot.buildPad.polygon, 0), false);
    assert.equal(river.intersects(lot.lotPolygon, 0), false);

    const planted = plantBuilding(
      site,
      lot.id,
      `${lot.id}:root`,
      "FoundationSquare",
      lot.buildPad.origin,
      lot.buildPad.yawRad,
      (x, z) => height(tile, x, z),
    );
    assert.equal(planted.ok, true, `Failed to plant C12 building on lot ${lot.id}: ${planted.reason}`);
    // Entire buildPad has zero dirt poke-through above deckY and <= 3.0 m skirt reveal at its lowest point
    assert.ok(lot.buildPad.origin[1] >= lot.buildPad.maxY - 1e-5);
    assert.ok(lot.buildPad.origin[1] - 3.0 <= lot.buildPad.minY + 1e-5);
  }
});

test("9. populateWorld spawns grounded ores, trees, roadside junk & riverside reeds, and rotates respawns around player C12 bases", () => {
  const tile = makeTerrain(2026, {
    originX: -100,
    originZ: -20,
    columns: 101,
    rows: 81,
    spacing: 2,
    amplitude: 5,
    wavelength: 85,
  });

  const road = connectRoad([[-3, 2, 0], [3, 2, 0]], [[-3, 2, 120], [3, 2, 120]]);
  gradeTerrainAlongRoad(tile, road, { shoulderWidth: 6 });

  const river = riverFromPoints(tile, [[55, 5], [58, 65], [52, 125]], {
    initialHalfWidth: 3,
    initialDepth: 1.4,
  });
  carveRiverBed(tile, river, { bankWidth: 5 });

  const pop = populateWorld(tile, {
    seed: 2026,
    channels: { east: "x" }, biomeRules: [{ id: "highland", when: { east: [null, 25] } }, { id: "wetland" }],
    corridors: { road, river },
    zones: [
      {
        zone: "homestead",
        corridor: "road",
        biomes: { highland: 1 },
        frontage: [9, 12],
        depth: [9, 12],
        moduleSnap: 3,
        corridorSetback: 3,
        sideMargin: 18,
      },
    ],
    archetypes: [
      {
        archetype: "sulfur_ore",
        grounding: { baseRadius: 1.1, skirtDepth: 0.9, alignToNormal: 0.35, scaleRange: [0.9, 1.15] },
        clearanceRadius: 1.6,
        placement: { mode: "wilderness", corridorSetback: 5, lotSetback: 3, minSpacing: 12 },
        biomes: { highland: { density: 8, reserveMultiplier: 3 } },
      },
      {
        archetype: "pine_tree",
        grounding: { baseRadius: 0.5, skirtDepth: 0.8, alignToNormal: 0, scaleRange: [0.85, 1.25] },
        clearanceRadius: 1.4,
        placement: { mode: "wilderness", corridorSetback: 4, lotSetback: 2.5, minSpacing: 9 },
        biomes: { highland: { density: 12 }, wetland: { density: 8 } },
      },
      {
        archetype: "roadside_junk",
        grounding: { baseRadius: 0.9, skirtDepth: 0.6, alignToNormal: 0.5 },
        clearanceRadius: 1.3,
        placement: { mode: "corridor", corridor: "road", edgeBand: [1.8, 4.5], lotSetback: 2, minSpacing: 16, facing: "along" },
        cluster: { count: [1, 2], radius: [2.8, 3.8] },
        biomes: { highland: { density: 5, reserveMultiplier: 2.5 } },
      },
      {
        archetype: "river_reed",
        grounding: { baseRadius: 0.35, skirtDepth: 0.8, alignToNormal: 0 },
        clearanceRadius: 0.6,
        placement: { mode: "corridor", corridor: "river", edgeBand: [-1.0, 2.2], minSpacing: 8 },
        biomes: { wetland: { density: 8 } },
      },
    ],
  });

  const activeSlots = pop.slots.filter(s => s.initialActive);
  const activeOres = activeSlots.filter(s => s.archetype === "sulfur_ore");
  const reserveOres = pop.slots.filter(s => s.archetype === "sulfur_ore" && !s.initialActive);
  const activeJunk = activeSlots.filter(s => s.archetype === "roadside_junk");
  const activeReeds = activeSlots.filter(s => s.archetype === "river_reed");

  assert.ok(activeOres.length >= 3, `Expected active sulfur_ore nodes, got ${activeOres.length}`);
  assert.ok(reserveOres.length >= activeOres.length, `Expected reserve sulfur_ore pool, got ${reserveOres.length}`);
  assert.ok(activeJunk.length >= 3, `Expected roadside_junk clusters, got ${activeJunk.length}`);
  assert.ok(activeReeds.length >= 3, `Expected riverside river_reed spawns, got ${activeReeds.length}`);

  // Verify zero floating across every spawned slot (active and reserve)
  const skirtByArch = { sulfur_ore: 0.9, pine_tree: 0.8, roadside_junk: 0.6, river_reed: 0.8 };
  for (const slot of pop.slots) {
    const skirtBottom = slot.position[1] - skirtByArch[slot.archetype] * slot.scale;
    for (let k = 0; k < 8; k++) {
      const ang = (k * Math.PI) / 4;
      const px = slot.position[0] + Math.cos(ang) * slot.footprintRadius;
      const pz = slot.position[2] + Math.sin(ang) * slot.footprintRadius;
      assert.ok(
        skirtBottom <= height(tile, px, pz) + 1e-4,
        `Floating ${slot.archetype} at (${slot.position[0].toFixed(1)}, ${slot.position[2].toFixed(1)})`,
      );
    }
  }

  // Simulate mining out an ore node, then building a player base + build-privilege circle over it
  const liveIds = new Set(activeSlots.map(s => s.slotId));
  const minedOre = activeOres[0];
  liveIds.delete(minedOre.slotId);

  const [mx, , mz] = minedOre.position;
  const playerBaseFootprint = [
    [mx - 3, mz - 3],
    [mx + 3, mz - 3],
    [mx + 3, mz + 3],
    [mx - 3, mz + 3],
  ];
  const exclusions = {
    polygons: [playerBaseFootprint],
    circles: [{ x: mx, z: mz, radius: 8 }],
  };

  // Old mined slot is now blocked by the player's base
  const blockedCheck = pop.canRespawnSlot(minedOre.slotId, liveIds, exclusions);
  assert.equal(blockedCheck.ok, false);

  // selectRespawns automatically rotates to a clear pre-grounded reserve sulfur_ore slot!
  const replacements = pop.selectRespawns(
    { archetype: "sulfur_ore", activeSlotIds: liveIds, count: 1, seed: 99 },
    exclusions,
  );
  assert.equal(replacements.length, 1);
  assert.notEqual(replacements[0].slotId, minedOre.slotId);
  assert.ok(Math.hypot(replacements[0].position[0] - mx, replacements[0].position[2] - mz) >= 8 + replacements[0].clearanceRadius);
});

test("10. Road splines crossing rivers leave the river flowing unobstructed underneath the road deck in either generation order", () => {
  // Case A: River carved first, then road routed & graded across the river
  const tileA = makeTerrain(55, {
    originX: -60,
    originZ: -60,
    columns: 61,
    rows: 61,
    spacing: 2,
    amplitude: 3,
    wavelength: 80,
  });
  const riverA = riverFromPoints(tileA, [[-50, 0], [0, 0], [50, 0]], {
    initialHalfWidth: 3.5,
    initialDepth: 1.6,
    freeboard: 0.4,
  });
  carveRiverBed(tileA, riverA, { bankWidth: 6 });

  const bridgeRoad = connectRoad(
    [[-3, height(tileA, 0, -45) + 0.5, -45], [3, height(tileA, 0, -45) + 0.5, -45]],
    [[-3, height(tileA, 0, 45) + 0.5, 45], [3, height(tileA, 0, 45) + 0.5, 45]],
    {
      maxGrade: 0.08,
      sampleHeight: (x, z) => roadHeightOverWater(tileA, [riverA], x, z, 2.2),
    },
  );
  gradeTerrainAlongRoad(tileA, bridgeRoad, { rivers: [riverA], bridgeAbutmentWidth: 3 });

  const crossWaterA = riverA.waterAt(0, 0);
  const crossRoadA = bridgeRoad.closestPoint(0, 0);
  assert.ok(crossWaterA !== null);
  // Road deck sits cleanly above the river water surface
  assert.ok(crossRoadA.pos[1] >= crossWaterA.waterY + 1.5, `Road deck ${crossRoadA.pos[1]} too low over water ${crossWaterA.waterY}`);
  // River channel underneath the bridge was NOT dammed with dirt fill â€” full open water depth remains!
  assert.ok(crossWaterA.depth >= 1.2, `Expected open river channel under bridge, got depth=${crossWaterA.depth}`);

  // Case B: Road routed & graded first, then river traced/carved underneath via overpasses
  const tileB = makeTerrain(56, {
    originX: -60,
    originZ: -60,
    columns: 61,
    rows: 61,
    spacing: 2,
    amplitude: 2,
    wavelength: 80,
  });
  const fixedRoad = connectRoad(
    [[-3, 3.0, -45], [3, 3.0, -45]],
    [[-3, 3.0, 45], [3, 3.0, 45]],
  );
  gradeTerrainAlongRoad(tileB, fixedRoad, { shoulderWidth: 6 });

  const riverB = riverFromPoints(tileB, [[-50, 0], [0, 0], [50, 0]], {
    initialHalfWidth: 3.5,
    initialDepth: 1.5,
    overpasses: [fixedRoad],
    underpassClearance: 1.6,
  });
  carveRiverBed(tileB, riverB, { bankWidth: 6 });

  const crossWaterB = riverB.waterAt(0, 0);
  assert.ok(crossWaterB !== null);
  assert.ok(crossWaterB.waterY <= fixedRoad.closestPoint(0, 0).pos[1] - 1.6 + 1e-6);
  assert.ok(crossWaterB.depth >= 1.2, `Expected carved river channel under pre-existing road, got depth=${crossWaterB.depth}`);
});

test("11. River boundary clip preserves exit direction, tilted groundTerrainPose respects surface slope, and corridor props respect max(edgeBand, footR)", () => {
  // 1. Planar slope downhill along +X (20% grade): traceRiver with large step = 5 clips cleanly to maxX without kinking
  const cols = 41, rows = 41, spacing = 2;
  const heights = new Float32Array(cols * rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      heights[r * cols + c] = 20 - c * spacing * 0.2;
    }
  }
  const slopeTile = { originX: -40, originZ: -40, columns: cols, rows, spacing, heights };
  const straightRiver = traceRiver(slopeTile, { source: [-20, 0], step: 5, meander: 0 });
  const last = straightRiver.samples[straightRiver.samples.length - 1];
  assert.ok(Math.abs(last.pos[0] - 40) < 1e-4, `Expected exit on x = 40, got ${last.pos[0]}`);
  assert.ok(Math.abs(last.pos[2]) < 1e-3, `Expected straight z â‰ˆ 0 exit without boundary kink, got z = ${last.pos[2]}`);

  // 2. Tilted grounding on 20% planar slope: alignToNormal = 1 seats a zero-skirt slab flush, whereas upright (align = 0) fails maxEmbed
  const flatClutterSpec = { baseRadius: 1.5, skirtDepth: 0.02, maxEmbedDepth: 0.05, alignToNormal: 1, maxTiltRad: Math.PI / 4 };
  const tiltedPose = groundTerrainPose(slopeTile, 0, 0, 0.7, flatClutterSpec, 1);
  assert.ok(tiltedPose !== null, "Surface-aligned clutter must seat flush on planar slope");
  assert.ok(tiltedPose.maxReveal < 0.02, `Expected near-zero reveal on planar slope, got ${tiltedPose.maxReveal}`);
  const uprightPose = groundTerrainPose(slopeTile, 0, 0, 0.7, { ...flatClutterSpec, alignToNormal: 0 }, 1);
  assert.equal(uprightPose, null, "Upright zero-skirt slab cannot embed 0.30 m on 20% slope");

  // 3. Corridor spawns with baseRadius (1.8 m) > edgeBand[0] (0.5 m) must never spill onto road pavement (distToEdge >= footR)
  const flatHeights = new Float32Array(cols * rows);
  const flatTile = { originX: -40, originZ: -40, columns: cols, rows, spacing, heights: flatHeights };
  const road = connectRoad([[-3, 0, -35], [3, 0, -35]], [[-3, 0, 35], [3, 0, 35]]);
  const pop = populateWorld(flatTile, {
    seed: 12,
    biomeRules: [{ id: "plains" }],
    corridors: { road },
    archetypes: [
      {
        archetype: "big_junk",
        grounding: { baseRadius: 1.8, skirtDepth: 0.5 },
        clearanceRadius: 2.0,
        placement: { mode: "corridor", corridor: "road", edgeBand: [0.5, 4.0], minSpacing: 6.0 },
        biomes: { plains: { density: 12 } },
      },
    ],
  });
  assert.ok(pop.slots.length > 0);
  for (const s of pop.slots) {
    const d = road.distanceToEdge(s.position[0], s.position[2]);
    assert.ok(d >= s.footprintRadius - 1e-3, `Corridor prop spilled onto road: dist=${d}, footR=${s.footprintRadius}`);
  }
});

test("12. Open-terminal road & river grading tapers cleanly without flat pavement overhang and populateWorld is key-order invariant", () => {
  const cols = 61, rows = 61, spacing = 1;
  const tile = { originX: -30, originZ: -30, columns: cols, rows, spacing, heights: new Float32Array(cols * rows) };
  const deadEnd = connectRoad([[-3, 4, -5], [3, 4, -5]], [[-3, 4, 10], [3, 4, 10]]);
  gradeTerrainAlongRoad(tile, deadEnd, { shoulderWidth: 2, maxEmbankmentSlope: 0.45, padCellDiagonal: false });
  // Directly past terminal s = length (z = 12, 2 m beyond z = 10), flat pavement height (4.0) is NOT held as a semicircular pad (unclamped radial dist=2 <= halfWidth=3 would leave height=4.000); instead it slopes monotonically down along the quintic shoulder ramp (dynamicRun = 2 + 3.92/0.45 = 10.71 m, ending at z â‰ˆ 20.7)
  assert.ok(height(tile, 0, 12) < 3.85 && height(tile, 0, 17) < 1.0, `Expected shoulder slope past terminal z=10, got z12=${height(tile, 0, 12)}, z17=${height(tile, 0, 17)}`);
  assert.equal(height(tile, 0, 22), 0);
  assert.equal(height(tile, 0, -17), 0);
  // Mid-road deck is graded at y = 4
  assert.ok(Math.abs(height(tile, 0, 2) - 4) < 0.05);

  const riverTile = { originX: -30, originZ: -30, columns: cols, rows, spacing, heights: new Float32Array(cols * rows).fill(5) };
  const river = riverFromPoints(riverTile, [[0, -5], [0, 10]], { initialHalfWidth: 2.5, initialDepth: 1.5 });
  carveRiverBed(riverTile, river, { bankWidth: 2, padCellDiagonal: false });
  assert.equal(river.waterAt(0, -5.5), null, "waterAt must not flood upstream past s = 0");
  assert.equal(river.waterAt(0, 10.5), null, "waterAt must not flood downstream past s = length");
  assert.equal(height(riverTile, 0, -12), 5);
  assert.ok(river.waterAt(0, 2) !== null);

  // Key-order invariance in populateWorld across reversed corridor & biome object key insertion order
  const roadA = connectRoad([[-2, 0, -15], [2, 0, -15]], [[-2, 0, 15], [2, 0, 15]]);
  const roadB = connectRoad([[-15, 0, 2], [-15, 0, -2]], [[15, 0, 2], [15, 0, -2]]);
  const flat = { originX: -30, originZ: -30, columns: cols, rows, spacing, heights: new Float32Array(cols * rows) };
  const biomeRules = [{ id: "meadow", when: { east: [0, null] } }, { id: "forest" }];
  const pop1 = populateWorld(flat, {
    seed: 99,
    channels: { east: "x" }, biomeRules,
    corridors: { alpha: roadA, beta: roadB },
    zones: [
      { zone: "shop", corridor: "alpha", biomes: { forest: 1, meadow: 1 }, frontage: [4, 6], depth: [4, 6] },
      { zone: "shop", corridor: "beta", biomes: { forest: 1, meadow: 1 }, frontage: [4, 6], depth: [4, 6] },
    ],
    archetypes: [
      {
        archetype: "lamp",
        grounding: { baseRadius: 0.4, skirtDepth: 0.2 },
        clearanceRadius: 0.8,
        placement: { mode: "wilderness", minSpacing: 4 },
        biomes: { forest: { density: 20 }, meadow: { density: 20 } },
      },
    ],
  });
  const pop2 = populateWorld(flat, {
    seed: 99,
    channels: { east: "x" }, biomeRules,
    corridors: { beta: roadB, alpha: roadA },
    zones: [
      { zone: "shop", corridor: "alpha", biomes: { meadow: 1, forest: 1 }, frontage: [4, 6], depth: [4, 6] },
      { zone: "shop", corridor: "beta", biomes: { meadow: 1, forest: 1 }, frontage: [4, 6], depth: [4, 6] },
    ],
    archetypes: [
      {
        archetype: "lamp",
        grounding: { baseRadius: 0.4, skirtDepth: 0.2 },
        clearanceRadius: 0.8,
        placement: { mode: "wilderness", minSpacing: 4 },
        biomes: { meadow: { density: 20 }, forest: { density: 20 } },
      },
    ],
  });
  assert.deepEqual(pop1.lots, pop2.lots);
  assert.deepEqual(pop1.slots, pop2.slots);
});

test("13. Wilderness spawn density scales by each biome's area share, not total map area", () => {
  // 100 m x 100 m = 1 ha map; biome "oasis" covers 10% (x in [-50, -40)).
  const tile = { originX: -50, originZ: -50, columns: 101, rows: 101, spacing: 1, heights: new Float32Array(101 * 101) };
  const pop = populateWorld(tile, {
    seed: 7,
    channels: { east: "x" }, biomeRules: [{ id: "desert", when: { east: [-40, null] } }, { id: "oasis" }],
    archetypes: [
      {
        archetype: "palm",
        grounding: { baseRadius: 0.3, skirtDepth: 0.1 },
        clearanceRadius: 0.5,
        placement: { mode: "wilderness", minSpacing: 1 },
        biomes: { oasis: { density: 10, reserveMultiplier: 1 } },
      },
    ],
  });
  // 10/ha * 0.1 ha = ~1 palm (definitely not 10 palms from multiplying by the full 1 ha map!)
  assert.ok(
    pop.slots.length <= 3,
    `Expected ~1 palm in 10% biome slice at 10/ha, got ${pop.slots.length}`,
  );
  assert.ok(pop.slots.every((s) => s.biome === "oasis"));
});

test("14. traceRiver never crosses its own course, on rolling terrain or in a closed bowl", () => {
  const cross = (a, b, c) => (b[0] - a[0]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[0] - a[0]);
  const crossings = (river) => {
    const p = river.samples.map((s) => s.pos);
    let n = 0;
    for (let i = 0; i + 1 < p.length; i++) {
      for (let k = i + 2; k + 1 < p.length; k++) {
        const [a, b, c, d] = [p[i], p[i + 1], p[k], p[k + 1]];
        if (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) n++;
      }
    }
    return n;
  };
  for (let seed = 1; seed <= 30; seed++) {
    const tile = makeTerrain(seed, { originX: -120, originZ: -120, columns: 121, rows: 121, spacing: 2, amplitude: 18, wavelength: 96 });
    const river = traceRiver(tile, { seed });
    assert.equal(crossings(river), 0, `seed ${seed}`);
    const [x, , z] = river.samples.at(-1).pos;
    assert.ok(Math.max(Math.abs(x), Math.abs(z)) > 119, `seed ${seed} still reaches the tile edge`);
  }
  const bowl = makeTerrain(1, { originX: -100, originZ: -100, columns: 101, rows: 101, spacing: 2, amplitude: 0 });
  for (let i = 0; i < bowl.heights.length; i++) {
    const x = -100 + 2 * (i % 101), z = -100 + 2 * Math.floor(i / 101);
    bowl.heights[i] = (x * x + z * z) / 500;
  }
  assert.equal(crossings(traceRiver(bowl, { seed: 3, source: [60, 10] })), 0, "bowl");
});

test("JSON channels classify anchors, reserves and satellites by their own coordinates", () => {
  const tile = makeTerrain(3, { originX: -50, originZ: -50, columns: 101, rows: 101, spacing: 1, amplitude: 0 });
  const schema = {
    seed: 7,
    channels: {
      moisture: Array.from(tile.heights, (_, i) => (i % 101) / 100),
      north: "z", altitude: "elevation", grade: "slopeRad",
    },
    biomeRules: [
      { id: "excluded", when: { altitude: [1, null] } },
      { id: "excluded", when: { grade: [0.1, 1] } },
      { id: "α", when: { moisture: [0.42, 0.58], north: [-40, 40], altitude: [0, 0], grade: [0, 0] } },
      { id: "β" },
    ],
    archetypes: [{
      archetype: "A", grounding: { baseRadius: 0.1, skirtDepth: 0.1 },
      clearanceRadius: 0.25, placement: { mode: "wilderness", minSpacing: 2 },
      cluster: { count: [3, 3], radius: [6, 12] },
      biomes: { α: { density: 200, reserveMultiplier: 2 } },
    }],
  };
  const { slots } = populateWorld(tile, JSON.parse(JSON.stringify(schema)));
  assert.ok(new Set(slots.map(s => s.clusterId)).size < slots.length);
  assert.ok(slots.some(s => !s.initialActive));
  for (const { biome, position: [x, , z] } of slots) {
    assert.equal(biome, "α");
    assert.ok(Math.abs(x) <= 8 && Math.abs(z) <= 40);
  }
  const equivalent = structuredClone(schema);
  equivalent.channels.moisture = "x";
  equivalent.biomeRules[2].when.moisture = [-8, 8];
  assert.deepEqual(populateWorld(tile, equivalent).slots, slots);
  assert.throws(() => populateWorld(tile, { ...schema, channels: { moisture: [1] } }), /biome channel/);
  for (const biomeRules of [[], [{ id: "x", when: { north: [1, 2] } }], [{ id: "x" }, { id: "y" }],
    ...[{ altitude: [2, 1] }, { north: [0, Infinity] }, { typo: [0, 1] }].map(when => [{ id: "x", when }, { id: "y" }])]) {
    assert.throws(() => populateWorld(tile, { ...schema, biomeRules }), /biome/);
  }
});

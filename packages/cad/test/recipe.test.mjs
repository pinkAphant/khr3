import test from 'node:test';
import assert from 'node:assert/strict';
import * as T from 'three';
import { bakeKhrClearance, loadKhrGlb, taperedCapsuleMassProperties, validateKhrGlb } from '@khr3/core';
import {
  analyzeGeometry,
  cadValue,
  computeSurfaceOffsets,
  createKhrAsset,
  declarePrimitive,
  disposeObjectTree,
  dragCadParam,
  drivenAxis,
  implicitGeometry,
  implicitMesh,
  implicitVolume,
  panelColliders,
  panelGeometry,
  panelPayload,
  panelSolid,
  panelVolume,
  primitiveCollider,
  profileSolid,
} from '../dist/index.js';

test('SI meter projection snaps signed travel, counts reject fractions', () => {
  const p = {
    id: 'reach',
    label: 'Reach',
    quantity: 'length',
    unit: 'm',
    frame: 'asset',
    step: 0.001,
    min: 0.03,
    max: 0.2,
    default: 0.1,
    value: 0.101,
    position: [0, 0, 0],
    tangent: [0, 0, -1],
  };
  assert.ok(Math.abs(dragCadParam(p, [2, 1, -0.0126]) - 0.114) < 1e-12);
  assert.equal(dragCadParam(p, [0, 0, 1]), 0.03);
  assert.throws(() => dragCadParam({ ...p, tangent: [0, 0, 0] }, [1, 0, 0]));
  const c = { ...p, id: 'ribs', quantity: 'count', unit: 'count', step: 1, min: 1, max: 10, default: 4, value: 4 };
  assert.throws(() => cadValue(c, 4.5));
});

test('construction dimensions survive nested rotated placements, cones/frustums classify, mutated buffers reject', () => {
  const body = new T.Group();
  const mount = new T.Group();
  const material = new T.MeshBasicMaterial();
  body.rotation.x = 0.8;
  body.position.z = -11;
  body.add(mount);
  mount.position.x = 2;
  mount.rotation.z = Math.PI / 2;

  const block = implicitMesh('frame', { type: 'box', size: [0.3, 0.4, 0.5] }, material, { position: [1, 0, 0] });
  const railGeo = new T.BufferGeometry();
  declarePrimitive(
    railGeo,
    { type: 'cylinder', radiusTop: 0.04, radiusBottom: 0.04, height: 2 },
    [1, 0, 0],
    [0, 0, -Math.SQRT1_2, Math.SQRT1_2],
  );
  const tube = new T.Mesh(railGeo, material);
  tube.name = 'rail';
  mount.add(block, tube);

  const c = primitiveCollider(block, body);
  const rail = primitiveCollider(tube, body);
  assert.deepEqual(c.shape, { type: 'box', size: [0.3, 0.4, 0.5] });
  assert.ok(new T.Vector3(...c.localPosition).distanceTo(new T.Vector3(2, 1, 0)) < 1e-8);
  assert.ok(new T.Vector3(...rail.localPosition).distanceTo(new T.Vector3(2, 1, 0)) < 1e-8);
  assert.ok(new T.Vector3(0, 1, 0).applyQuaternion(new T.Quaternion(...rail.localQuaternion)).y > 0.999999);
  assert.equal(rail.shape.height, 2);

  for (const [g, type] of [
    [new T.SphereGeometry(0.5), 'sphere'],
    [new T.CylinderGeometry(0.5, 0.5, 1.2), 'cylinder'],
    [new T.CylinderGeometry(0, 0.5, 1.2), 'cylinder'],
    [new T.CylinderGeometry(0.25, 0.5, 1.2), 'cylinder'],
    [new T.CapsuleGeometry(0.5, 1.2), 'capsule'],
    [new T.SphereGeometry(0.5, 16, 16, 0, Math.PI), undefined],
    [new T.BoxGeometry(1, 1, 1).translate(0.5, 0, 0), undefined],
    [new T.BoxGeometry(1, 1, 1).scale(2, 1, 1), undefined],
  ]) {
    const mesh = new T.Mesh(g, material);
    mount.add(mesh);
    const shape = primitiveCollider(mesh, body)?.shape;
    assert.equal(shape?.type, type);
    if (type === 'capsule' || type === 'cylinder') assert.equal(shape.height, 1.2);
  }

  // declarePrimitive clones input descriptor against external mutation
  const rawShape = { type: 'box', size: [1, 2, 3] };
  const gDecl = new T.BufferGeometry();
  declarePrimitive(gDecl, rawShape);
  rawShape.size[0] = 99;
  assert.deepEqual(primitiveCollider(new T.Mesh(gDecl, material), new T.Group()).shape, {
    type: 'box',
    size: [1, 2, 3],
  });

  const torus = new T.Mesh(new T.TorusGeometry(0.5, 0.1, 8, 16), material);
  mount.add(torus);
  assert.equal(primitiveCollider(torus, body), undefined);
  disposeObjectTree(body);
});

test('profileSolid remains closed 2-manifold across collinear cuts and C12 segment counts', () => {
  for (const segments of [6, 12, 18, 24, 48]) {
    const ring = profileSolid({
      name: `Ring_${segments}`,
      depthM: 0.1,
      densityKgM3: 900,
      profile: { kind: 'annulus', diameterM: 1, boreM: 0.5, segments },
    });
    const diag = analyzeGeometry(ring.geometry);
    assert.equal(diag.finite, true);
    assert.equal(diag.boundaryEdgeKeys.length, 0, `annulus segments=${segments} open edges`);
    assert.equal(diag.nonManifoldEdgeKeys.length, 0, `annulus segments=${segments} non-manifold edges`);
    assert.ok(diag.signedVolume > 0);
    ring.geometry.dispose();
  }

  const plate = profileSolid({
    name: 'Plate',
    depthM: 0.12,
    densityKgM3: 900,
    profile: {
      kind: 'perforated',
      outline: [
        [0, 0],
        [4, 0],
        [4, 2],
        [0, 2],
      ],
      holes: [
        [
          [1, 0.5],
          [1.5, 0.5],
          [1.5, 1],
          [1, 1],
        ],
        [
          [2, 0.5],
          [2.5, 0.5],
          [2.5, 1],
          [2, 1],
        ],
      ],
    },
  });
  const pDiag = analyzeGeometry(plate.geometry);
  assert.equal(pDiag.boundaryEdgeKeys.length, 0);
  assert.equal(pDiag.nonManifoldEdgeKeys.length, 0);
  assert.ok(pDiag.signedVolume > 0);
  plate.geometry.dispose();
});

test('implicitGeometry builds all KHR_implicit_shapes variants including tapered capsules, and createKhrAsset exports valid KHR GLBs without overriding Parry inertia', async () => {
  const tapered = { type: 'capsule', height: 0.6, radiusBottom: 0.35, radiusTop: 0.2 };
  const geo = implicitGeometry(tapered, { radialSegments: 64, capSegments: 24 });
  const meshVol = analyzeGeometry(geo).signedVolume;
  const exactVol = taperedCapsuleMassProperties(0.6, 0.35, 0.2).volume;
  assert.equal(implicitVolume(tapered), exactVol);
  assert.ok(Math.abs(meshVol - exactVol) / exactVol < 0.01, `tapered capsule mesh volume ${meshVol} vs ${exactVol}`);
  geo.dispose();

  const surface = {
    positions: [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ],
    offsets: Array(4).fill([0, 0, -1]),
    triangles: [
      [0, 1, 2],
      [0, 2, 3],
    ],
    faceTags: ['panel', 'panel'],
  };
  const panel = panelSolid(surface, 'panel', 0.04);
  const pCols = panelColliders(panel, [0, 0, 0], () => 'Hull_0', { friction: 0.6 });
  assert.equal(pCols.length, 1);
  assert.equal(pCols[0].shape.type, 'convexHull');
  const pGeo = panelGeometry(panel);
  const pDiag = analyzeGeometry(pGeo);
  assert.equal(pDiag.boundaryEdgeKeys.length, 0);
  assert.equal(pDiag.nonManifoldEdgeKeys.length, 0);
  assert.ok(Math.abs(pDiag.signedVolume - 0.04) < 1e-6);
  pGeo.dispose();

  const asset = createKhrAsset('DoorAssembly');
  const mixed = createKhrAsset('MixedMass');
  mixed.addBody('Mixed', {
    motion: 'dynamic',
    density: 500,
    parts: [{ shape: { type: 'box', size: [1, 1, 1] } }],
    colliders: [
      {
        shape: { type: 'box', size: [1, 1, 1] },
        localPosition: [2, 0, 0],
        localQuaternion: [0, 0, 0, 1],
      },
    ],
  });
  const mixedGlb = await mixed.toGlb();
  const mixedBundle = await loadKhrGlb(mixedGlb, { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(mixedBundle.bodies[0].mass, 1000);
  disposeObjectTree(mixed.scene);

  const badDensity = createKhrAsset('BadDensity');
  assert.throws(
    () =>
      badDensity.addBody('HullBody', {
        motion: 'dynamic',
        density: 500,
        colliders: pCols,
      }),
    /mesh colliders/,
  );
  disposeObjectTree(badDensity.scene);
  const frame = profileSolid({
    name: 'Frame',
    depthM: 0.12,
    densityKgM3: 700,
    profile: { kind: 'door', widthM: 1.1, heightM: 2.2, openingWidthM: 0.9, openingHeightM: 2.05 },
  });
  asset.addBody('Frame', { solid: frame, motion: 'fixed' });
  asset.addBody('Door', {
    position: [-0.45, -0.075, 0],
    motion: 'dynamic',
    density: 600,
    parts: [
      { name: 'Leaf', shape: { type: 'box', size: [0.88, 2.03, 0.04] }, position: [0.44, 0, 0] },
      { name: 'Handle', shape: tapered, position: [0.8, 0, 0.08] },
    ],
    joint: {
      connectedNodeName: 'Frame',
      ...drivenAxis({ kind: 'revolute', axis: [0, 1, 0], limits: [0, 1.4], stiffness: 40, damping: 8 }),
    },
  });
  asset.addTrigger('ThresholdSensor', {
    position: [0, -1.0, 0],
    shape: { type: 'box', size: [0.9, 0.2, 0.4] },
    collisionSystems: ['door_sensor'],
  });

  const glb = await asset.toGlb({ generator: 'khr3-cad-test' });
  const report = validateKhrGlb(glb);
  assert.equal(report.valid, true, report.issues.join('; '));

  const bundle = await loadKhrGlb(glb, { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(bundle.bodies.length, 2);
  assert.equal(bundle.triggers.length, 1);
  const frameBody = bundle.bodies.find((b) => b.nodeName === 'Frame');
  const doorBody = bundle.bodies.find((b) => b.nodeName === 'Door');
  assert.equal(frameBody.colliders.length, 3);
  assert.ok(frameBody.colliders.every((c) => c.shape.type === 'convexHull'));
  assert.equal(doorBody.colliders.length, 2);
  assert.deepEqual(
    doorBody.colliders.map((c) => c.shape.type),
    ['box', 'capsule'],
  );
  // Verify scalar mass is written and inertiaDiagonal/inertiaOrientation are left undefined for Parry to derive natively
  const expectedMass = (0.88 * 2.03 * 0.04 + exactVol) * 600;
  assert.ok(Math.abs(doorBody.mass - expectedMass) < 1e-9);
  assert.equal(doorBody.inertiaDiagonal, undefined);
  assert.equal(doorBody.inertiaOrientation, undefined);
  assert.equal(doorBody.centerOfMass, undefined);

  const clearance = bakeKhrClearance(bundle);
  assert.equal(clearance.solid.length, 5);
  assert.ok(clearance.clearance.length > 0);
  assert.equal(frameBody.isKinematic, true, 'compound fixed body groups child colliders via zero-velocity kinematic root');

  disposeObjectTree(asset.scene);
});

test('computeSurfaceOffsets, panelPayload, polygon profileSolid, unbounded drivenAxis, and addSocket author full articulated multi-panel rigs', async () => {
  // 90-degree L-crease shared control surface split into static Cab and hinged Hood
  const positions = [
    [-0.5, 0.0, 0.0],
    [0.5, 0.0, 0.0],
    [0.5, 0.6, 0.0],
    [-0.5, 0.6, 0.0],
    [0.5, 0.6, 0.8],
    [-0.5, 0.6, 0.8],
  ];
  const triangles = [
    [0, 1, 2],
    [0, 2, 3],
    [3, 2, 4],
    [3, 4, 5],
  ];
  const offsets = computeSurfaceOffsets(positions, triangles);
  assert.equal(offsets.length, 6);
  // Crease vertices (2 and 3) meet at 90 deg -> miter factor 1 / cos(45 deg) = sqrt(2), so |offset| ≈ sqrt(2)
  assert.ok(Math.abs(Math.hypot(...offsets[2]) - Math.SQRT2) < 1e-6);

  const surface = {
    positions,
    offsets,
    triangles,
    faceTags: ['cab', 'cab', 'hood', 'hood'],
  };
  const cabSolid = panelSolid(surface, 'cab', 0.02);
  const hoodSolid = panelSolid(surface, 'hood', 0.02);
  // Shared seam vertices (2, 3, -3, -4) match identically across both extruded solids
  for (const srcId of [2, 3, -3, -4]) {
    assert.deepEqual(
      cabSolid.positions[cabSolid.sourceIds.indexOf(srcId)],
      hoodSolid.positions[hoodSolid.sourceIds.indexOf(srcId)],
    );
  }

  const cabPayload = panelPayload(cabSolid, { pivot: [0, 0, 0], densityKgM3: 2700 });
  const hoodPivot = [0, 0.6, 0];
  const hoodPayload = panelPayload(hoodSolid, { pivot: hoodPivot, densityKgM3: 2700 });
  assert.deepEqual(hoodPayload.geometry.userData.sourceIds, hoodSolid.sourceIds);
  assert.ok(hoodPayload.mass > 0 && cabPayload.mass > 0);
  assert.equal(panelVolume(hoodSolid, 2700, hoodPivot).mass, hoodPayload.mass);

  // Convex polygon profileSolid emits 1 convex cell; concave L-polygon decomposes into closed 2-manifold convex cells
  const wedge = profileSolid({
    name: 'BumperWedge',
    depthM: 0.9,
    densityKgM3: 1200,
    profile: {
      kind: 'polygon',
      outline: [
        [0, 0],
        [0.25, 0],
        [0.18, 0.16],
        [0, 0.12],
      ],
    },
  });
  assert.equal(wedge.cells.length, 1);
  assert.equal(wedge.colliders.length, 1);
  assert.equal(analyzeGeometry(wedge.geometry).boundaryEdgeKeys.length, 0);

  const lBracket = profileSolid({
    name: 'LBracket',
    depthM: 0.1,
    densityKgM3: 1200,
    profile: {
      kind: 'polygon',
      outline: [
        [0, 0],
        [0.4, 0],
        [0.4, 0.1],
        [0.1, 0.1],
        [0.1, 0.4],
        [0, 0.4],
      ],
    },
  });
  assert.ok(lBracket.cells.length >= 2);
  assert.equal(analyzeGeometry(lBracket.geometry).boundaryEdgeKeys.length, 0);

  const rig = createKhrAsset('ArticulatedRig');
  const cabNode = rig.addBody('Cab', {
    motion: 'fixed',
    solid: [cabPayload, wedge],
    extras: { role: 'chassis' },
  });
  rig.addSocket('IK_HoodLatch', {
    parent: cabNode,
    position: [0, 0.6, 0.8],
    extras: { socketKind: 'latch' },
  });
  rig.addBody('Hood', {
    position: hoodPivot,
    motion: 'dynamic',
    solid: hoodPayload,
    parts: [{ name: 'HoodBadge', shape: { type: 'sphere', radius: 0.03 }, position: [0, 0.02, 0.7] }],
    density: 1000,
    joint: {
      connectedNodeName: 'Cab',
      ...drivenAxis({ kind: 'revolute', axis: [-1, 0, 0], limits: [0, 1.1], stiffness: 90, damping: 12 }),
    },
  });
  // Unbounded continuous motor (limits omitted) + convexHull trigger
  rig.addBody('FanRotor', {
    position: [0, 0.3, 0.2],
    motion: 'dynamic',
    density: 800,
    parts: [{ shape: { type: 'cylinder', radiusTop: 0.15, radiusBottom: 0.15, height: 0.04 } }],
    joint: {
      connectedNodeName: 'Cab',
      ...drivenAxis({ kind: 'revolute', axis: [0, 0, 1], velocityTarget: 20, stiffness: 0, damping: 4 }),
    },
  });
  rig.addTrigger('IntakeZone', {
    parent: cabNode,
    shape: hoodPayload.colliders[0].shape,
    collisionSystems: ['intake'],
  });

  const glb = await rig.toGlb({ tune: { massScale: 1 } });
  const validation = validateKhrGlb(glb);
  assert.equal(validation.valid, true, validation.issues.join('; '));
  const loaded = await loadKhrGlb(glb, { dracoDecoderPath: false, ktx2TranscoderPath: false });
  const cabBody = loaded.bodies.find((b) => b.nodeName === 'Cab');
  assert.equal(cabBody.isKinematic, true);
  assert.equal(cabBody.colliders.length, 2);
  assert.equal(loaded.scene.getObjectByName('Cab').userData.role, 'chassis');
  assert.equal(loaded.scene.getObjectByName('IK_HoodLatch').userData.socketKind, 'latch');
  const hoodBody = loaded.bodies.find((b) => b.nodeName === 'Hood');
  const expectedHoodMass = hoodPayload.mass + implicitVolume({ type: 'sphere', radius: 0.03 }) * 1000;
  assert.ok(Math.abs(hoodBody.mass - expectedHoodMass) < 1e-6);
  const fanBody = loaded.bodies.find((b) => b.nodeName === 'FanRotor');
  assert.equal(fanBody.joint.limits, null);
  assert.equal(fanBody.joint.drives[0].velocityTarget, 20);
  assert.equal(loaded.triggers.length, 1);
  assert.equal(loaded.triggers[0].shape.type, 'convexHull');

  lBracket.geometry.dispose();
  disposeObjectTree(rig.scene);
});

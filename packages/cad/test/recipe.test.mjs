import test from 'node:test';
import assert from 'node:assert/strict';
import * as T from 'three';
import {
  bakeKhrClearance,
  disposeSceneResources,
  loadKhrGlb,
  parseGlbJson,
  taperedCapsuleMassProperties,
  validateKhrGlb,
} from '@khr3/core';
import {
  analyzeGeometry,
  cadValue,
  computeSurfaceOffsets,
  createKhrAsset,
  declarePrimitive,
  dragCadParam,
  drivenAxis,
  implicitGeometry,
  implicitMesh,
  implicitVolume,
  panelPayload,
  panelSolid,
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
  disposeSceneResources(body);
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

test('implicitGeometry builds all KHR_implicit_shapes variants including tapered capsules, and createKhrAsset exports true fixed static bodies + Parry-derived inertia', async () => {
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
  const pPayload = panelPayload(panel, { densityKgM3: 1000, colliderMaterial: { friction: 0.6 } });
  assert.equal(pPayload.colliders.length, 1);
  assert.equal(pPayload.colliders[0].shape.type, 'convexHull');
  const pDiag = analyzeGeometry(pPayload.geometry);
  assert.equal(pDiag.boundaryEdgeKeys.length, 0);
  assert.equal(pDiag.nonManifoldEdgeKeys.length, 0);
  assert.ok(Math.abs(pDiag.signedVolume - 0.04) < 1e-6);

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
  const mixedAsset = await loadKhrGlb(mixedGlb);
  assert.equal(mixedAsset.bodies[0].motion.mass, 1000);
  disposeSceneResources(mixed.scene);

  const badDensity = createKhrAsset('BadDensity');
  assert.throws(
    () =>
      badDensity.addBody('HullBody', {
        motion: 'dynamic',
        density: 500,
        colliders: pPayload.colliders,
      }),
    /mesh colliders/,
  );
  pPayload.geometry.dispose();
  disposeSceneResources(badDensity.scene);

  const asset = createKhrAsset('DoorAssembly');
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

  const parsed = await loadKhrGlb(glb);
  assert.equal(parsed.bodies.length, 2);
  const fixedBody = parsed.bodies.find((b) => !b.motion);
  const doorBody = parsed.bodies.find((b) => b.object.name === 'Door');
  assert.ok(fixedBody, 'compound fixed body has motion === undefined (genuine RigidBodyType.Fixed)');
  const solidFixedCols = fixedBody.colliders.filter((c) => !c.sensor);
  const sensors = fixedBody.colliders.filter((c) => c.sensor);
  assert.equal(solidFixedCols.length, 3);
  assert.ok(solidFixedCols.every((c) => c.data.geometry.convexHull === true));
  assert.equal(sensors.length, 1);
  assert.equal(doorBody.colliders.length, 2);
  assert.deepEqual(
    doorBody.colliders.map((c) => parsed.shapes[c.data.geometry.shape].type),
    ['box', 'capsule'],
  );
  const expectedMass = (0.88 * 2.03 * 0.04 + exactVol) * 600;
  assert.ok(Math.abs(doorBody.motion.mass - expectedMass) < 1e-9);
  assert.equal(doorBody.motion.inertiaDiagonal, undefined);
  assert.equal(doorBody.motion.inertiaOrientation, undefined);
  assert.equal(doorBody.motion.centerOfMass, undefined);

  const clearance = bakeKhrClearance(parsed);
  assert.equal(clearance.solid.length, 5);
  assert.ok(clearance.clearance.length > 0);

  disposeSceneResources(asset.scene);
});

test('computeSurfaceOffsets, panelPayload, polygon profileSolid, unbounded drivenAxis, and addSocket author full articulated multi-panel rigs', async () => {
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
  assert.ok(Math.abs(Math.hypot(...offsets[2]) - Math.SQRT2) < 1e-6);

  const surface = {
    positions,
    offsets,
    triangles,
    faceTags: ['cab', 'cab', 'hood', 'hood'],
  };
  const cabSolid = panelSolid(surface, 'cab', 0.02);
  const hoodSolid = panelSolid(surface, 'hood', 0.02);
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
  assert.equal(lBracket.cells.length, 2);
  assert.equal(lBracket.geometry.getAttribute('normal'), undefined, 'glTF §3.7.2.1 flat shading omits normal attribute');
  assert.equal(hoodPayload.geometry.getAttribute('normal'), undefined, 'panelPayload omits normal attribute');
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
      connectedNode: cabNode,
      ...drivenAxis({ kind: 'revolute', axis: [-1, 0, 0], limits: [0, 1.1], stiffness: 90, damping: 12 }),
    },
  });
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

  const compiled = rig.compile({ tune: { massScale: 1 } });
  const glb = await rig.toGlb({ tune: { massScale: 1 } });
  const validation = validateKhrGlb(glb);
  assert.equal(validation.valid, true, validation.issues.join('; '));
  const loaded = await loadKhrGlb(glb);
  assert.equal(compiled.bodies.length, loaded.bodies.length);
  assert.equal(compiled.joints.length, loaded.joints.length);
  assert.equal(compiled.scene.userData.tune?.massScale, 1);
  assert.equal(compiled.scene.getObjectByName('Cab').userData.role, 'chassis');
  assert.equal(compiled.scene.getObjectByName('IK_HoodLatch').userData.socketKind, 'latch');
  assert.equal(bakeKhrClearance(compiled).solid.length, bakeKhrClearance(loaded).solid.length);
  disposeSceneResources(compiled.scene);
  const fixedCab = loaded.bodies.find((b) => !b.motion);
  assert.ok(fixedCab);
  assert.equal(fixedCab.colliders.filter((c) => !c.sensor).length, 2);
  assert.equal(fixedCab.colliders.filter((c) => c.sensor).length, 1);
  assert.equal(fixedCab.colliders.find((c) => c.sensor).data.geometry.convexHull, true);
  assert.equal(loaded.scene.getObjectByName('Cab').userData.role, 'chassis');
  assert.equal(loaded.scene.getObjectByName('IK_HoodLatch').userData.socketKind, 'latch');

  const hoodBody = loaded.bodies.find((b) => b.object.name === 'Hood');
  const expectedHoodMass = hoodPayload.mass + implicitVolume({ type: 'sphere', radius: 0.03 }) * 1000;
  assert.ok(Math.abs(hoodBody.motion.mass - expectedHoodMass) < 1e-6);

  const fanJoint = loaded.joints.find((j) => j.second.object.name === 'FanRotor');
  assert.equal(fanJoint.bounds, undefined);
  assert.equal(fanJoint.drives[0].velocityTarget, 20);

  const rawGltf = parseGlbJson(glb);
  const cabMeshIdx = rawGltf.nodes.find((n) => n.name === 'Cab_Mesh_0').mesh;
  assert.equal('NORMAL' in rawGltf.meshes[cabMeshIdx].primitives[0].attributes, false);

  lBracket.geometry.dispose();
  disposeSceneResources(rig.scene);
});

test('decorative parts preserve solid mass, thin panels stay unrounded, crease offsets hold exact gauge, L-panels partition convexly, mixed single-body densities emit exact Steiner inertia, and failed addBody/addTrigger/addSocket calls stay atomic', async () => {
  const unitCube = (x, densityKgM3, name) =>
    profileSolid({
      profile: {
        kind: 'polygon',
        outline: [
          [x - 0.5, 0],
          [x + 0.5, 0],
          [x + 0.5, 1],
          [x - 0.5, 1],
        ],
      },
      name,
      densityKgM3,
      depthM: 1,
    });

  // 1. Visual-only parts (collider: false) must never drop solid.mass
  for (const decorate of [false, true]) {
    const rig = createKhrAsset();
    const solo = unitCube(0, 100, 'Solo');
    rig.addBody('Part', {
      motion: 'dynamic',
      solid: solo,
      parts: decorate ? [{ shape: { type: 'sphere', radius: 0.01 }, collider: false }] : [],
    });
    assert.equal(rig.compile().bodies[0].motion.mass, 100);
    solo.geometry.dispose();
    disposeSceneResources(rig.scene);
  }

  // 2. Mixed-density solids on one dynamic body emit { mass, centerOfMass } (CoM.x = 0.8 m) with zero pre-baked inertiaDiagonal
  const left = unitCube(-1, 100, 'Left');
  const right = unitCube(1, 900, 'Right');
  const compound = createKhrAsset();
  compound.addBody('Bar', { motion: 'dynamic', solid: [left, right] });
  for (const out of [compound.compile(), await loadKhrGlb(await compound.toGlb())]) {
    const m = out.bodies[0].motion;
    assert.ok(Math.abs(m.mass - 1000) < 1e-6);
    assert.ok(Math.abs(m.centerOfMass[0] - 0.8) < 1e-6);
    assert.ok(Math.abs(m.centerOfMass[1] - 0.5) < 1e-6);
    assert.equal(m.inertiaDiagonal, undefined);
    assert.equal(m.inertiaOrientation, undefined);
  }
  left.geometry.dispose();
  right.geometry.dispose();
  disposeSceneResources(compound.scene);

  // 2b. Diagonal drivenAxis ([1, 1, 0], [1, 1, 1]) round-trips identically through compile() and toGlb()
  for (const [kind, diagAxis] of [
    ['revolute', [1, 1, 0]],
    ['prismatic', [1, 1, 1]],
    ['revolute', [0, 1, 1]],
  ]) {
    const diagRig = createKhrAsset('DiagRig');
    const boxPart = { shape: { type: 'box', size: [0.2, 0.2, 0.2] } };
    diagRig.addBody('Base', { parts: [boxPart] });
    diagRig.addBody('Mover', {
      position: [0, 0.5, 0],
      motion: 'dynamic',
      density: 500,
      parts: [boxPart],
      joint: {
        connectedNodeName: 'Base',
        ...drivenAxis({ kind, axis: diagAxis, limits: [-0.5, 0.5], positionTarget: 0.25, stiffness: 50, damping: 8 }),
      },
    });
    for (const out of [diagRig.compile(), await loadKhrGlb(await diagRig.toGlb())]) {
      assert.equal(out.joints.length, 1);
      assert.equal(out.joints[0].drives.length, 1);
      const ax = new T.Vector3()
        .setComponent(out.joints[0].axis % 3, 1)
        .applyQuaternion(out.joints[0].a.quaternion);
      const expected = new T.Vector3(...diagAxis).normalize();
      assert.ok(ax.distanceTo(expected) < 1e-5, `diagonal ${kind} axis ${diagAxis} round-tripped as ${ax.toArray()}`);
    }
    disposeSceneResources(diagRig.scene);
  }

  // 3. Sub-millimeter and fractional-millimeter sheets preserve exact thickness and zero degenerate triangles
  for (const mm of [0.4, 1.2, 2]) {
    const positions = [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ];
    const triangles = [
      [0, 1, 2],
      [0, 2, 3],
    ];
    const offsets = computeSurfaceOffsets(positions, triangles);
    const s = panelSolid({ positions, triangles, faceTags: ['A', 'A'], offsets }, 'A', mm / 1000);
    const payload = panelPayload(s, { densityKgM3: 1000 });
    assert.ok(Math.abs(payload.mass - mm) < 1e-6);
    assert.equal(analyzeGeometry(payload.geometry).degenerateTriangleCount, 0);
    payload.geometry.dispose();
  }

  // 4. Perpendicular crease gauge is invariant to asymmetric 90deg vs 45deg corner triangulation
  const [creaseOffset] = computeSurfaceOffsets(
    [
      [0, 0, 0],
      [1, 0, 0],
      [0, 1, 0],
      [1, 0, 1],
    ],
    [
      [0, 1, 2],
      [1, 0, 3],
    ],
  );
  assert.ok(Math.abs(-creaseOffset[2] - 1) < 1e-9);
  assert.ok(Math.abs(-creaseOffset[1] - 1) < 1e-9);

  // 5. Concave L-panel partitions into 2 convex cells rather than 1 notch-filling hull
  const lPos = [
    [0, 0, 0],
    [2, 0, 0],
    [2, 1, 0],
    [1, 1, 0],
    [1, 2, 0],
    [0, 2, 0],
  ];
  const lTri = [
    [0, 1, 3],
    [1, 2, 3],
    [0, 3, 5],
    [3, 4, 5],
  ];
  const lSolid = panelSolid(
    { positions: lPos, triangles: lTri, faceTags: ['L', 'L', 'L', 'L'], offsets: computeSurfaceOffsets(lPos, lTri) },
    'L',
    0.1,
  );
  const lPayload = panelPayload(lSolid, { densityKgM3: 10 });
  assert.equal(lPayload.colliders.length, 2);
  assert.ok(Math.abs(lPayload.centerOfMass[0] - 5 / 6) < 1e-9);
  lPayload.geometry.dispose();

  // 6. Capped drivenAxis preserves maxForce through compile() and GLB round-trip
  const capped = createKhrAsset();
  const boxPart = { shape: { type: 'box', size: [0.02, 0.02, 0.02] } };
  capped.addBody('Stand', { parts: [boxPart] });
  capped.addBody('Arm', {
    parts: [boxPart],
    motion: 'dynamic',
    joint: {
      connectedNodeName: 'Stand',
      ...drivenAxis({ kind: 'revolute', axis: [0, 1, 0], stiffness: 40, damping: 8, maxForce: 10 }),
    },
  });
  for (const out of [capped.compile(), await loadKhrGlb(await capped.toGlb())]) {
    assert.equal(out.joints[0].drives.length, 1);
    assert.equal(out.joints[0].drives[0].maxForce, 10);
  }
  disposeSceneResources(capped.scene);

  // 7. Failed addBody / addTrigger / addSocket calls never reserve names or leave orphan children in scene
  const atomic = createKhrAsset();
  assert.throws(() => atomic.addBody('Test', { density: -1 }), RangeError);
  assert.doesNotThrow(() => atomic.addBody('Test', { density: 1, parts: [boxPart] }));
  const brokenCube = unitCube(0, 100, 'Bad');
  assert.throws(
    () => atomic.addBody('Broken', { motion: 'dynamic', density: 300, solid: { ...brokenCube, mass: undefined } }),
    RangeError,
  );
  assert.throws(() => atomic.addTrigger('Trig', { shape: { type: 'box', size: [-1, 1, 1] } }), RangeError);
  assert.doesNotThrow(() => atomic.addTrigger('Trig', { shape: { type: 'box', size: [1, 1, 1] } }));
  assert.throws(() => atomic.addSocket('Sock', { position: [Number.NaN, 0, 0] }), RangeError);
  assert.doesNotThrow(() => atomic.addSocket('Sock', { position: [0, 0, 0] }));
  assert.equal(atomic.scene.children.length, 3);
  brokenCube.geometry.dispose();
  disposeSceneResources(atomic.scene);
});

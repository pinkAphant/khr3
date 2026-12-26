import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { BoxGeometry, SphereGeometry, CylinderGeometry, CapsuleGeometry, Group, Mesh } from 'three';
import {
  createKhrAsset,
  panelSolid,
  panelCells,
  dragLandmark,
  drivenAxis,
  implicitCollider,
  cadValue,
  dragCadParam,
  declarePrimitive,
  primitiveCollider,
  profileSolid,
  analyzeGeometry,
} from '../dist/index.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));

test('cad package stays headless and free of React, Rapier, and asset-family leaks', () => {
  const pkg = JSON.parse(fs.readFileSync(path.join(__dirname, '../package.json'), 'utf8'));
  assert.deepEqual(Object.keys(pkg.dependencies ?? {}).sort(), ['@khr3/c12', '@khr3/core']);
  assert.deepEqual(Object.keys(pkg.peerDependencies ?? {}), ['three']);
  const distDir = path.join(__dirname, '../dist');
  const forbidden = ['react', 'rapier', 'kolmo', 'ecctrl', 'opticLens', 'seaBounce', 'wheelMaker'];
  for (const file of fs.readdirSync(distDir)) {
    if (!file.endsWith('.js') && !file.endsWith('.d.ts')) continue;
    const text = fs.readFileSync(path.join(distDir, file), 'utf8');
    for (const token of forbidden) {
      assert.equal(text.toLowerCase().includes(token.toLowerCase()), false, `${file} must not contain "${token}"`);
    }
  }
});

test('a moved seam retains matching outer and inner positions in both solids', () => {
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
    faceTags: ['left', 'right'],
  };
  for (const x of [1, 1.4]) {
    surface.positions[2][0] = x;
    const [a, b] = surface.faceTags.map((id) => panelSolid(surface, id, 0.01));
    for (const i of [0, 2, -1, -3])
      assert.deepEqual(a.positions[a.sourceIds.indexOf(i)], b.positions[b.sourceIds.indexOf(i)]);
    assert.equal(a.triangles.length, 8);
    assert.equal(panelCells(a, [0, 0, 0], () => 'cell').length, 1);
  }
  assert.throws(() => panelSolid({ ...surface, faceTags: [] }, 'left', 0.01));
});

test('landmark motion projects and clamps in model space', () => {
  const h = { id: 'span', value: 1, min: 0, max: 2, tangent: [0, 0, -2] };
  assert.equal(dragLandmark(h, [9, 0, -1]), 1.5);
  assert.equal(dragLandmark(h, [0, 0, 9]), 0);
  assert.throws(() => dragLandmark({ ...h, tangent: [0, 0, 0] }, [0, 0, 1]));
});

test('bounded and unbounded driven travel, and invalid inputs', () => {
  const spec = { kind: 'prismatic', axis: [0, -2, 0], limits: [0, 0.35], positionTarget: 1, stiffness: 80, damping: 10 };
  const joint = drivenAxis(spec);
  assert.equal(joint.drive.positionTarget, 0.35);
  assert.equal(joint.drive.type, 'linear');
  assert.deepEqual(joint.axis, [0, -1, 0]);
  const spin = drivenAxis({ kind: 'revolute', axis: [1, 0, 0], velocityTarget: 15, stiffness: 0, damping: 4 });
  assert.equal(spin.limits, null);
  assert.equal(spin.drive.velocityTarget, 15);
  assert.throws(() => drivenAxis({ ...spec, limits: [1, 0] }));
});

test('implicit recognition preserves offsets, material and uncertain geometry', () => {
  const col = (geo) => ({
    shape: { type: 'convexHull', vertices: geo.attributes.position.array, meshNodeName: 'part' },
    localPosition: [1, 0, 0],
    localQuaternion: [0, 0, 0, 1],
    friction: 0.3,
  });
  const b = implicitCollider(col(new BoxGeometry(1, 2, 3).translate(2, 0, 0)));
  assert.equal(b.shape.type, 'box');
  assert.equal(b.friction, 0.3);
  assert.deepEqual(b.localPosition, [3, 0, 0]);
  for (const [geo, type] of [
    [new SphereGeometry(1, 16, 16), 'sphere'],
    [new CapsuleGeometry(1, 2, 4, 16), 'capsule'],
    [new CylinderGeometry(1, 1, 2, 16), 'cylinder'],
    [new CylinderGeometry(1, 1, 2, 6), 'convexHull'],
  ])
    assert.equal(implicitCollider(col(geo)).shape.type, type);
});

test('cadValue, dragCadParam, primitiveCollider, panelCells and profileSolid uphold SI units and open holes', () => {
  const param = {
    id: 'spanM',
    label: 'Span',
    position: [0, 0, 0],
    tangent: [0, 0, 1],
    value: 1.2,
    min: 0.8,
    max: 2.0,
    quantity: 'length',
    unit: 'm',
    default: 1.2,
    step: 0.01,
    frame: 'asset',
  };
  assert.equal(cadValue(param, 1.25), 1.25);
  assert.ok(Math.abs(dragCadParam(param, [0, 0, 0.044]) - 1.24) < 1e-12);

  const countParam = {
    id: 'bolts',
    label: 'Bolts',
    position: [0, 0, 0],
    tangent: [0, 0, 1],
    value: 4,
    min: 1,
    max: 12,
    quantity: 'count',
    unit: 'count',
    default: 4,
    step: 1,
    frame: 'asset',
  };
  assert.equal(cadValue(countParam, 6), 6);
  assert.throws(() => cadValue(countParam, 6.5));

  const root = new Group();
  const g = new BoxGeometry(1, 2, 3);
  declarePrimitive(g, { type: 'box', size: [1, 2, 3] });
  const m = new Mesh(g);
  m.position.set(0, 1, 0);
  root.add(m);
  const prim = primitiveCollider(m, root);
  assert.equal(prim.shape.type, 'box');
  assert.deepEqual(prim.localPosition, [0, 1, 0]);

  const ring = profileSolid({
    name: 'Ring',
    depthM: 0.08,
    densityKgM3: 950,
    profile: { kind: 'annulus', diameterM: 0.48, boreM: 0.2, segments: 12 },
  });
  assert.equal(ring.colliders.length, 12);
  assert.equal(ring.colliders.every((c) => c.shape.type === 'convexHull'), true);
  const diag = analyzeGeometry(ring.geometry);
  assert.equal(diag.finite, true);
  assert.ok(diag.signedVolume > 0);

  const disk = profileSolid({
    name: 'Disk',
    depthM: 0.08,
    densityKgM3: 950,
    profile: { kind: 'annulus', diameterM: 0.48, boreM: 0, segments: 12 },
  });
  assert.equal(disk.colliders.length, 1);
  assert.equal(disk.colliders[0].shape.type, 'cylinder');
});

test('root README Doorway quick-start compiles and exports valid KHR .glb bytes', async () => {
  const asset = createKhrAsset('Doorway');
  const frameSolid = profileSolid({
    name: 'Frame',
    depthM: 0.12,
    densityKgM3: 700,
    profile: { kind: 'door', widthM: 1.1, heightM: 2.2, openingWidthM: 0.9, openingHeightM: 2.05 },
  });
  asset.addBody('Frame', { motion: 'fixed', solid: frameSolid });
  asset.addBody('Door', {
    position: [-0.45, -0.075, 0],
    motion: 'dynamic',
    density: 600,
    parts: [{ name: 'Leaf', shape: { type: 'box', size: [0.88, 2.03, 0.04] }, position: [0.44, 0, 0] }],
    joint: {
      connectedNodeName: 'Frame',
      ...drivenAxis({ kind: 'revolute', axis: [0, 1, 0], limits: [0, Math.PI * 0.6], stiffness: 40, damping: 8 }),
    },
  });

  const compiled = asset.compile();
  assert.equal(compiled.bodies.length, 2);
  assert.equal(compiled.joints.length, 1);
  const glbBytes = await asset.toGlb();
  assert.ok(glbBytes.byteLength > 200);
  frameSolid.geometry.dispose();
});

import test from 'node:test';
import assert from 'node:assert/strict';
import { profileSolid, analyzeGeometry } from '../dist/index.js';

const H = Math.sqrt(3) / 2;
const EXACT_COS12 = [1, H, 0.5, 0, -0.5, -H, -1, -H, -0.5, 0, 0.5, H];
const EXACT_SIN12 = [0, 0.5, H, 1, H, 0.5, 0, -0.5, -H, -1, -H, -0.5];

const solid = (profile) => profileSolid({ profile, depthM: 0.1, densityKgM3: 800, name: 'Part' });
const ring = { kind: 'annulus', diameterM: 1, boreM: 0.5, segments: 12 };
const plate = {
  kind: 'perforated',
  outline: [
    [0, 0],
    [4, 0],
    [4, 2],
    [0, 2],
  ],
  holes: [
    [
      [1, 1],
      [1.5, 1],
      [1.5, 0.5],
      [1, 0.5],
    ],
    [
      [2, 1],
      [2, 0.5],
      [2.5, 0.5],
      [2.5, 1],
    ],
  ],
};

// Rotated plate with collinear holes (non-zero float cross-product rounding)
const angle = 0.37;
const ca = Math.cos(angle);
const sa = Math.sin(angle);
const rot2 = ([x, y]) => [x * ca - y * sa, x * sa + y * ca];
const rotatedPlate = {
  kind: 'perforated',
  outline: plate.outline.map(rot2),
  holes: plate.holes.map((h) => h.map(rot2)),
};

for (const profile of [
  ring,
  { ...ring, segments: 8 },
  { ...ring, kind: 'arch', segments: 6 },
  { kind: 'door', widthM: 2, heightM: 3, openingWidthM: 1, openingHeightM: 2 },
  plate,
  rotatedPlate,
]) {
  test('indexed profile and hull ownership ' + profile.kind + ' ' + (profile.segments ?? ''), () => {
    const { geometry, cells, colliders, volume, mass } = solid(JSON.parse(JSON.stringify(profile)));
    const pos = geometry.attributes.position.array;
    const diag = analyzeGeometry(geometry);
    assert.equal(diag.boundaryEdgeKeys.length, 0);
    assert.equal(diag.nonManifoldEdgeKeys.length, 0);
    assert.ok(Math.abs(diag.signedVolume - volume) < 1e-5);
    assert.equal(mass, volume * 800);
    assert.equal(cells.length, colliders.length);
    const edges = new Map();
    for (const [i, cell] of cells.entries()) {
      const c = colliders[i];
      assert.equal(c.density, 800);
      assert.equal(c.shape.type, 'convexHull');
      assert.deepEqual([...c.shape.vertices], cell.flatMap((id) => [...pos.slice(id * 6, id * 6 + 6)]));
      for (const [k, a] of cell.entries()) {
        const b = cell[(k + 1) % cell.length];
        const key = [Math.min(a, b), Math.max(a, b)].join();
        const owners = edges.get(key) ?? [];
        owners.push([a, b]);
        edges.set(key, owners);
      }
    }
    const paired = [...edges.values()].filter((list) => list.length > 1);
    assert.ok(paired.length);
    for (const [a, ...others] of paired) assert.deepEqual(others, [[a[1], a[0]]]);
    if (profile.kind === 'annulus') assert.equal(paired.length, profile.segments);
    if (profile === ring) {
      for (let i = 0; i < 12; i++) {
        assert.equal(pos[i * 12], Math.fround(0.5 * EXACT_COS12[i]));
        assert.equal(pos[i * 12 + 2], Math.fround(-0.5 * EXACT_SIN12[i]));
      }
    }
    if (profile === plate || profile === rotatedPlate) assert.ok(Math.abs(volume - 0.75) < 1e-6);
    geometry.dispose();
  });
}

test('solid cylinder and invalid openings', () => {
  const disk = solid({ ...ring, boreM: 0 });
  assert.deepEqual(
    disk.colliders.map((c) => c.shape.type),
    ['cylinder'],
  );
  assert.equal(disk.mass, Math.PI * 0.25 * 0.1 * 800);
  disk.geometry.dispose();
  for (const patch of [{ segments: 7.5 }, { segments: 0 }, { boreM: 1 }, { boreM: NaN }])
    assert.throws(() => solid({ ...ring, ...patch }));
  assert.throws(() => solid({ ...plate, holes: [[[5, 5], [6, 6], [6, 5]]] }));
});

test('perforated profile handles reversed CW outline and CCW hole winding identically', () => {
  const expected = solid(plate);
  const reversed = solid({
    kind: 'perforated',
    outline: [...plate.outline].reverse(),
    holes: plate.holes.map((h) => [...h].reverse()),
  });
  const diag = analyzeGeometry(reversed.geometry);
  assert.equal(diag.boundaryEdgeKeys.length, 0);
  assert.equal(diag.nonManifoldEdgeKeys.length, 0);
  assert.ok(Math.abs(diag.signedVolume - expected.volume) < 1e-6);
  assert.equal(reversed.colliders.length, expected.colliders.length);
  expected.geometry.dispose();
  reversed.geometry.dispose();
});

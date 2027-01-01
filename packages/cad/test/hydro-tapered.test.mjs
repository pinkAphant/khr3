import test from 'node:test';
import assert from 'node:assert/strict';
import RAPIER from '@pinkaphant/rapier3d-simd-compat';
import { buildCells, cellSubmerged, cellsFromRapierBody, RAPIER_SHAPE_TYPE, Submerged, totalVolume } from '@khr3/cad/hydro';

await RAPIER.init();
const D = RAPIER.ColliderDesc;

/** Profile radius of a tapered capsule at height y: the two spheres and the cone tangent to both. */
function radiusAt(y, hh, rb, rt) {
  const s = (rb - rt) / (2 * hh);
  if (Math.abs(s) >= 1) {
    const r = Math.max(rb, rt), c = rb >= rt ? -hh : hh;
    return Math.sqrt(Math.max(0, r * r - (y - c) ** 2));
  }
  if (y <= -hh + rb * s) return Math.sqrt(Math.max(0, rb * rb - (y + hh) ** 2));
  if (y >= hh + rt * s) return Math.sqrt(Math.max(0, rt * rt - (y - hh) ** 2));
  return ((rb + rt) / 2 - y * s) / Math.sqrt(1 - s * s);
}

function volumeBelow(level, hh, rb, rt) {
  const y0 = -hh - Math.max(rb, rt - 2 * hh), y1 = Math.min(level, hh + Math.max(rt, rb - 2 * hh)), n = 200000;
  let v = 0;
  for (let i = 0; i < n; i++) v += radiusAt(y0 + (y1 - y0) * (i + 0.5) / n, hh, rb, rt) ** 2;
  return Math.PI * v * (y1 - y0) / n;
}

function live(desc, use) {
  const world = new RAPIER.World({ x: 0, y: 0, z: 0 });
  try {
    const body = world.createRigidBody(RAPIER.RigidBodyDesc.dynamic());
    const collider = world.createCollider(desc, body);
    return use(body, collider);
  } finally {
    world.free();
  }
}

function submerged(cells, level, out = new Submerged()) {
  let volume = 0;
  for (const c of cells) {
    const r = c.rotation;
    volume += cellSubmerged(c, r[3], r[4], r[5], level - c.offset[1], out).volume;
  }
  return volume;
}

test('hydro shape numbers match the installed Rapier', () => {
  const names = { ball: 'Ball', cuboid: 'Cuboid', capsule: 'Capsule', convexPolyhedron: 'ConvexPolyhedron', cylinder: 'Cylinder',
    cone: 'Cone', taperedCylinder: 'TaperedCylinder', taperedCapsule: 'TaperedCapsule' };
  assert.deepEqual(RAPIER_SHAPE_TYPE, Object.fromEntries(Object.entries(names).map(([k, v]) => [k, RAPIER.ShapeType[v]])));
});

const sizes = [[1, 0.8, 0.3], [1, 0.3, 0.8], [0.3, 0.5, 0.1], [0.3, 0.1, 0.5], [2, 0.5, 0.49], [0.5, 1, 0.02], [0.2, 1, 0.3], [0.2, 0.3, 1]];
const pointed = [[1, 0.6, 0], [1, 0, 0.6]];

test('live TaperedCylinder and TaperedCapsule colliders displace the volume Parry reports', () => {
  for (const [hh, rb, rt] of sizes) for (const kind of ['taperedCylinder', 'taperedCapsule']) live(D[kind](hh, rb, rt), (body, collider) => {
    const v = totalVolume(cellsFromRapierBody(body));
    assert.ok(Math.abs(v / collider.volume() - 1) < 1e-5, `${kind} ${hh} ${rb} ${rt}: ${v} vs ${collider.volume()}`);
  });
});

test('a tapered capsule fills with the exact profile at every waterline', () => {
  for (const [hh, rb, rt] of [...sizes, ...pointed]) {
    const cells = buildCells([{ shape: { type: 'capsule', height: 2 * hh, radiusBottom: rb, radiusTop: rt } }]);
    const total = totalVolume(cells);
    const lo = -hh - Math.max(rb, rt - 2 * hh), hi = hh + Math.max(rt, rb - 2 * hh);
    let last = -1;
    for (let k = 1; k < 20; k++) {
      const level = lo + (hi - lo) * k / 20, v = submerged(cells, level);
      assert.ok(v > last, `monotone ${hh} ${rb} ${rt} at ${level}`);
      last = v;
      assert.ok(Math.abs(v - volumeBelow(level, hh, rb, rt)) < 0.004 * total, `${hh} ${rb} ${rt} at ${level}: ${v}`);
    }
  }
});

test('flipping the taper mirrors the centre of buoyancy', () => {
  const at = (rb, rt) => buildCells([{ shape: { type: 'capsule', height: 2, radiusBottom: rb, radiusTop: rt } }])[0];
  const a = at(0.8, 0.3), b = at(0.3, 0.8);
  assert.ok(a.offset[1] < -0.1);
  assert.ok(Math.abs(a.offset[1] + b.offset[1]) < 1e-9);
  live(D.taperedCapsule(1, 0.8, 0.3), (body, c) => {
    body.recomputeMassPropertiesFromColliders();
    assert.ok(Math.abs(body.localCom().y - a.offset[1]) < 2e-3, `${body.localCom().y} vs ${a.offset[1]}`);
  });
});

test('an untapered capsule is unchanged', () => {
  const [c] = buildCells([{ shape: { type: 'capsule', height: 1, radiusBottom: 0.4, radiusTop: 0.4 } }]);
  assert.ok(Math.abs(c.volume - Math.PI * 0.16 * (1 + 4 / 3 * 0.4)) < 1e-9);
  assert.ok(Math.abs(c.offset[1]) < 1e-12);
});

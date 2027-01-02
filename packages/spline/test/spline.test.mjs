import test from "node:test";
import assert from "node:assert/strict";
import { catmullRom, splineFromPoints } from "@khr3/spline";

const delta = (a, b) => a.map((v, i) => v - b[i]);
const dist = (a, b) => Math.hypot(...delta(a, b));
const dot = (a, b) => a.reduce((sum, v, i) => sum + v * b[i], 0);
const near = (a, b, tol = 1e-10) => assert.ok(Math.abs(a - b) <= tol, `${a} != ${b}`);

function checkFrame({ tangent: z, left: x, up: y }) {
  for (const a of [x, y, z]) near(dot(a, a), 1);
  near(dot(x, y), 0);
  near(dot(x, z), 0);
  near(dot(y, z), 0);
  near(dot(z, [x[1]*y[2] - x[2]*y[1], x[2]*y[0] - x[0]*y[2], x[0]*y[1] - x[1]*y[0]]), 1);
}

test("stations measure the climb, clamp at terminals and support vertical tangents", () => {
  const path = splineFromPoints([[0, 0, 0], [0, 3, 4]]);
  assert.equal(path.length, 5);
  assert.deepEqual(path.samples.map(f => f.s), [0, 1, 2, 3, 4, 5]);
  assert.deepEqual(path.at(-10).pos, [0, 0, 0]);
  assert.deepEqual(path.at(10).pos, [0, 3, 4]);
  near(dist(path.at(2.5).pos, [0, 1.5, 2]), 0);
  near(path.at(2).curvature, 0);
  const vertical = splineFromPoints([[0, 0, 0], [0, 4, 0]]);
  checkFrame(vertical.at(2));
  assert.deepEqual(vertical.at(2).tangent, [0, 1, 0]);
});

test("curved stations and derivatives agree with independent finite differences", () => {
  const points = [[-6, 0, -4], [0, 0, 0], [2, 3, 10], [-7, 9, 30]];
  const path = splineFromPoints(points, { step: 8 });
  const fine = splineFromPoints(points, { step: 0.1 });
  near(path.length, fine.length);
  for (const p of points) assert.ok(path.samples.some(f => dist(f.pos, p) < 1e-12));
  for (const { point, velocity } of catmullRom(points).spans) {
    const diff = delta(point(0.50001), point(0.49999)).map(v => v / 2e-5);
    near(dist(diff, velocity(0.5)), 0, 1e-7);
  }
  for (let s = 0.25; s < path.length - 0.001; s += 0.5) {
    const f = path.at(s), a = path.at(s - 1e-4), b = path.at(s + 1e-4);
    checkFrame(f);
    assert.deepEqual(f, fine.at(s));
    near(dist(a.pos, b.pos) / 2e-4, 1, 1e-7);
    near(dist(a.tangent, b.tangent) / 2e-4, f.curvature, 1e-7);
  }
});

test("transported axes close on a nonplanar loop even just before the seam", () => {
  const path = splineFromPoints([[0,1,10], [9,12,30], [28,8,25], [30,10,0], [12,3,-11], [0,1,10]]);
  assert.ok(path.closed);
  assert.equal(path.samples.at(-1).s, path.length);
  assert.deepEqual(path.at(path.length), path.at(0));
  assert.deepEqual(path.at(-path.length), path.at(0));
  for (const key of ["pos", "tangent", "left", "up"])
    near(dist(path.at(-1e-7)[key], path.at(0)[key]), 0, 2e-7);
  for (const f of path.samples) checkFrame(f);
});

test("reject singular control polygons, invalid stationing and parallel up vectors", () => {
  const p = [0, 0, 0], q = [0, 0, 1];
  for (const points of [[p], [p,p], [p,q,p], [p,[NaN,1,1]]])
    assert.throws(() => splineFromPoints(points), RangeError);
  for (const step of [0, -1, NaN, 1e-10]) assert.throws(() => splineFromPoints([p,q], { step }), RangeError);
  assert.throws(() => splineFromPoints([p,q], { up: q }), RangeError);
  const diagonal = [3, 5, 7];
  assert.throws(() => splineFromPoints([p,diagonal], { up: diagonal }), /parallel/);
  assert.throws(() => splineFromPoints([p,q]).at(Infinity), RangeError);
});

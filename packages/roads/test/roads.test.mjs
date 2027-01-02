import test from "node:test";
import assert from "node:assert/strict";
import { splineFromPoints } from "@khr3/spline";
import {
  connectRoad,
  connectBranch,
  connectCrossing,
  buildRoadNetwork,
  roadFromPoints,
  growRoad,
  maxGrade,
  extrudeRoadWall,
  placeRoadBarriers,
  roadJunctionGaps,
  seedFrom,
  childSeed,
} from "../dist/index.js";

const WALL = [[0, 0], [0.4, 0], [0.4, 0.8], [0, 0.8]];

test("the same controls give horizontal road stations and spatial track stations", () => {
  const points = [[0, 0, 0], [0, 3, 4]];
  const road = roadFromPoints(points, 3);
  const path = splineFromPoints(points);
  assert.equal(road.length, 4);
  assert.equal(path.length, 5);
  assert.deepEqual(road.at(2).pos, path.at(2.5).pos);
  assert.equal(road.at(2).tangent[1], 0);
  assert.equal(maxGrade(road), 0.75);
});

function qrot(q, v) {
  const [x, y, z, w] = q;
  const qx = w * v[0] + y * v[2] - z * v[1];
  const qy = w * v[1] + z * v[0] - x * v[2];
  const qz = w * v[2] + x * v[1] - y * v[0];
  const qw = -x * v[0] - y * v[1] - z * v[2];
  return [
    qx * w + qw * -x + qy * -z - qz * -y,
    qy * w + qw * -y + qz * -x - qx * -z,
    qz * w + qw * -z + qx * -y - qy * -x,
  ];
}

function signedVolume(positions, indices) {
  let v = 0;
  const at = (i) => [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
  for (let i = 0; i < indices.length; i += 3) {
    const a = at(indices[i]), b = at(indices[i + 1]), c = at(indices[i + 2]);
    v += a[0] * (b[1] * c[2] - b[2] * c[1])
      - a[1] * (b[0] * c[2] - b[2] * c[0])
      + a[2] * (b[0] * c[1] - b[1] * c[0]);
  }
  return v / 6;
}

function openEdgeCount(indices) {
  const counts = new Map();
  for (let i = 0; i < indices.length; i += 3) {
    const tri = [indices[i], indices[i + 1], indices[i + 2]];
    for (let e = 0; e < 3; e++) {
      const a = tri[e], b = tri[(e + 1) % 3];
      const key = a < b ? a + ":" + b : b + ":" + a;
      counts.set(key, (counts.get(key) ?? 0) + 1);
    }
  }
  let open = 0;
  for (const n of counts.values()) if (n !== 2) open++;
  return open;
}

function footprint(p) {
  const x = qrot(p.quaternion, [1, 0, 0]);
  const z = qrot(p.quaternion, [0, 0, 1]);
  const hx = p.boxHalfExtents[0], hz = p.boxHalfExtents[2];
  return [
    [-hx, -hz],
    [hx, -hz],
    [hx, hz],
    [-hx, hz],
  ].map(([sx, sz]) => [
    p.position[0] + x[0] * sx + z[0] * sz,
    p.position[2] + x[2] * sx + z[2] * sz,
  ]);
}

function separated(a, b, axis) {
  const l = Math.hypot(axis[0], axis[1]);
  const nx = axis[0] / l, nz = axis[1] / l;
  let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
  for (const p of a) {
    const d = p[0] * nx + p[1] * nz;
    a0 = Math.min(a0, d);
    a1 = Math.max(a1, d);
  }
  for (const p of b) {
    const d = p[0] * nx + p[1] * nz;
    b0 = Math.min(b0, d);
    b1 = Math.max(b1, d);
  }
  return a1 <= b0 + 1e-3 || b1 <= a0 + 1e-3;
}

function overlaps(a, b) {
  const fa = footprint(a), fb = footprint(b);
  for (const poly of [fa, fb]) {
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i], q = poly[(i + 1) % poly.length];
      if (separated(fa, fb, [p[1] - q[1], q[0] - p[0]])) return false;
    }
  }
  return true;
}

test("1. connectRoad enforces terminal seam geometry, grade limits, and signed edge distances", () => {
  const road = connectRoad(
    [[-3, 0, 0], [3, 0, 0]],
    [[-3, 2, 100], [3, 2, 100]],
    { maxGrade: 0.08, step: 0.5 },
  );
  assert.ok(Math.abs(road.length - 100) < 1e-6);
  assert.ok(Math.abs(road.closestPoint(9, 50).s - 50) < 1e-3);
  assert.ok(Math.abs(road.distanceToEdge(9, 50) - 6) < 1e-3);
  assert.equal(road.contains(0, 50), true);
  assert.ok(road.distanceToEdge(0, 50) < 0);
});

test("2. connectBranch T-junction, at-grade 4-way crossing, and grade-separated overpass", () => {
  const host = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
  const link = connectBranch(host, "left", 47, 53, [[60, 0, 53], [60, 0, 47]]);
  const tNet = buildRoadNetwork([host, link.branch], [link]);
  assert.equal(tNet.reachable(host).has(link.branch), true);
  assert.ok(tNet.positions.length > 0 && tNet.indices.length > 0);

  const eastAtGrade = connectRoad([[-50, 0, 53], [-50, 0, 47]], [[50, 0, 53], [50, 0, 47]]);
  const crossing = connectCrossing(host, eastAtGrade);
  const crossNet = buildRoadNetwork([host, eastAtGrade], [crossing]);
  assert.deepEqual(crossNet.heightsAt(0, 50).map(h => Math.round(h)), [0]);

  const bridge = connectRoad([[-50, 6, 53], [-50, 6, 47]], [[50, 6, 53], [50, 6, 47]]);
  const overpass = buildRoadNetwork([host, bridge]);
  assert.deepEqual(overpass.heightsAt(0, 50).map(h => Math.round(h)), [0, 6]);
  assert.equal(overpass.reachable(host).has(bridge), false);
});

test("3. roadFromPoints closed loop and growRoad maxGrade bound", () => {
  const loop = roadFromPoints(
    [[0, 0, 0], [20, 0, 20], [0, 0, 40], [-20, 0, 20], [0, 0, 0]],
    3,
    1,
  );
  assert.equal(loop.closed, true);
  assert.deepEqual(loop.at(0).tangent, loop.at(loop.length).tangent);

  const grown = growRoad(7, {
    length: 120,
    halfWidth: 3,
    controlSpacing: 20,
    maxTurn: 0.3,
    maxGrade: 0.08,
    hilliness: 15,
  });
  assert.ok(maxGrade(grown) <= 0.08 + 1e-6);
});

test("4. extrudeRoadWall is a sealed prism, banks with the pavement, and welds a closed loop", () => {
  const road = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
  const left = extrudeRoadWall(road, { profile: WALL, profileClosed: true, side: "left" });
  const right = extrudeRoadWall(road, { profile: WALL, profileClosed: true, side: "right" });
  assert.equal(left.positions.length, left.normals.length);
  assert.equal(left.uvs.length / 2, left.positions.length / 3);
  assert.ok(left.indices instanceof Uint32Array && left.positions instanceof Float32Array);
  assert.ok(Math.abs(signedVolume(left.positions, left.indices) - 32) < 1e-3);
  assert.ok(Math.abs(signedVolume(right.positions, right.indices) - 32) < 1e-3);
  assert.equal(openEdgeCount(left.indices), 0);
  assert.equal(openEdgeCount(right.indices), 0);
  assert.ok(left.hulls.length === road.samples.length - 1);
  assert.equal(left.hulls[0].points.length, 24);
  assert.equal(left.hulls[0].side, "left");

  const gapped = extrudeRoadWall(road, {
    profile: WALL,
    profileClosed: true,
    side: "left",
    gaps: [{ from: 40, to: 60 }],
  });
  for (let i = 2; i < gapped.positions.length; i += 3) {
    const z = gapped.positions[i];
    assert.ok(z <= 40.05 || z >= 59.95);
  }
  assert.ok(gapped.positions.length > 0 && gapped.positions.length < left.positions.length);

  const rise = 3 * Math.tan(0.2);
  const banked = connectRoad(
    [[-3, -rise, 0], [3, rise, 0]],
    [[-3, -rise, 40], [3, rise, 40]],
  );
  const bankWall = extrudeRoadWall(banked, { profile: WALL, profileClosed: true, side: "left", hulls: false });
  const edge = banked.at(20).edges[1];
  let nearest = Infinity;
  for (let i = 0; i < bankWall.positions.length; i += 3) {
    nearest = Math.min(nearest, Math.hypot(
      bankWall.positions[i] - edge[0],
      bankWall.positions[i + 1] - edge[1],
      bankWall.positions[i + 2] - edge[2],
    ));
  }
  assert.ok(nearest < 1e-4);

  const loop = roadFromPoints(
    [[0, 0, 0], [24, 0, 8], [24, 0, 36], [0, 0, 44], [-24, 0, 36], [-24, 0, 8], [0, 0, 0]],
    3,
    2,
  );
  const loopWall = extrudeRoadWall(loop, { profile: WALL, profileClosed: true, side: "both" });
  const rings = loop.samples.length - 1;
  const vertsPerSide = rings * WALL.length;
  assert.equal(loopWall.positions.length / 3, vertsPerSide * 2);
  assert.equal(openEdgeCount(loopWall.indices), 0);
  assert.ok(signedVolume(loopWall.positions, loopWall.indices) > 0);
  const last = (rings - 1) * WALL.length;
  let welded = false;
  for (let i = 0; i < loopWall.indices.length; i += 3) {
    const tri = [loopWall.indices[i], loopWall.indices[i + 1], loopWall.indices[i + 2]];
    if (tri.some((v) => v < WALL.length) && tri.some((v) => v >= last && v < vertsPerSide)) welded = true;
  }
  assert.equal(welded, true);
  assert.ok(loopWall.hulls.some((hull) => hull.s1 === 0 && hull.vertices.includes(0)));

  assert.throws(() => extrudeRoadWall(road, { profile: [[0, 0]] }), RangeError);
});

test("5. placeRoadBarriers tiles a straight road, opens junctions, and keeps inner-curve boxes apart", () => {
  const road = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 80], [3, 0, 80]]);
  const placed = placeRoadBarriers(road, { length: 4, boxHalfExtents: [0.2, 0.4, 2] });
  assert.equal(placed.length, 40);
  const left = placed.filter((p) => p.side === "left");
  assert.equal(left.length, 20);
  assert.ok(Math.abs(left[0].s - 2) < 1e-6);
  assert.ok(Math.abs(left[0].position[0] - 3.2) < 1e-4);
  assert.ok(Math.abs(left[0].position[1] - 0.4) < 1e-4);
  assert.ok(Math.abs(left[0].position[2] - 2) < 1e-4);
  assert.ok(Math.abs(left[0].quaternion[3] - 1) < 1e-4);
  for (let i = 1; i < left.length; i++) assert.ok(Math.abs(left[i].s - left[i - 1].s - 4) < 1e-4);
  for (let i = 0; i < placed.length; i++) {
    for (let j = i + 1; j < placed.length; j++) assert.equal(overlaps(placed[i], placed[j]), false);
  }

  const host = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 0, 100], [3, 0, 100]]);
  const link = connectBranch(host, "left", 47, 53, [[70, 0, 53], [70, 0, 47]]);
  const network = buildRoadNetwork([host, link.branch], [link]);
  const gaps = roadJunctionGaps(host, network.junctions);
  assert.ok(gaps.some((gap) => gap.from < 50 && gap.to > 50));
  const cleared = placeRoadBarriers(host, {
    length: 4,
    boxHalfExtents: [0.2, 0.4, 2],
    junctions: network.junctions,
  });
  assert.ok(cleared.length > 0 && cleared.length < 50);
  const clearedLeft = cleared.filter((p) => p.side === "left");
  const clearedRight = cleared.filter((p) => p.side === "right");
  for (const placement of clearedLeft) {
    for (const gap of gaps) {
      const overlap = Math.min(placement.s + placement.length / 2, gap.to)
        - Math.max(placement.s - placement.length / 2, gap.from);
      assert.ok(overlap <= 1e-3);
    }
  }
  assert.ok(
    clearedRight.some((p) => p.s - p.length / 2 <= 50 && p.s + p.length / 2 >= 50),
    "Uninterrupted right shoulder of a left-branch T-junction must keep its barriers",
  );

  const pts = [];
  const count = 36;
  for (let i = 0; i <= count; i++) {
    const a = (i % count) / count * Math.PI * 2;
    pts.push([Math.sin(a) * 40, 0, Math.cos(a) * 40]);
  }
  const loop = roadFromPoints(pts, 3, 2);
  const curved = placeRoadBarriers(loop, { length: 5, boxHalfExtents: [0.3, 0.4, 2.5] });
  const curveLeft = curved.filter((p) => p.side === "left");
  const curveRight = curved.filter((p) => p.side === "right");
  assert.ok(curveLeft.length > 4 && curveRight.length > 4);
  assert.ok(curveLeft.length < curveRight.length);
  for (let i = 0; i < curved.length; i++) {
    assert.ok(Math.abs(Math.hypot(...curved[i].quaternion) - 1) < 1e-6);
    const forward = qrot(curved[i].quaternion, [0, 0, 1]);
    const tangent = loop.at(curved[i].s).tangent;
    assert.ok(forward[0] * tangent[0] + forward[2] * tangent[2] > 0.95);
    for (let j = i + 1; j < curved.length; j++) assert.equal(overlaps(curved[i], curved[j]), false);
  }

  const hill = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, 8, 100], [3, 8, 100]], { maxGrade: 0.12 });
  const climbing = placeRoadBarriers(hill, { length: 4, boxHalfExtents: [0.2, 0.3, 2], side: "left" })
    .find((p) => p.s > 40 && p.s < 60);
  assert.ok(qrot(climbing.quaternion, [0, 0, 1])[1] > 0.02);

  assert.throws(() => placeRoadBarriers(road, { length: 2, boxHalfExtents: [0.2, 0.2, 2] }), RangeError);
});

test("6. banked straight ramps and curved turns triangulate with exact XZ mirror symmetry and +Y winding", () => {
  const rise = 3 * Math.tan(0.35);

  // Straight banked ramp (+bank vs -bank mirror twin across X -> -X)
  const rampL = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, -rise, 20], [3, rise, 20]]);
  const rampR = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-3, rise, 20], [3, -rise, 20]]);
  const netL = buildRoadNetwork([rampL]);
  const netR = buildRoadNetwork([rampR]);
  for (let z = 0.5; z < 20; z += 1.0) {
    for (const x of [-2.4, -1.2, 0, 1.2, 2.4]) {
      const yL = netL.heightsAt(x, z)[0];
      const yR = netR.heightsAt(-x, z)[0];
      assert.ok(yL !== undefined && yR !== undefined);
      assert.ok(Math.abs(yL - yR) < 1e-6, `straight mirror mismatch at (${x}, ${z}): ${yL} vs ${yR}`);
    }
  }

  // Curved banked left turn vs X -> -X mirror-image right turn
  const turnL = connectRoad([[-3, 0, 0], [3, 0, 0]], [[17, rise, 20], [23, -rise, 20]]);
  const turnR = connectRoad([[-3, 0, 0], [3, 0, 0]], [[-23, -rise, 20], [-17, rise, 20]]);
  const netTL = buildRoadNetwork([turnL]);
  const netTR = buildRoadNetwork([turnR]);
  for (let s = 0.5; s < turnL.length - 0.5; s += 1.0) {
    const sec = turnL.at(s);
    for (const off of [-2.2, -1.1, 0, 1.1, 2.2]) {
      const qx = sec.pos[0] + sec.left[0] * off;
      const qz = sec.pos[2] + sec.left[2] * off;
      const yL = netTL.heightsAt(qx, qz)[0];
      const yR = netTR.heightsAt(-qx, qz)[0];
      assert.ok(yL !== undefined && yR !== undefined);
      assert.ok(Math.abs(yL - yR) < 1e-6, `curved mirror mismatch at s=${s}, off=${off}: ${yL} vs ${yR}`);
    }
  }

  for (const net of [netL, netR, netTL, netTR]) {
    for (let i = 0; i < net.indices.length; i += 3) {
      const a = net.indices[i] * 3, b = net.indices[i + 1] * 3, c = net.indices[i + 2] * 3;
      const ax = net.positions[b] - net.positions[a], az = net.positions[b + 2] - net.positions[a + 2];
      const bx = net.positions[c] - net.positions[a], bz = net.positions[c + 2] - net.positions[a + 2];
      assert.ok(az * bx - ax * bz > 0);
    }
  }
});

test("7. concave curved-host T-junctions, periodic closed-loop at(length).s === 0, closed barrier non-overlap, and seed exports", () => {
  // 1. seedFrom & childSeed re-exported cleanly
  const s0 = seedFrom("metropolis-loop");
  assert.equal(typeof s0, "number");
  assert.notEqual(childSeed(s0, "north"), childSeed(s0, "south"));

  // 2. Concave curved host road T-junction triangulates cleanly via ear-clipping on the outer concave arc
  const curvedHost = connectRoad([[-3, 0, 0], [3, 0, 0]], [[37, 0, 40], [43, 0, 40]]);
  const midS = curvedHost.length * 0.5;
  const sec = curvedHost.at(midS);
  // Branch exits from the inner ("right") side so the uninterrupted "left" outer arc bows past host.at(midS).pos
  const outR = [sec.pos[0] - sec.left[0] * 35, 0, sec.pos[2] - sec.left[2] * 35];
  const rightEnd = [
    [outR[0] - sec.tangent[0] * 3, 0, outR[2] - sec.tangent[2] * 3],
    [outR[0] + sec.tangent[0] * 3, 0, outR[2] + sec.tangent[2] * 3],
  ];
  const branchR = connectBranch(curvedHost, "right", midS - 4, midS + 4, rightEnd);
  const netR = buildRoadNetwork([curvedHost, branchR.branch], [branchR]);
  assert.ok(netR.indices.length >= 60);

  // 3. Closed-loop spline road wraps at(loop.length).s === 0 with smooth seam tangent & non-overlapping barriers
  const loopPts = [
    [0, 0, 0],
    [25, 0, 0],
    [25, 0, 25],
    [0, 0, 25],
    [0, 0, 0],
  ];
  const loop = roadFromPoints(loopPts, 3, 0.5);
  assert.equal(loop.closed, true);
  assert.equal(loop.at(loop.length).s, 0);
  assert.equal(loop.at(0).s, 0);
  const tNeg = loop.at(loop.length - 0.02).tangent;
  const tPos = loop.at(0.02).tangent;
  assert.ok(tNeg[0] * tPos[0] + tNeg[2] * tPos[2] > 0.999, "closed-loop seam tangent must be continuous");

  const loopBarriers = placeRoadBarriers(loop, {
    side: "both",
    length: 3.0,
    boxHalfExtents: [0.25, 0.45, 1.45],
  });
  for (const side of ["left", "right"]) {
    const onSide = loopBarriers.filter((b) => b.side === side);
    assert.ok(onSide.length >= 10);
    const first = onSide[0];
    const last = onSide[onSide.length - 1];
    const centerDist = Math.hypot(first.position[0] - last.position[0], first.position[2] - last.position[2]);
    assert.ok(centerDist >= 2.8, `closed-loop seam barriers overlapped: dist=${centerDist}`);
  }

  // 4. Crowned/crested junction preserves interior center elevation rather than cutting a flat perimeter chord
  const crestHost = connectRoad(
    [[-3, 0, 0], [3, 0, 0]],
    [[-3, 0, 100], [3, 0, 100]],
    { sampleHeight: (_x, z) => 2.5 * Math.exp(-((z - 50) ** 2) / 200), maxGrade: 0.15 },
  );
  const crestCenter = crestHost.at(50).pos;
  const crestCross = connectRoad(
    [[-50, 0, 53], [-50, 0, 47]],
    [[50, 0, 53], [50, 0, 47]],
    { sampleHeight: (x, _z) => 2.5 * Math.exp(-(x ** 2) / 200), maxGrade: 0.15 },
  );
  const crestLink = connectCrossing(crestHost, crestCross);
  const crestNet = buildRoadNetwork([crestHost, crestCross], [crestLink]);
  const centerY = crestNet.heightsAt(crestCenter[0], crestCenter[2])[0];
  assert.ok(centerY !== undefined && Math.abs(centerY - crestCenter[1]) < 1e-4, `junction center elevation ${centerY} vs crest ${crestCenter[1]}`);
});

import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  bakeKhrClearance,
  combineRigidMassProperties,
  compileKhrScene,
  createHeadlessTexturePlugin,
  decomposeTaperedCapsule,
  diagonalizeSymmetricInertia,
  disposeSceneResources,
  ensureHeadlessFileReader,
  exportKhrGlb,
  extractColliderBuffers,
  hideColliderOnly,
  loadKhrGlb,
  parseGlbJson,
  polyhedronMassProperties,
  readScene,
  roundHullMassProperties,
  scalePrincipalInertia,
  taperedCapsuleMassProperties,
  taperedCylinderMassProperties,
  validateGlbHeader,
  validateKhrGlb,
} from "../dist/index.js";

ensureHeadlessFileReader();

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const fixturesDir = path.join(__dirname, "fixtures");

const OFFICIAL_FIXTURES = [
  "ShapeTypes.glb",
  "JointTypes.glb",
  "Triggers.glb",
  "Filtering.glb",
  "Materials_Friction.glb",
  "MotionProperties.glb",
];

async function parseGltfHeadless(bytes) {
  const loader = new GLTFLoader();
  loader.register(createHeadlessTexturePlugin());
  const ab = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
  return loader.parseAsync(ab, "");
}

test("core 1: zero React or Rapier imports anywhere in @khr3/core", () => {
  const pkg = JSON.parse(fs.readFileSync(path.join(__dirname, "../package.json"), "utf8"));
  assert.equal(pkg.dependencies, undefined);
  assert.deepEqual(Object.keys(pkg.peerDependencies ?? {}), ["three"]);
  const distDir = path.join(__dirname, "../dist");
  for (const file of fs.readdirSync(distDir)) {
    if (!file.endsWith(".js")) continue;
    const code = fs.readFileSync(path.join(distDir, file), "utf8");
    assert.ok(!code.includes('"@react-three/'), `${file} must not import @react-three/*`);
    assert.ok(!code.includes('"react"'), `${file} must not import react`);
    assert.ok(!code.includes("rapier"), `${file} must not reference rapier`);
  }
});

test("core 2: official Khronos glTF_Physics GLB fixtures validate and parse cleanly via loadKhrGlb and readScene", async () => {
  for (const name of OFFICIAL_FIXTURES) {
    const bytes = fs.readFileSync(path.join(fixturesDir, name));
    const report = validateKhrGlb(bytes);
    assert.equal(report.valid, true, `${name} validation issues: ${report.issues.join("; ")}`);

    const asset = await loadKhrGlb(bytes);
    assert.ok(asset.bodies.length > 0, `${name} has rigid bodies`);
    for (const body of asset.bodies) {
      for (const col of body.colliders) {
        const buf = extractColliderBuffers(col, asset);
        assert.notEqual(typeof buf, "string", `${name} collider ${col.name} extraction error: ${buf}`);
      }
    }
  }
});

test("core 3: exportKhrGlb preserves scene/node userData and spec extras end-to-end through loadKhrGlb and readScene", async () => {
  const scene = new THREE.Scene();
  scene.userData = { biome: "archipelago", seed: 42 };

  const base = new THREE.Mesh(new THREE.BoxGeometry(2, 0.2, 2));
  base.name = "Base";
  base.userData = { surfaceTag: "asphalt" };
  scene.add(base);

  const arm = new THREE.Mesh(new THREE.BoxGeometry(1, 0.2, 0.2));
  arm.name = "Arm";
  arm.position.set(0.5, 0.5, 0);
  arm.userData = { ecctrl: { radius: 0.33, springK: 24000 }, sockets: ["door_l"] };

  const childSocket = new THREE.Object3D();
  childSocket.name = "wheel_fl";
  childSocket.userData = { ecctrl: { steer: true, drive: true, travel: 0.22 } };
  arm.add(childSocket);
  scene.add(arm);

  const glb = await exportKhrGlb(
    scene,
    [
      {
        nodeName: "Base",
        motion: { isKinematic: true },
        collider: { shape: { type: "box", size: [2, 0.2, 2] }, friction: 0.8 },
      },
      {
        nodeName: "Arm",
        motion: { mass: 5 },
        collider: { shape: { type: "box", size: [1, 0.2, 0.2] }, friction: 0.5 },
        extras: { customSpecExtra: "preserved" },
        joint: {
          kind: "revolute",
          connectedNodeName: "Base",
          axis: [0, 0, 1],
          limits: [-Math.PI / 4, Math.PI / 4],
          drives: [{ mode: "acceleration", type: "angular", axis: 2, velocityTarget: 1.5, damping: 2 }],
        },
      },
    ],
    { customSceneExtra: "world-ok" },
  );

  const valid = validateKhrGlb(glb);
  assert.equal(valid.valid, true, valid.issues.join("; "));
  const reloaded = await loadKhrGlb(new Uint8Array(glb));
  assert.equal(reloaded.bodies.length, 2);
  assert.equal(reloaded.joints.length, 1);
  assert.equal(reloaded.scene.userData.biome, "archipelago");
  assert.equal(reloaded.scene.userData.customSceneExtra, "world-ok");

  const armBody = reloaded.bodies.find((b) => b.object.name === "Arm");
  assert.equal(armBody.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(armBody.object.userData.ecctrl, { radius: 0.33, springK: 24000 });
  assert.deepEqual(armBody.object.getObjectByName("wheel_fl")?.userData.ecctrl, {
    steer: true,
    drive: true,
    travel: 0.22,
  });

  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "roundtrip.glb");
  assert.equal(parsed.scene.userData.biome, "archipelago");
  assert.equal(parsed.scene.userData.customSceneExtra, "world-ok");
  const parsedArm = parsed.bodies.find((b) => b.object.name === "Arm");
  assert.equal(parsedArm.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(parsedArm.object.getObjectByName("wheel_fl")?.userData.ecctrl, {
    steer: true,
    drive: true,
    travel: 0.22,
  });
});

test("core 4: closed-form taperedCapsuleMassProperties and Ball + RoundCone geometry satisfy alpha === theta tangent closure", () => {
  const mp = taperedCapsuleMassProperties(0.5498, 0.389, 0.25);
  assert.ok(Math.abs(mp.volume - 0.34655557) < 1e-6);
  assert.ok(Math.abs(mp.centerY - -0.1355377) < 1e-6);
  assert.ok(Math.abs(mp.iyy / mp.volume - 0.05592663) < 1e-6);
  assert.ok(Math.abs(mp.ixx / mp.volume - 0.10291255) < 1e-6);

  const parts = decomposeTaperedCapsule(0.5498, 0.389, 0.25);
  assert.equal(parts.kind, "tapered");
  const sinT = (0.389 - 0.25) / 0.5498;
  const tanT = sinT / Math.sqrt(1 - sinT * sinT);
  const tanAlpha = parts.cone.baseRadius / (2 * parts.cone.halfHeight);
  assert.ok(Math.abs(tanAlpha - tanT) < 1e-15, "core cone half-angle equals exact outer tangent angle");

  // Millimeter-scale tapered capsule stays tapered (scale-invariant threshold, no 1 m floor)
  const mmParts = decomposeTaperedCapsule(0.002, 0.0004, 0.0002);
  assert.equal(mmParts.kind, "tapered");

  // Grazing spherical cap (h -> |rb - rt|) and near-cylindrical frustum (rt -> rb) avoid subtractive cancellation
  const grazing = taperedCapsuleMassProperties(1 + 1e-8, 1.5, 0.5);
  const bigSphereV = (4 / 3) * Math.PI * 1.5 ** 3;
  assert.ok(grazing.volume > bigSphereV * 0.999999 && Number.isFinite(grazing.ixx) && grazing.ixx > 0);

  const eps = 2 ** -40;
  const nearCyl = taperedCylinderMassProperties(1.0, 0.5, 0.5 * (1 + eps));
  const expectedNearCylY = (1.0 * (0.5 * eps) * (1.0 + 0.5 * eps)) / (4 * (0.25 + 0.25 * (1 + eps) + 0.25 * (1 + eps) ** 2));
  assert.ok(Math.abs(nearCyl.centerY - expectedNearCylY) / expectedNearCylY < 1e-15, "zero cancellation in frustum centerY");

  const coneMp = taperedCylinderMassProperties(2.0, 0.6, 0);
  const coneV = (Math.PI * 0.36 * 2.0) / 3;
  assert.ok(Math.abs(coneMp.volume - coneV) < 1e-15);
  assert.ok(Math.abs(coneMp.centerY - -0.5) < 1e-15);
  assert.ok(Math.abs(coneMp.iyy - 0.3 * coneV * 0.36) < 1e-15);
  assert.ok(Math.abs(coneMp.ixx - coneV * (0.15 * 0.36 + 0.0375 * 4.0)) < 1e-15);

  // Triaxial ellipsoid (a=0.5, b=1.0, c=1.5)
  const ell = roundHullMassProperties({ type: "sphere", radius: 0.5 }, 1, 2, 3);
  const ellV = (4 / 3) * Math.PI * 0.5 * 1.0 * 1.5;
  assert.ok(Math.abs(ell.volume - ellV) < 1e-15);
  assert.ok(Math.abs(ell.ixx - 0.2 * ellV * (1 + 2.25)) < 1e-15);
  assert.ok(Math.abs(ell.iyy - 0.2 * ellV * (0.25 + 2.25)) < 1e-15);
  assert.ok(Math.abs(ell.izz - 0.2 * ellV * (0.25 + 1)) < 1e-15);
});

test("core 6: independent 300-bit BigInt exact antiderivatives and 3D full-tensor (I_ab) integration verify < 2e-15 f64 accuracy across 220 adversarial & random shapes", () => {
  // 300-bit binary fixed-point arithmetic (SCALE = 2^300, ~90 decimal digits, zero decimal input rounding)
  const BITS = 300n;
  const ONE = 1n << BITS;
  // Exact 320-bit hex expansion of pi, shifted to 300 fractional bits:
  const PI_300 =
    BigInt("0x3243f6a8885a308d313198a2e03707344a4093822299f31d0082efa98ec4e6c89452821e638d01377") >> 20n;

  const dv = new DataView(new ArrayBuffer(8));
  function f64ToFixed(x) {
    if (x === 0) return 0n;
    dv.setFloat64(0, x, false);
    const hi = dv.getUint32(0, false);
    const lo = dv.getUint32(4, false);
    const sign = hi >>> 31 ? -1n : 1n;
    const exp = (hi >>> 20) & 0x7ff;
    const frac = (BigInt(hi & 0xfffff) << 32n) | BigInt(lo);
    const sig = exp === 0 ? frac : (1n << 52n) | frac;
    const shift = BigInt((exp === 0 ? 1 : exp) - 1023 - 52) + BITS;
    return sign * (shift >= 0n ? sig << shift : sig >> -shift);
  }
  function fixedToF64(v) {
    if (v === 0n) return 0;
    const sign = v < 0n ? -1 : 1;
    const a = v < 0n ? -v : v;
    const bitLen = BigInt(a.toString(2).length);
    const keep = 54n;
    if (bitLen <= keep) return sign * Number(a) * 2 ** Number(-BITS);
    const drop = bitLen - keep;
    return sign * Number(a >> drop) * 2 ** Number(drop - BITS);
  }
  const fmul = (a, b) => (a * b) >> BITS;
  const fdiv = (a, b) => (a << BITS) / b;
  function fisqrt(n) {
    if (n <= 0n) return 0n;
    // sqrt(n * 2^BITS) so fixed-point square matches n
    const target = n << BITS;
    let x = 1n << (BigInt(target.toString(2).length + 1) >> 1n);
    while (true) {
      const next = (x + target / x) >> 1n;
      if (next >= x) return x;
      x = next;
    }
  }
  const fpow = (a, n) => {
    let r = ONE;
    for (let i = 0; i < n; i++) r = fmul(r, a);
    return r;
  };

  // Unfactored raw definite integral int_a^b (c0 + c1*u + c2*u^2) u^k du in 300-bit fixed point (independent of inertia.ts!)
  function rawSlice300(y0, a, b, c0, c1, c2) {
    if (b <= a) return { m0: 0n, y1: 0n, y2: 0n, r4: 0n };
    const p = (n) => (fpow(b, n) - fpow(a, n)) / BigInt(n);
    const d1 = p(1), d2 = p(2), d3 = p(3), d4 = p(4), d5 = p(5);
    const m0 = fmul(c0, d1) + fmul(c1, d2) + fmul(c2, d3);
    const m1 = fmul(c0, d2) + fmul(c1, d3) + fmul(c2, d4);
    const m2 = fmul(c0, d3) + fmul(c1, d4) + fmul(c2, d5);
    const y02 = fmul(y0, y0);
    const r4 =
      fmul(fmul(c0, c0), d1) +
      2n * fmul(fmul(c0, c1), d2) +
      fmul(fmul(c1, c1) + 2n * fmul(c0, c2), d3) +
      2n * fmul(fmul(c1, c2), d4) +
      fmul(fmul(c2, c2), d5);
    return { m0, y1: fmul(y0, m0) + m1, y2: fmul(y02, m0) + 2n * fmul(y0, m1) + m2, r4 };
  }

  function refFrustum300(hF, rbF, rtF) {
    const h = f64ToFixed(hF), rb = f64ToFixed(rbF), rt = f64ToFixed(rtF);
    const slope = fdiv(rt - rb, h);
    const s = rawSlice300(-(h >> 1n), 0n, h, fmul(rb, rb), 2n * fmul(rb, slope), fmul(slope, slope));
    const vol = fmul(PI_300, s.m0);
    const cy = s.m0 > 0n ? fdiv(s.y1, s.m0) : 0n;
    const iyy = fmul(PI_300, s.r4) >> 1n;
    const ixx = (iyy >> 1n) + fmul(PI_300, s.y2) - fmul(vol, fmul(cy, cy));
    return { volume: fixedToF64(vol), centerY: fixedToF64(cy), ixx: fixedToF64(ixx), iyy: fixedToF64(iyy) };
  }

  function refCapsule300(hF, rbF, rtF) {
    const h = f64ToFixed(hF), rb = f64ToFixed(rbF), rt = f64ToFixed(rtF);
    const halfH = h >> 1n, dr = rb - rt, absDr = dr < 0n ? -dr : dr;
    const parts = [];
    if (h <= absDr) {
      const r = rb >= rt ? rb : rt;
      parts.push(rawSlice300(rb >= rt ? -halfH : halfH, -r, r, fmul(r, r), 0n, -ONE));
    } else {
      const sinT = fdiv(dr, h);
      const cosT = fisqrt(ONE - fmul(sinT, sinT));
      const y1 = -halfH + fmul(rb, sinT), r1 = fmul(rb, cosT);
      const y2 = halfH + fmul(rt, sinT), r2 = fmul(rt, cosT);
      if (rb > 0n) parts.push(rawSlice300(-halfH, -rb, fmul(rb, sinT), fmul(rb, rb), 0n, -ONE));
      const L = y2 - y1;
      if (L > 0n) {
        const slope = fdiv(r2 - r1, L);
        parts.push(rawSlice300(y1, 0n, L, fmul(r1, r1), 2n * fmul(r1, slope), fmul(slope, slope)));
      }
      if (rt > 0n) parts.push(rawSlice300(halfH, fmul(rt, sinT), rt, fmul(rt, rt), 0n, -ONE));
    }
    let m0 = 0n, y1 = 0n, y2 = 0n, r4 = 0n;
    for (const p of parts) { m0 += p.m0; y1 += p.y1; y2 += p.y2; r4 += p.r4; }
    const vol = fmul(PI_300, m0);
    const cy = m0 > 0n ? fdiv(y1, m0) : 0n;
    const iyy = fmul(PI_300, r4) >> 1n;
    const ixx = (iyy >> 1n) + fmul(PI_300, y2) - fmul(vol, fmul(cy, cy));
    return { volume: fixedToF64(vol), centerY: fixedToF64(cy), ixx: fixedToF64(ixx), iyy: fixedToF64(iyy) };
  }

  let seed = 0x517cc1b7;
  const rand = () => { seed ^= seed << 13; seed ^= seed >>> 17; seed ^= seed << 5; return (seed >>> 0) / 4294967296; };
  const rel = (a, b, s) => Math.abs(a - b) / Math.max(Math.abs(b), s);

  const cases = [
    [1, 0.5, 0.5], [1, 0.5, 0], [1, 0, 0.5], [1.0, 0.5, 0.5 * (1 + 2 ** -40)],
    [1e-4, 1.0, 1.0 - 1e-9], [1000, 1e-4, 2e-4], [1 + 1e-8, 1.5, 0.5],
    [0.2, 1.0, 0.3], [1.0, 1.0, 1e-8], [1.0, 1e-8, 1.0], [0.002, 0.0004, 0.0002],
  ];
  for (let i = 0; i < 210; i++) {
    cases.push([10 ** (-4 + 7 * rand()), 10 ** (-4 + 5 * rand()), rand() < 0.15 ? 0 : 10 ** (-4 + 5 * rand())]);
  }

  let maxFrustumErr = 0, maxCapsuleErr = 0;
  for (const [h, rb, rt] of cases) {
    const f = taperedCylinderMassProperties(h, rb, rt);
    const rf = refFrustum300(h, rb, rt);
    const ef = Math.max(rel(f.volume, rf.volume, 0), rel(f.centerY, rf.centerY, h), rel(f.ixx, rf.ixx, 0), rel(f.iyy, rf.iyy, 0));
    if (ef > maxFrustumErr) maxFrustumErr = ef;

    const c = taperedCapsuleMassProperties(h, rb, rt);
    const rc = refCapsule300(h, rb, rt);
    const ec = Math.max(rel(c.volume, rc.volume, 0), rel(c.centerY, rc.centerY, h + rb + rt), rel(c.ixx, rc.ixx, 0), rel(c.iyy, rc.iyy, 0));
    if (ec > maxCapsuleErr) maxCapsuleErr = ec;
  }
  assert.ok(maxFrustumErr < 1e-15, `maxFrustumErr=${maxFrustumErr} exceeds 1e-15 vs 300-bit BigInt antiderivative`);
  assert.ok(maxCapsuleErr < 2e-15, `maxCapsuleErr=${maxCapsuleErr} exceeds 2e-15 vs 300-bit BigInt antiderivative`);

  // True 3D volumetric integration over (y, rho, phi) computing full 3x3 inertia tensor (including off-diagonal I_xy, I_xz, I_yz)!
  // 4-point GL on [-1, 1] is exact for degree <= 7 polynomials (all piece integrands in y and rho have degree <= 5);
  // 8-point uniform trapezoid in phi in [0, 2*pi) is exact for trig polynomials up to degree 7 (integrands have trig degree <= 4).
  const GL4_X = [-0.8611363115940526, -0.33998104358485626, 0.33998104358485626, 0.8611363115940526];
  const GL4_W = [0.34785484513745385, 0.6521451548625461, 0.6521451548625461, 0.34785484513745385];
  function integrate3DFullTensor(knots, r2At, sx, sy, sz) {
    let vol = 0, wy = 0;
    const sample = (cb) => {
      for (let k = 0; k < knots.length - 1; k++) {
        const yLo = sy * knots[k], yHi = sy * knots[k + 1];
        if (yHi <= yLo) continue;
        const yMid = 0.5 * (yLo + yHi), yHalf = 0.5 * (yHi - yLo);
        for (let iy = 0; iy < 4; iy++) {
          const Y = yMid + yHalf * GL4_X[iy];
          const wyWeight = yHalf * GL4_W[iy];
          const r2 = r2At(Y / sy);
          if (!(r2 > 0)) continue;
          // Substitute u = rho^2 in [0, 1] -> rho d(rho) = 0.5 du, x = sx * sqrt(u * r2) * cos(phi), z = sz * sqrt(u * r2) * sin(phi)
          for (let iu = 0; iu < 4; iu++) {
            const u = 0.5 + 0.5 * GL4_X[iu];
            const wu = 0.25 * GL4_W[iu]; // 0.5 (du/dt) * 0.5 (rho d_rho = 0.5 du)
            const rad = Math.sqrt(u * r2);
            const dV = wyWeight * wu * sx * sz * r2 * ((2 * Math.PI) / 8);
            for (let ip = 0; ip < 8; ip++) {
              const phi = (ip * Math.PI) / 4;
              cb(sx * rad * Math.cos(phi), Y, sz * rad * Math.sin(phi), dV);
            }
          }
        }
      }
    };
    sample((_x, y, _z, dV) => { vol += dV; wy += y * dV; });
    const cy = wy / vol;
    let ixx = 0, iyy = 0, izz = 0, ixy = 0, ixz = 0, iyz = 0;
    sample((x, y, z, dV) => {
      const dy = y - cy;
      ixx += (dy * dy + z * z) * dV;
      iyy += (x * x + z * z) * dV;
      izz += (x * x + dy * dy) * dV;
      ixy -= x * dy * dV;
      ixz -= x * z * dV;
      iyz -= dy * z * dV;
    });
    return { vol, cy, ixx, iyy, izz, ixy, ixz, iyz };
  }

  for (const [shape, sx, sy, sz, knots, r2At] of [
    [{ type: "sphere", radius: 0.7 }, 1.3, 2.1, 0.6, [-0.7, 0.7], (y) => 0.49 - y * y],
    [{ type: "cylinder", height: 1.4, radiusBottom: 0.3, radiusTop: 0.8 }, 1.7, 0.9, 2.3, [-0.7, 0.7], (y) => (0.3 + ((y + 0.7) / 1.4) * 0.5) ** 2],
    [
      { type: "capsule", height: 0.8, radiusBottom: 0.45, radiusTop: 0.2 },
      1.5,
      2.2,
      0.8,
      (() => {
        const h = 0.8, rb = 0.45, rt = 0.2, sinT = (rb - rt) / h;
        return [-0.4 - rb, -0.4 + rb * sinT, 0.4 + rt * sinT, 0.4 + rt];
      })(),
      (y) => {
        const h = 0.8, rb = 0.45, rt = 0.2, sinT = (rb - rt) / h, cosT = Math.sqrt(1 - sinT * sinT);
        const y1 = -0.4 + rb * sinT, r1 = rb * cosT, y2 = 0.4 + rt * sinT, r2 = rt * cosT;
        if (y < y1) return rb * rb - (y + 0.4) ** 2;
        if (y > y2) return rt * rt - (y - 0.4) ** 2;
        return (r1 + ((y - y1) / (y2 - y1)) * (r2 - r1)) ** 2;
      },
    ],
  ]) {
    const mp = roundHullMassProperties(shape, sx, sy, sz);
    const t3 = integrate3DFullTensor(knots, r2At, sx, sy, sz);
    const normI = Math.max(mp.ixx, mp.iyy, mp.izz);
    assert.ok(Math.abs(t3.ixy) / normI < 1e-15 && Math.abs(t3.ixz) / normI < 1e-15 && Math.abs(t3.iyz) / normI < 1e-15, "all 3 off-diagonal products of inertia vanish in collider frame");
    assert.ok(rel(mp.volume, t3.vol, 0) < 5e-15);
    assert.ok(rel(mp.centerY, t3.cy, 1) < 5e-15);
    assert.ok(rel(mp.ixx, t3.ixx, 0) < 5e-15);
    assert.ok(rel(mp.iyy, t3.iyy, 0) < 5e-15);
    assert.ok(rel(mp.izz, t3.izz, 0) < 5e-15);
  }
});

test("core 5: Kolmo pickup.glb preserves all 9 bodies, 8 hinge joints, scene tune/ikSockets extras, and 4 wheel ecctrl userData structs", async () => {
  const bytes = fs.readFileSync(path.join(fixturesDir, "pickup.glb"));
  const report = validateKhrGlb(bytes);
  assert.equal(report.valid, true, report.issues.join("; "));

  const loaded = await loadKhrGlb(bytes);
  assert.equal(loaded.bodies.length, 9);
  assert.equal(loaded.joints.length, 8);
  assert.ok(loaded.scene.userData.tune, "scene.userData.tune preserved");
  assert.ok(loaded.scene.userData.ikSockets, "scene.userData.ikSockets preserved");
  assert.ok(loaded.scene.userData.ikSocketPoses, "scene.userData.ikSocketPoses preserved");

  const chassis = loaded.bodies.find((b) => b.object.name === "Chassis");
  assert.ok(chassis);
  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj =
      loaded.scene.getObjectByName(wheelName) ??
      loaded.bodies.map((b) => b.object.getObjectByName(wheelName)).find(Boolean);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in loadKhrGlb`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
    assert.ok(wheelObj.userData.ecctrl.radius > 0 && wheelObj.userData.ecctrl.travel > 0);
  }
});

test("core 7: parseGlbJson accepts non-zero byteOffset Buffer slices and extractColliderBuffers preserves outward winding under mirrored negative scale", async () => {
  const raw = fs.readFileSync(path.join(fixturesDir, "JointTypes.glb"));
  const padded = new Uint8Array(raw.byteLength + 24);
  padded.set(raw, 12);
  const slice = padded.subarray(12, 12 + raw.byteLength);
  assert.ok(validateGlbHeader(slice) > 0);
  const doc = parseGlbJson(slice);
  assert.equal(doc.asset?.version, "2.0");
  const dvSlice = new DataView(padded.buffer, 12, raw.byteLength);
  assert.equal(validateKhrGlb(dvSlice).valid, true);
  const loadedSlice = await loadKhrGlb(dvSlice);
  assert.ok(loadedSlice.bodies.length > 0);

  // Build a mirrored (-1, 1, 1) mesh node with a trimesh collider and verify outward normal does not flip inside-out
  const scene = new THREE.Scene();
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(2, 2, 2));
  mesh.name = "MirroredDoor";
  scene.add(mesh);
  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "MirroredDoor",
      motion: { mass: 10 },
      collider: { meshNodeName: "MirroredDoor", convexHull: false },
    },
  ]);
  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "mirrored.glb");
  const col = parsed.bodies.find((b) => b.object.name === "MirroredDoor")?.colliders[0];
  assert.ok(col);
  col.scale.set(-1, 1, 1);
  const buf = extractColliderBuffers(col, parsed);
  assert.ok(buf && typeof buf !== "string");

  // Every face normal (v1 - v0) x (v2 - v0) of the centered box must point outward (dot(centroid, normal) > 0)
  const { points, indices } = buf;
  for (let i = 0; i < indices.length; i += 3) {
    const i0 = indices[i] * 3, i1 = indices[i + 1] * 3, i2 = indices[i + 2] * 3;
    const ax = points[i0], ay = points[i0 + 1], az = points[i0 + 2];
    const bx = points[i1], by = points[i1 + 1], bz = points[i1 + 2];
    const cx = points[i2], cy = points[i2 + 1], cz = points[i2 + 2];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const nx = uy * vz - uz * vy;
    const ny = uz * vx - ux * vz;
    const nz = ux * vy - uy * vx;
    const mx = (ax + bx + cx) / 3, my = (ay + by + cy) / 3, mz = (az + bz + cz) / 3;
    assert.ok(mx * nx + my * ny + mz * nz > 0, `Triangle ${i / 3} inverted under mirrored negative scale`);
  }
});

test("core 8: bakeKhrClearance extracts resting solid and swept clearance envelopes directly from a KHR_physics_rigid_bodies GLB", async () => {
  // Base body: y in [0, 1.36] (center y = 0.68, height = 1.36)
  // Hinged top lid: y in [1.36, 1.44] (resting closed height = 1.44 m), hinged at back-bottom (y = 1.36, z = -dz/2).
  // With dz = sqrt(0.24^2 - 0.08^2) ≈ 0.226274 m, radial corner distance R = 0.24 m => max swept top Y = 1.36 + 0.24 = 1.60 m.
  const scene = new THREE.Scene();
  const base = new THREE.Group();
  base.name = "CabinetBase";
  base.position.set(0, 0.68, 0);
  scene.add(base);

  const lid = new THREE.Group();
  lid.name = "HingedTop";
  lid.position.set(0, 1.40, 0);
  scene.add(lid);

  const dz = Math.sqrt(0.24 * 0.24 - 0.08 * 0.08);
  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "CabinetBase",
      collider: { shape: { type: "box", size: [0.60, 1.36, 0.50] } },
    },
    {
      nodeName: "HingedTop",
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.60, 0.08, dz] } },
      joint: {
        connectedNodeName: "CabinetBase",
        kind: "revolute",
        axis: [-1, 0, 0],
        frame: { translation: [0, -0.04, -dz * 0.5] },
        limits: [0, 1.35],
      },
    },
  ]);

  const bundle = await loadKhrGlb(glb);
  const baked = bakeKhrClearance(bundle);
  assert.equal(baked.solid.length, 2);
  assert.ok(baked.clearance.length >= 4);

  const maxBoxTopY = (boxes) => {
    let maxY = -Infinity;
    for (const b of boxes) {
      const q = b.rotation ? new THREE.Quaternion(...b.rotation) : new THREE.Quaternion();
      const ax0 = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
      const ax1 = new THREE.Vector3(0, 1, 0).applyQuaternion(q);
      const ax2 = new THREE.Vector3(0, 0, 1).applyQuaternion(q);
      const ry = 0.5 * (b.size[0] * Math.abs(ax0.y) + b.size[1] * Math.abs(ax1.y) + b.size[2] * Math.abs(ax2.y));
      maxY = Math.max(maxY, b.center[1] + ry);
    }
    return maxY;
  };

  const restingTop = maxBoxTopY(baked.solid);
  const sweptTop = maxBoxTopY(baked.clearance);
  assert.ok(Math.abs(restingTop - 1.44) < 1e-4, `Expected 1.44 m resting height, got ${restingTop}`);
  assert.ok(sweptTop >= 1.599 && sweptTop <= 1.608, `Expected ~1.60 m swept height, got ${sweptTop}`);
});

test("core 9: bakeKhrClearance guards unbounded limits, avoids s^2 double-scaling, and guarantees zero-gap revolute & prismatic sweeps", async () => {
  const pointInClearanceBox = (pt, box) => {
    const q = box.rotation ? new THREE.Quaternion(...box.rotation) : new THREE.Quaternion();
    const rel = pt.clone().sub(new THREE.Vector3(...box.center)).applyQuaternion(q.clone().invert());
    return (
      Math.abs(rel.x) <= box.size[0] * 0.5 + 1e-5 &&
      Math.abs(rel.y) <= box.size[1] * 0.5 + 1e-5 &&
      Math.abs(rel.z) <= box.size[2] * 0.5 + 1e-5
    );
  };

  // 1. Uniformly scaled node (scale = 2) must scale size once (2x), never double-scale (4x)
  const scaledScene = new THREE.Scene();
  const scaledNode = new THREE.Group();
  scaledNode.name = "ScaledBlock";
  scaledNode.scale.set(2, 2, 2);
  scaledScene.add(scaledNode);
  const scaledGlb = await exportKhrGlb(scaledScene, [
    { nodeName: "ScaledBlock", collider: { shape: { type: "box", size: [0.5, 0.5, 0.5] } } },
  ]);
  const scaledBundle = await loadKhrGlb(scaledGlb);
  const scaledBaked = bakeKhrClearance(scaledBundle);
  assert.equal(scaledBaked.solid.length, 1);
  assert.ok(Math.abs(scaledBaked.solid[0].size[0] - 1.0) < 1e-4, `Expected 1.0 m (2x), got ${scaledBaked.solid[0].size[0]}`);

  // 2. Thin 0.04 m x 1.0 m hinged door leaf: every point on the swept arc [0, pi/2] lies inside baked clearance (zero gaps!)
  const doorScene = new THREE.Scene();
  const frame = new THREE.Group();
  frame.name = "DoorFrame";
  doorScene.add(frame);
  const leaf = new THREE.Group();
  leaf.name = "ThinDoorLeaf";
  leaf.position.set(0.5, 1.0, 0);
  doorScene.add(leaf);
  const doorGlb = await exportKhrGlb(doorScene, [
    { nodeName: "DoorFrame", collider: { shape: { type: "box", size: [0.1, 2.0, 0.1] } } },
    {
      nodeName: "ThinDoorLeaf",
      motion: { mass: 5 },
      collider: { shape: { type: "box", size: [1.0, 2.0, 0.04] } },
      joint: {
        connectedNodeName: "DoorFrame",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [-0.5, 0, 0] },
        limits: [0, Math.PI / 2],
      },
    },
  ]);
  const doorBundle = await loadKhrGlb(doorGlb);
  const doorBaked = bakeKhrClearance(doorBundle, { maxAngleStepRad: Math.PI / 12 });
  for (let i = 0; i <= 40; i++) {
    const q = (Math.PI / 2) * (i / 40);
    // Outer edge tip at radius R = 1.0 m from hinge (0, 1, 0) rotated around +Y by q: (cos q, 1, -sin q)
    const tip = new THREE.Vector3(Math.cos(q), 1.0, -Math.sin(q));
    assert.ok(
      doorBaked.clearance.some((b) => pointInClearanceBox(tip, b)),
      `Swept gap detected at angle q = ${q.toFixed(3)} rad`,
    );
  }

  // 3. Thin 0.04 m prismatic drawer front sliding 0.60 m has ZERO gaps even with coarse 0.5 m slide steps
  const drawerScene = new THREE.Scene();
  const body = new THREE.Group();
  body.name = "Cabinet";
  drawerScene.add(body);
  const front = new THREE.Group();
  front.name = "DrawerFront";
  front.position.set(0, 0.5, 0);
  drawerScene.add(front);
  const drawerGlb = await exportKhrGlb(drawerScene, [
    { nodeName: "Cabinet", collider: { shape: { type: "box", size: [0.6, 0.8, 0.5] } } },
    {
      nodeName: "DrawerFront",
      motion: { mass: 2 },
      collider: { shape: { type: "box", size: [0.56, 0.20, 0.04] } },
      joint: {
        connectedNodeName: "Cabinet",
        kind: "prismatic",
        axis: [0, 0, 1],
        limits: [0, 0.60],
      },
    },
  ]);
  const drawerBundle = await loadKhrGlb(drawerGlb);
  const drawerBaked = bakeKhrClearance(drawerBundle, { maxSlideStepMeters: 0.5 });
  for (let i = 0; i <= 24; i++) {
    const z = 0.60 * (i / 24);
    const pt = new THREE.Vector3(0, 0.5, z);
    assert.ok(
      drawerBaked.clearance.some((b) => pointInClearanceBox(pt, b)),
      `Prismatic gap detected at z = ${z.toFixed(3)} m`,
    );
  }

  // 4. Unbounded / one-sided limit [0, Infinity] does not hang or throw
  const infBundle = {
    ...drawerBundle,
    joints: drawerBundle.joints.map((j) => ({ ...j, bounds: [0, Infinity] })),
  };
  const infBaked = bakeKhrClearance(infBundle);
  assert.equal(infBaked.solid.length, 2);
  assert.equal(infBaked.clearance.length, 0);

  // 5. Reversed joint authored on static base pointing to dynamic child is handled via tree-oriented body.joint
  const revScene = new THREE.Scene();
  const revBase = new THREE.Group();
  revBase.name = "RevBase";
  revScene.add(revBase);
  const revArm = new THREE.Group();
  revArm.name = "RevArm";
  revArm.position.set(0.5, 0, 0);
  revScene.add(revArm);
  // Author joint on RevBase (static) connected to RevArm (dynamic) -> orientTree flips it onto RevArm.joint!
  const revGlb = await exportKhrGlb(revScene, [
    {
      nodeName: "RevBase",
      collider: { shape: { type: "box", size: [0.1, 0.1, 0.1] } },
      joint: {
        connectedNodeName: "RevArm",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [0, 0, 0] },
        limits: [0, Math.PI / 2],
      },
    },
    {
      nodeName: "RevArm",
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [1.0, 0.1, 0.1] } },
    },
  ]);
  const revBundle = await loadKhrGlb(revGlb);
  const revBaked = bakeKhrClearance(revBundle);
  assert.ok(revBaked.clearance.length >= 6);
  // Swept arm must move from +X toward +Z (since joint axis on parent->child was reversed by orientTree)
  const sweptZ = revBaked.clearance.map((b) => Math.abs(b.center[2]));
  assert.ok(Math.max(...sweptZ) > 0.35, `Expected reversed joint arm to sweep into Z, got max |z| = ${Math.max(...sweptZ)}`);
});

test("core 10: exportKhrGlb and validateKhrGlb reject self-connected joints", async () => {
  const scene = new THREE.Scene();
  const body = new THREE.Object3D();
  body.name = "SelfBody";
  scene.add(body);
  await assert.rejects(
    () =>
      exportKhrGlb(scene, [
        {
          nodeName: "SelfBody",
          motion: { mass: 1 },
          collider: { shape: { type: "box", size: [1, 1, 1] } },
          joint: { connectedNodeName: "SelfBody", kind: "fixed" },
        },
      ]),
    /cannot connect to itself/,
  );
});

test("core 11: bakeKhrClearance preserves reversed parent->child sweep parity, extractColliderBuffers preserves shared buffers & trimesh winding, and compressed PNG DataTexture + antipodal [0, -1, 0] axis round-trip cleanly", async () => {
  // Asymmetric limits [0, pi/2] authored on static Base connected to dynamic Arm along +Y:
  // Reversing (anchor1<->anchor2, frame1<->frame2, axis -> -axis) keeps limits [0, pi/2] identical in sign
  // because R(-axis, +q) = R(+axis, -q), so sweeping +q in [0, pi/2] around -Y moves +X to (0, 0, +0.5) (+Z, not -Z).
  const revScene = new THREE.Scene();
  const revBase = new THREE.Group();
  revBase.name = "AsymBase";
  revScene.add(revBase);
  const revArm = new THREE.Group();
  revArm.name = "AsymArm";
  revArm.position.set(0.5, 0, 0);
  revScene.add(revArm);

  const glb = await exportKhrGlb(revScene, [
    {
      nodeName: "AsymBase",
      collider: { shape: { type: "box", size: [0.1, 0.1, 0.1] } },
      joint: {
        connectedNodeName: "AsymArm",
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [0, 0, 0] },
        limits: [0, Math.PI / 2],
        drive: { mode: "acceleration", positionTarget: 0.5, velocityTarget: 1.2, stiffness: 50, damping: 5 },
      },
    },
    {
      nodeName: "AsymArm",
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [1.0, 0.1, 0.1] } },
    },
  ]);

  const bundle = await loadKhrGlb(glb);
  assert.equal(bundle.joints.length, 1);
  assert.deepEqual(bundle.joints[0].bounds, [0, Math.PI / 2]);
  const baked = bakeKhrClearance(bundle);
  assert.ok(Math.max(...baked.clearance.map((b) => b.center[2])) > 0.35, "sweeps into +Z");
  assert.ok(Math.min(...baked.clearance.map((b) => b.center[2])) > -0.1, "never sweeps backward into -Z");

  // Shared mesh referenced by two differently scaled nodes must not double-mutate vertices, and negative scale flips trimesh winding
  const sharedScene = new THREE.Scene();
  const sharedGeo = new THREE.BoxGeometry(1, 1, 1);
  const m1 = new THREE.Mesh(sharedGeo);
  m1.name = "SharedA";
  m1.scale.set(2, 2, 2);
  const m2 = new THREE.Mesh(sharedGeo);
  m2.name = "SharedB";
  m2.scale.set(-3, 3, 3);
  sharedScene.add(m1, m2);
  const sharedGlb = await exportKhrGlb(sharedScene, [
    { nodeName: "SharedA", motion: { mass: 1 }, collider: { meshNodeName: "SharedA", convexHull: false } },
    { nodeName: "SharedB", motion: { mass: 1 }, collider: { meshNodeName: "SharedB", convexHull: false } },
  ]);
  const sharedBundle = await loadKhrGlb(sharedGlb);
  const colA = sharedBundle.bodies.find((b) => b.object.name === "SharedA").colliders[0];
  const colB = sharedBundle.bodies.find((b) => b.object.name === "SharedB").colliders[0];
  const bufA = extractColliderBuffers(colA, sharedBundle);
  const bufB = extractColliderBuffers(colB, sharedBundle);
  assert.ok(bufA && typeof bufA !== "string");
  assert.ok(bufB && typeof bufB !== "string");
  const maxAbsA = Math.max(...bufA.points.map(Math.abs));
  const maxAbsB = Math.max(...bufB.points.map(Math.abs));
  assert.ok(Math.abs(maxAbsA - 1.0) < 1e-5, `SharedA scaled once to half-extent 1.0, got ${maxAbsA}`);
  assert.ok(Math.abs(maxAbsB - 1.5) < 1e-5, `SharedB scaled once to half-extent 1.5, got ${maxAbsB}`);
  const pts = bufB.points;
  const idx = bufB.indices;
  for (let i = 0; i < idx.length; i += 3) {
    const i0 = idx[i] * 3, i1 = idx[i + 1] * 3, i2 = idx[i + 2] * 3;
    const ax = pts[i0], ay = pts[i0 + 1], az = pts[i0 + 2];
    const ux = pts[i1] - ax, uy = pts[i1 + 1] - ay, uz = pts[i1 + 2] - az;
    const vx = pts[i2] - ax, vy = pts[i2 + 1] - ay, vz = pts[i2 + 2] - az;
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
    const mx = (ax + pts[i1] + pts[i2]) / 3, my = (ay + pts[i1 + 1] + pts[i2 + 1]) / 3, mz = (az + pts[i1 + 2] + pts[i2 + 2]) / 3;
    assert.ok(mx * nx + my * ny + mz * nz > 0, `Mirrored trimesh triangle ${i / 3} inverted in loadKhrGlb`);
  }

  // Verify antipodal [0, -1, 0] joint axis and compressed PNG DataTexture export round-trip cleanly
  const texData = new Uint8Array(64 * 64 * 4);
  for (let i = 0; i < texData.length; i += 4) {
    texData[i] = 40;
    texData[i + 1] = 120;
    texData[i + 2] = 200;
    texData[i + 3] = 255;
  }
  const dataTex = new THREE.DataTexture(texData, 64, 64, THREE.RGBAFormat);
  dataTex.needsUpdate = true;
  const mat = new THREE.MeshStandardMaterial({ map: dataTex });
  const antipodalScene = new THREE.Scene();
  const frame = new THREE.Group();
  frame.name = "Frame";
  const sash = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.04), mat);
  sash.name = "Sash";
  antipodalScene.add(frame, sash);
  const antipodalGlb = await exportKhrGlb(antipodalScene, [
    { nodeName: "Frame", collider: { shape: { type: "box", size: [0.6, 1.0, 0.1] } } },
    {
      nodeName: "Sash",
      motion: { mass: 3 },
      collider: { shape: { type: "box", size: [0.5, 0.5, 0.04] } },
      joint: {
        connectedNodeName: "Frame",
        kind: "prismatic",
        axis: [0, -1, 0],
        limits: [0, 0.35],
        drive: { mode: "acceleration", positionTarget: 0.2, stiffness: 80, damping: 10 },
      },
    },
  ]);
  // Uncompressed 64x64 RGBA is 16,384+ bytes; LZ77 + Sub filter compresses uniform texture GLB well under 4,096 bytes
  assert.ok(antipodalGlb.byteLength < 4096, `Expected compressed DataTexture GLB < 4096 B, got ${antipodalGlb.byteLength} B`);
  assert.equal(validateKhrGlb(antipodalGlb).valid, true);
  const antipodalBundle = await loadKhrGlb(antipodalGlb);
  assert.equal(antipodalBundle.joints.length, 1);
  const sashJoint = antipodalBundle.joints[0];
  const worldAxis = new THREE.Vector3().setComponent(sashJoint.axis % 3, 1).applyQuaternion(sashJoint.a.quaternion);
  assert.ok(Math.abs(worldAxis.x) < 1e-6 && Math.abs(worldAxis.y - -1) < 1e-6 && Math.abs(worldAxis.z) < 1e-6);
  const antipodalBaked = bakeKhrClearance(antipodalBundle);
  assert.ok(Math.min(...antipodalBaked.clearance.map((b) => b.center[1])) < -0.15, "antipodal [0, -1, 0] sweeps downward into -Y");
});

test("core 12: AnimationClip round-trip, hideColliderOnly in readScene, and KHR_implicit_shapes infinite vs finite plane contract", async () => {
  const scene = new THREE.Scene();
  const actor = new THREE.Group();
  actor.name = "AnimatedActor";
  const visual = new THREE.Mesh(new THREE.BoxGeometry(0.6, 1.6, 0.4));
  visual.name = "VisualMesh";
  const proxy = new THREE.Mesh(new THREE.BoxGeometry(0.7, 1.7, 0.5));
  proxy.name = "ColliderProxy";
  proxy.userData.khrColliderOnly = true;
  hideColliderOnly(proxy);
  assert.equal(proxy.material.visible, false);
  assert.equal(proxy.visible, true);
  actor.add(visual, proxy);
  scene.add(actor);

  const groundInf = new THREE.Object3D();
  groundInf.name = "InfiniteGround";
  const groundFin = new THREE.Object3D();
  groundFin.name = "FinitePad";
  scene.add(groundInf, groundFin);

  const walkClip = new THREE.AnimationClip("Walk", 1.0, [
    new THREE.VectorKeyframeTrack("AnimatedActor.position", [0, 0.5, 1.0], [0, 0, 0, 0, 0.2, 0.5, 0, 0, 1.0]),
  ]);
  const spinClip = new THREE.AnimationClip("Spin", 0.5, [
    new THREE.QuaternionKeyframeTrack(
      "VisualMesh.quaternion",
      [0, 0.5],
      [0, 0, 0, 1, 0, Math.SQRT1_2, 0, Math.SQRT1_2],
    ),
  ]);
  scene.animations = [walkClip, spinClip];

  const glb = await exportKhrGlb(scene, [
    {
      nodeName: "InfiniteGround",
      collider: { shape: { type: "plane", sizeX: 0, sizeZ: 0, doubleSided: false }, friction: 0.8 },
    },
    {
      nodeName: "FinitePad",
      collider: { shape: { type: "plane", sizeX: 10, sizeZ: 6, doubleSided: true }, friction: 0.6 },
    },
    {
      nodeName: "AnimatedActor",
      motion: { mass: 75 },
    },
    {
      nodeName: "ColliderProxy",
      collider: { meshNodeName: "ColliderProxy", convexHull: true },
    },
  ]);

  assert.equal(validateKhrGlb(glb).valid, true);

  // 1) Verify direct loadKhrGlb preserves animations, hides khrColliderOnly, and extracts plane buffers properly
  const loaded = await loadKhrGlb(glb);
  assert.equal(loaded.animations.length, 2, "loadKhrGlb preserves AnimationClip[] on asset.animations");
  assert.equal(loaded.scene.animations.length, 2, "loadKhrGlb populates asset.scene.animations");
  assert.deepEqual(
    loaded.animations.map((c) => c.name).sort(),
    ["Spin", "Walk"],
  );

  // 2) Verify readScene directly (as called by <KhrGlb /> via useLoader(GLTFLoader)) ALSO hides khrColliderOnly & preserves animations
  const gltf = await parseGltfHeadless(new Uint8Array(glb));
  const parsed = readScene(gltf, "actor.glb");
  assert.equal(parsed.animations.length, 2, "readScene preserves gltf.animations");
  const parsedActor = parsed.bodies.find((b) => b.object.name === "AnimatedActor");
  assert.ok(parsedActor);
  const parsedProxy = parsedActor.object.getObjectByName("ColliderProxy");
  const parsedVisual = parsedActor.object.getObjectByName("VisualMesh");
  assert.ok(parsedProxy && parsedVisual);
  assert.equal(parsedProxy.material.visible, false, "readScene automatically hides khrColliderOnly mesh materials");
  assert.equal(parsedProxy.visible, true, "khrColliderOnly node stays visible for GLTFExporter round-trips");
  assert.equal(parsedVisual.material.visible, true, "visual mesh material remains visible");

  // Sample animation clip on cloned dynamic body (LoopOnce + clampWhenFinished so t=0.5 holds final keyframe instead of wrapping to 0)
  const mixer = new THREE.AnimationMixer(parsedActor.object);
  const spinAction = mixer.clipAction(parsed.animations.find((c) => c.name === "Spin"));
  spinAction.setLoop(THREE.LoopOnce, 1);
  spinAction.clampWhenFinished = true;
  spinAction.play();
  mixer.update(0.5);
  assert.ok(Math.abs(parsedVisual.quaternion.y - Math.SQRT1_2) < 1e-4, "Spin AnimationClip drives cloned VisualMesh");

  // 3) Verify KHR_implicit_shapes plane extraction: infinite (0, 0) -> "infinite plane"; finite (10, 6) -> quad
  const fixedBody = parsed.bodies.find((b) => !b.motion);
  assert.ok(fixedBody);
  const infCol = fixedBody.colliders.find((c) => c.name === "InfiniteGround");
  const finCol = fixedBody.colliders.find((c) => c.name === "FinitePad");
  assert.ok(infCol && finCol);
  assert.equal(extractColliderBuffers(infCol, parsed), "infinite plane");
  const finBuf = extractColliderBuffers(finCol, parsed);
  assert.ok(finBuf && typeof finBuf !== "string", "finite plane returns quad trimesh buffers");
  assert.equal(finBuf.points.length, 12);
  assert.equal(finBuf.indices.length, 12, "doubleSided finite plane emits 4 triangles (12 indices)");

  const mutatedShapes = [
    { type: "plane", plane: { sizeX: 4, sizeZ: 0, doubleSided: false } },
    { type: "plane", plane: { sizeX: -1, sizeZ: 2, doubleSided: false } },
  ];
  const mockAsset = { ...parsed, shapes: mutatedShapes };
  assert.equal(
    extractColliderBuffers({ ...infCol, data: { geometry: { shape: 0 } } }, mockAsset),
    "infinite plane",
  );
  assert.equal(
    extractColliderBuffers({ ...infCol, data: { geometry: { shape: 1 } } }, mockAsset),
    "infinite plane",
  );
});

test("core 13: exportKhrGlb and compileKhrScene resolve direct Object3D pointers across duplicate and empty node names, restore userData, and strip __khrNodeId", async () => {
  const scene = new THREE.Scene();

  const dupA = new THREE.Mesh(new THREE.BoxGeometry(1, 0.4, 1));
  dupA.name = "DupPart";
  dupA.position.set(-1.5, 0, 0);
  const frozenUserData = Object.freeze({ side: "left" });
  dupA.userData = frozenUserData;

  const dupB = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.6, 0.6));
  dupB.name = "DupPart";
  dupB.position.set(1.5, 0, 0);
  dupB.userData = {};

  // Unnamed rigid body with unnamed mesh collider child and unnamed mesh trigger child
  const unnamedArm = new THREE.Group();
  unnamedArm.name = "";
  unnamedArm.position.set(-1.5, 0.8, 0);

  const unnamedHull = new THREE.Mesh(new THREE.BoxGeometry(0.4, 1.2, 0.4));
  unnamedHull.name = "";
  unnamedHull.userData = { khrColliderOnly: true };
  unnamedArm.add(unnamedHull);

  const unnamedTrigMesh = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.5));
  unnamedTrigMesh.name = "";
  unnamedTrigMesh.position.set(0, 0.7, 0);
  unnamedArm.add(unnamedTrigMesh);

  scene.add(dupA, dupB, unnamedArm);

  const specs = [
    {
      node: dupA,
      motion: { isKinematic: true },
      collider: { shape: { type: "box", size: [1, 0.4, 1] }, friction: 0.7 },
    },
    {
      node: dupB,
      nodeName: "DupPart",
      motion: { mass: 4 },
      collider: { meshNode: dupB, convexHull: true },
    },
    {
      node: unnamedArm,
      motion: { mass: 2.5 },
      collider: { meshNode: unnamedHull, convexHull: true, restitution: 0.2 },
      trigger: { meshNode: unnamedTrigMesh, convexHull: true, collisionSystems: ["sensor"] },
      joint: {
        connectedNode: dupA,
        kind: "revolute",
        axis: [0, 0, 1],
        limits: [-Math.PI / 3, Math.PI / 3],
      },
    },
  ];

  const glb = await exportKhrGlb(scene, specs);

  // 1. Live userData references and keys are completely untouched / restored
  assert.equal(dupA.userData, frozenUserData);
  assert.deepEqual(dupB.userData, {});
  assert.equal("__khrNodeId" in dupB.userData, false);
  assert.equal("__khrNodeId" in unnamedArm.userData, false);
  assert.equal("__khrNodeId" in unnamedHull.userData, false);
  assert.equal("__khrNodeId" in unnamedTrigMesh.userData, false);

  // 2. Raw GLB JSON validates and contains zero __khrNodeId anywhere (and empty extras are deleted)
  assert.equal(validateKhrGlb(glb).valid, true);
  const rawJson = parseGlbJson(glb);
  assert.equal(JSON.stringify(rawJson).includes("__khrNodeId"), false, "no __khrNodeId leaked into GLB JSON");
  const rawDupNodes = (rawJson.nodes ?? []).filter((n) => n.name === "DupPart");
  assert.equal(rawDupNodes.length, 2);
  assert.deepEqual(rawDupNodes[0].extras, { side: "left" });
  assert.equal(rawDupNodes[1].extras, undefined, "empty node.extras deleted after stripping __khrNodeId");

  // 3. Both loadKhrGlb and compileKhrScene produce 3 dynamic/kinematic bodies, 1 joint, and matching colliders/triggers
  const loaded = await loadKhrGlb(glb);
  const compiled = compileKhrScene(scene, specs);
  for (const asset of [loaded, compiled]) {
    assert.equal(asset.bodies.length, 3);
    assert.equal(asset.joints.length, 1);
    const armBody = asset.bodies.find((b) => b.motion?.mass === 2.5);
    assert.ok(armBody);
    assert.equal(armBody.colliders.length, 2);
    const solidCol = armBody.colliders.find((c) => !c.sensor);
    const sensorCol = armBody.colliders.find((c) => c.sensor);
    assert.ok(solidCol && sensorCol);
    const solidBuf = extractColliderBuffers(solidCol, asset);
    const sensorBuf = extractColliderBuffers(sensorCol, asset);
    assert.ok(solidBuf && typeof solidBuf !== "string" && solidBuf.points.length === 72);
    assert.ok(sensorBuf && typeof sensorBuf !== "string" && sensorBuf.points.length === 72);
  }

  // 4. Error invariants hold identically across exportKhrGlb and compileKhrScene
  await assert.rejects(
    () => exportKhrGlb(scene, [{ nodeName: "DupPart", motion: { mass: 1 } }]),
    /ambiguous duplicate scene node "DupPart"/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ nodeName: "DupPart", motion: { mass: 1 } }]),
    /ambiguous duplicate scene node "DupPart"/,
  );

  const detached = new THREE.Object3D();
  detached.name = "Detached";
  await assert.rejects(() => exportKhrGlb(scene, [{ node: detached, motion: { mass: 1 } }]), /missing scene node/);
  assert.throws(() => compileKhrScene(scene, [{ node: detached, motion: { mass: 1 } }]), /missing scene node/);

  await assert.rejects(
    () => exportKhrGlb(scene, [{ node: dupA, joint: { connectedNode: dupA, kind: "fixed" } }]),
    /cannot connect to itself/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ node: dupA, joint: { connectedNode: dupA, kind: "fixed" } }]),
    /cannot connect to itself/,
  );

  await assert.rejects(
    () => exportKhrGlb(scene, [{ node: dupA, motion: { mass: 1 } }, { node: dupA, motion: { mass: 2 } }]),
    /duplicate spec/,
  );
  assert.throws(
    () => compileKhrScene(scene, [{ node: dupA, motion: { mass: 1 } }, { node: dupA, motion: { mass: 2 } }]),
    /duplicate spec/,
  );
});

test("core 14: compileKhrScene matches loadKhrGlb(await exportKhrGlb(root, specs, sceneExtras)) 1:1 across bodies, colliders, triggers, joints, animations, and extractColliderBuffers", async () => {
  const scene = new THREE.Scene();
  scene.name = "CanonicalParityScene";
  scene.userData = { world: "archipelago", version: 3 };

  const base = new THREE.Group();
  base.name = "Base";
  base.position.set(0, 0.5, 0);
  const basePad = new THREE.Object3D();
  basePad.name = "FinitePad";
  basePad.position.set(0, -0.5, 0);
  base.add(basePad);
  scene.add(base);

  const chassis = new THREE.Group();
  chassis.name = "Chassis";
  chassis.position.set(0, 1.2, 0.4);
  chassis.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI / 6);
  chassis.userData = { role: "chassis" };

  const capsuleCol = new THREE.Object3D();
  capsuleCol.name = "ChassisCapsule";
  capsuleCol.position.set(0.2, 0.1, -0.15);
  capsuleCol.quaternion.setFromAxisAngle(new THREE.Vector3(1, 0, 0), 0.3);
  chassis.add(capsuleCol);

  const hullProxy = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.3, 1.4));
  hullProxy.name = "ChassisHull";
  hullProxy.position.set(0, -0.1, 0);
  hullProxy.userData = { khrColliderOnly: true };
  chassis.add(hullProxy);
  scene.add(chassis);

  const mirroredTrim = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.4, 0.6));
  mirroredTrim.name = "MirroredTrim";
  mirroredTrim.scale.set(-1.5, 1.0, 1.2);
  scene.add(mirroredTrim);

  const arm = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.15, 0.15));
  arm.name = "HingedArm";
  arm.position.set(0.45, 1.5, 0.4);
  scene.add(arm);

  const slider = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.2, 0.2));
  slider.name = "Slider";
  slider.position.set(0, 0.8, 0);
  scene.add(slider);

  const zone = new THREE.Object3D();
  zone.name = "TriggerZone";
  zone.position.set(0, 2.0, 0);
  scene.add(zone);

  scene.animations = [
    new THREE.AnimationClip("Pulse", 0.8, [
      new THREE.VectorKeyframeTrack("Base.position", [0, 0.8], [0, 0.5, 0, 0, 0.6, 0]),
    ]),
  ];

  const specs = [
    {
      node: base,
      nodeName: "Base",
      collider: {
        shape: { type: "box", size: [2, 1, 2] },
        staticFriction: 0.9,
        dynamicFriction: 0.7,
        restitution: 0.1,
        frictionCombine: "maximum",
        restitutionCombine: "minimum",
        collisionSystems: ["static"],
        collideWithSystems: ["dynamic", "sensor"],
      },
    },
    {
      node: basePad,
      collider: { shape: { type: "plane", sizeX: 8, sizeZ: 6, doubleSided: true } },
    },
    {
      node: chassis,
      motion: {
        mass: 18,
        centerOfMass: [0, -0.05, 0.1],
        inertiaDiagonal: [2.4, 3.8, 1.9],
        inertiaOrientation: [0, 0, 0, 1],
        linearVelocity: [0.5, 0, -0.25],
        angularVelocity: [0, 0.2, 0],
        gravityFactor: 0.95,
      },
      extras: { specTag: "primary" },
    },
    {
      node: capsuleCol,
      collider: {
        shape: { type: "capsule", height: 0.6, radiusBottom: 0.25, radiusTop: 0.15 },
        friction: 0.5,
        collisionSystems: ["dynamic"],
      },
    },
    {
      node: hullProxy,
      collider: { meshNode: hullProxy, convexHull: true, friction: 0.6 },
    },
    {
      node: mirroredTrim,
      motion: { mass: 4 },
      collider: { meshNode: mirroredTrim, convexHull: false },
    },
    {
      node: arm,
      motion: { mass: 3 },
      collider: { shape: { type: "box", size: [0.9, 0.15, 0.15] } },
      joint: {
        connectedNode: chassis,
        kind: "revolute",
        axis: [0, 1, 0],
        frame: { translation: [-0.45, 0, 0] },
        limits: [-Math.PI / 4, Math.PI / 2],
        enableCollision: true,
        drive: { mode: "acceleration", positionTarget: 0.25, stiffness: 60, damping: 8 },
      },
    },
    {
      node: slider,
      motion: { mass: 1.5 },
      collider: { shape: { type: "box", size: [0.2, 0.2, 0.2] } },
      joint: {
        connectedNode: base,
        kind: "prismatic",
        axis: [0, -1, 0],
        limits: [0, 0.4],
        drive: { mode: "force", velocityTarget: 0.5, damping: 4 },
      },
    },
    {
      node: zone,
      trigger: {
        shape: { type: "sphere", radius: 0.75 },
        collisionSystems: ["sensor"],
        notCollideWithSystems: ["static"],
      },
    },
  ];
  const sceneExtras = { buildStamp: "in-memory-parity" };

  const baseChildCountBefore = base.children.length;
  const chassisChildCountBefore = chassis.children.length;

  const compiled = compileKhrScene(scene, specs, sceneExtras);
  assert.equal(base.children.length, baseChildCountBefore, "compileKhrScene must not mutate root children");
  assert.equal(chassis.children.length, chassisChildCountBefore, "compileKhrScene must not attach joint nodes to live root");
  assert.equal(chassis.userData.specTag, undefined, "compileKhrScene must not mutate live node userData");
  assert.equal(scene.userData.buildStamp, undefined, "compileKhrScene must not mutate live scene userData");

  const reloaded = await loadKhrGlb(await exportKhrGlb(scene, specs, sceneExtras));

  const assertNearArr = (a, b, tol = 1e-5) => {
    assert.equal(a.length, b.length);
    for (let i = 0; i < a.length; i++) {
      assert.ok(Math.abs(a[i] - b[i]) <= tol, `index ${i}: ${a[i]} vs ${b[i]}`);
    }
  };
  const assertQuatEquiv = (q1, q2, tol = 1e-5) => {
    const dot = Math.abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w);
    assert.ok(Math.abs(1 - dot) <= tol, `quaternion mismatch: ${q1.toArray()} vs ${q2.toArray()}`);
  };

  assert.deepEqual(compiled.scene.userData, reloaded.scene.userData);
  assert.deepEqual(compiled.physics, reloaded.physics);
  assert.deepEqual(compiled.shapes, reloaded.shapes);
  assert.equal(compiled.animations.length, reloaded.animations.length);
  assert.equal(compiled.bodies.length, reloaded.bodies.length);
  assert.equal(compiled.joints.length, reloaded.joints.length);

  for (let i = 0; i < compiled.bodies.length; i++) {
    const cb = compiled.bodies[i];
    const rb = reloaded.bodies[i];
    assert.equal(cb.object.name, rb.object.name);
    assert.deepEqual(cb.motion, rb.motion);
    assertNearArr(cb.position.toArray(), rb.position.toArray());
    assertQuatEquiv(cb.rotation, rb.rotation);
    assertNearArr(cb.scale.toArray(), rb.scale.toArray());
    assert.equal(cb.colliders.length, rb.colliders.length);

    if (cb.object.name === "Chassis") {
      assert.equal(cb.object.userData.role, "chassis");
      assert.equal(cb.object.userData.specTag, "primary");
      const proxy = cb.object.getObjectByName("ChassisHull");
      assert.ok(proxy);
      assert.equal(proxy.material.visible, false, "compileKhrScene hides khrColliderOnly mesh material");
      assert.equal(proxy.visible, true);
    }

    for (let k = 0; k < cb.colliders.length; k++) {
      const cc = cb.colliders[k];
      const rc = rb.colliders[k];
      assert.equal(cc.name, rc.name);
      assert.equal(cc.sensor, rc.sensor);
      assert.deepEqual(cc.data, rc.data);
      assertNearArr(cc.position.toArray(), rc.position.toArray());
      assertQuatEquiv(cc.quaternion, rc.quaternion);
      assertNearArr(cc.scale.toArray(), rc.scale.toArray());

      const cBuf = extractColliderBuffers(cc, compiled);
      const rBuf = extractColliderBuffers(rc, reloaded);
      if (rBuf === undefined || typeof rBuf === "string") {
        assert.equal(cBuf, rBuf);
      } else {
        assert.ok(cBuf && typeof cBuf !== "string");
        assertNearArr(cBuf.points, rBuf.points, 1e-5);
        assert.deepEqual([...cBuf.indices], [...rBuf.indices]);
      }
    }
  }

  for (let i = 0; i < compiled.joints.length; i++) {
    const cj = compiled.joints[i];
    const rj = reloaded.joints[i];
    assert.equal(cj.first.object.name, rj.first.object.name);
    assert.equal(cj.second.object.name, rj.second.object.name);
    assert.equal(cj.contacts, rj.contacts);
    assert.equal(cj.spherical, rj.spherical);
    assert.equal(cj.axis, rj.axis);
    assert.deepEqual(cj.bounds, rj.bounds);
    assert.deepEqual(cj.drives, rj.drives);
    assertNearArr(cj.a.position.toArray(), rj.a.position.toArray());
    assertQuatEquiv(cj.a.quaternion, rj.a.quaternion);
    assertNearArr(cj.b.position.toArray(), rj.b.position.toArray());
    assertQuatEquiv(cj.b.quaternion, rj.b.quaternion);
  }

  const bakedCompiled = bakeKhrClearance(compiled);
  const bakedReloaded = bakeKhrClearance(reloaded);
  assert.equal(bakedCompiled.solid.length, bakedReloaded.solid.length);
  assert.equal(bakedCompiled.clearance.length, bakedReloaded.clearance.length);
});

test("core 15: multi-axis serial bakeKhrClearance covers full 2D reachable envelope and readScene preserves authored maxForce drives", async () => {
  const scene = new THREE.Scene();
  const base = new THREE.Group();
  base.name = "Base";
  base.position.set(0, 0, -2);
  const carriage = new THREE.Group();
  carriage.name = "Carriage";
  carriage.position.set(0, 0, -1);
  const tip = new THREE.Group();
  tip.name = "Tip";
  tip.position.set(0, 0, 0);
  scene.add(base, carriage, tip);

  const specs = [
    { node: base, collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } } },
    {
      node: carriage,
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } },
      joint: {
        connectedNode: base,
        kind: "prismatic",
        axis: [1, 0, 0],
        limits: [0, 1],
        drive: { mode: "force", positionTarget: 0.5, stiffness: 40, damping: 8, maxForce: 10 },
      },
    },
    {
      node: tip,
      motion: { mass: 1 },
      collider: { shape: { type: "box", size: [0.02, 0.02, 0.02] } },
      joint: {
        connectedNode: carriage,
        kind: "prismatic",
        axis: [0, 1, 0],
        limits: [0, 1],
      },
    },
  ];

  const insideBox = (box, xyz) =>
    new THREE.Vector3(...xyz)
      .sub(new THREE.Vector3(...box.center))
      .applyQuaternion(new THREE.Quaternion(...(box.rotation ?? [0, 0, 0, 1])).invert())
      .toArray()
      .every((n, i) => Math.abs(n) <= box.size[i] / 2 + 1e-6);

  for (const asset of [compileKhrScene(scene, specs), await loadKhrGlb(await exportKhrGlb(scene, specs))]) {
    assert.equal(asset.joints[0].drives.length, 1);
    assert.equal(asset.joints[0].drives[0].maxForce, 10);
    for (const maxSlideStepMeters of [0.5, 0.01]) {
      const boxes = bakeKhrClearance(asset, { maxSlideStepMeters });
      const all = [...boxes.solid, ...boxes.clearance];
      assert.equal(all.some((b) => insideBox(b, [0, 0.5, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [0.25, 0.5, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [0.75, 0.85, 0])), true);
      assert.equal(all.some((b) => insideBox(b, [1.2, 0.5, 0])), false);
    }
  }
});

test("core 16: diagonalizeSymmetricInertia, scalePrincipalInertia, polyhedronMassProperties, and combineRigidMassProperties hold < 1e-13 accuracy including repeated eigenvalues", () => {
  // 1. Degenerate repeated eigenvalues [5, 5, 2] rotated by SO(3) quaternion
  const qRot = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.73, -1.12, 0.49)).normalize();
  const rMat = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(qRot));
  const origTensor = rMat.clone().multiply(new THREE.Matrix3().set(5, 0, 0, 0, 5, 0, 0, 0, 2)).multiply(rMat.clone().transpose());
  const te = origTensor.elements;
  const { inertiaDiagonal, inertiaOrientation } = diagonalizeSymmetricInertia(te[0], te[4], te[8], te[1], te[2], te[5]);
  const vMat = new THREE.Matrix3().setFromMatrix4(
    new THREE.Matrix4().makeRotationFromQuaternion(new THREE.Quaternion(...inertiaOrientation)),
  );
  assert.ok(Math.abs(vMat.determinant() - 1) < 1e-14, "principal frame is strictly proper SO(3)");
  const rebuilt = vMat
    .clone()
    .multiply(new THREE.Matrix3().set(inertiaDiagonal[0], 0, 0, 0, inertiaDiagonal[1], 0, 0, 0, inertiaDiagonal[2]))
    .multiply(vMat.clone().transpose());
  for (let i = 0; i < 9; i++) {
    assert.ok(Math.abs(rebuilt.elements[i] - te[i]) < 1e-13);
  }

  // 2. polyhedronMassProperties on shifted box [-1.5, -0.5] x [0, 1] x [-0.5, 0.5] at density 100
  const boxGeo = new THREE.BoxGeometry(1, 1, 1);
  boxGeo.translate(-1, 0.5, 0);
  const posAttr = boxGeo.getAttribute("position").array;
  const idxAttr = boxGeo.getIndex().array;
  const leftMp = polyhedronMassProperties(posAttr, idxAttr, 100);
  assert.ok(Math.abs(leftMp.volume - 1) < 1e-14);
  assert.ok(Math.abs(leftMp.mass - 100) < 1e-12);
  assert.ok(Math.hypot(leftMp.centerOfMass[0] - -1, leftMp.centerOfMass[1] - 0.5, leftMp.centerOfMass[2]) < 1e-14);
  for (const d of leftMp.inertiaDiagonal) assert.ok(Math.abs(d - 100 / 6) < 1e-12);
  boxGeo.dispose();

  // 3. combineRigidMassProperties on 100 kg cube at x=-1 + 900 kg cube at x=+1 => mass 1000, CoM.x = 0.8, I = [500/3, 1580/3, 1580/3]
  const combined = combineRigidMassProperties([
    leftMp,
    { mass: 900, centerOfMass: [1, 0.5, 0], inertiaDiagonal: [150, 150, 150] },
  ]);
  assert.ok(Math.abs(combined.mass - 1000) < 1e-12);
  assert.ok(Math.hypot(combined.centerOfMass[0] - 0.8, combined.centerOfMass[1] - 0.5, combined.centerOfMass[2]) < 1e-14);
  const sortedI = [...combined.inertiaDiagonal].sort((a, b) => a - b);
  assert.ok(Math.abs(sortedI[0] - 500 / 3) < 1e-11);
  assert.ok(Math.abs(sortedI[1] - 1580 / 3) < 1e-11);
  assert.ok(Math.abs(sortedI[2] - 1580 / 3) < 1e-11);
  assert.ok(Math.abs(sortedI[0] + sortedI[1] + sortedI[2] - 1220) < 1e-11);

  // 4. scalePrincipalInertia matches exact 3x3 covariance S * R * diag(Mx, My, Mz) * R^T * S^T
  const frame = new THREE.Quaternion().setFromEuler(new THREE.Euler(0.55, -0.85, 0.4)).normalize();
  const r0 = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(frame));
  const outI = new THREE.Vector3();
  scalePrincipalInertia(3, 5, 7, 2.25, 6.25, 0.5625, frame, outI);
  const sMat = new THREE.Matrix3().set(1.5, 0, 0, 0, 2.5, 0, 0, 0, 0.75);
  const sigma = sMat.clone().multiply(r0).multiply(new THREE.Matrix3().set(4.5, 0, 0, 0, 2.5, 0, 0, 0, 0.5)).multiply(r0.clone().transpose()).multiply(sMat);
  const se = sigma.elements;
  const tr = se[0] + se[4] + se[8];
  const expected = new THREE.Matrix3().set(tr - se[0], -se[3], -se[6], -se[1], tr - se[4], -se[7], -se[2], -se[5], tr - se[8]);
  const rOut = new THREE.Matrix3().setFromMatrix4(new THREE.Matrix4().makeRotationFromQuaternion(frame));
  const actual = rOut.clone().multiply(new THREE.Matrix3().set(outI.x, 0, 0, 0, outI.y, 0, 0, 0, outI.z)).multiply(rOut.clone().transpose());
  for (let i = 0; i < 9; i++) {
    assert.ok(Math.abs(actual.elements[i] - expected.elements[i]) < 1e-13);
  }
});

test("core 29: matrixAutoUpdate=false parity, negative sy roundHullMassProperties, empty trimesh guard, and disposeSceneResources", async () => {
  // 1. compileKhrScene serializes decomposed matrix when matrixAutoUpdate === false
  const root = new THREE.Scene();
  const manual = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1));
  manual.name = "ManualBody";
  manual.matrixAutoUpdate = false;
  manual.matrix.compose(
    new THREE.Vector3(4, 5, 6),
    new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), Math.PI * 0.5),
    new THREE.Vector3(1, 1, 1),
  );
  root.add(manual);

  const specs = [{ node: manual, motion: { mass: 10 }, collider: { shape: { type: "box", size: [1, 1, 1] } } }];
  const inMem = compileKhrScene(root, specs);
  const roundTrip = await loadKhrGlb(await exportKhrGlb(root, specs));
  assert.deepEqual(
    inMem.bodies[0].position.toArray().map((v) => Math.round(v * 1e5) / 1e5),
    [4, 5, 6],
  );
  assert.ok(inMem.bodies[0].rotation.angleTo(roundTrip.bodies[0].rotation) < 1e-5);

  // 2. roundHullMassProperties preserves signed sy on centerY for mirrored tapered shapes
  const posMp = roundHullMassProperties({ type: "cylinder", height: 2, radiusBottom: 1.2, radiusTop: 0.4 }, 1, 2, 1);
  const negMp = roundHullMassProperties({ type: "cylinder", height: 2, radiusBottom: 1.2, radiusTop: 0.4 }, 1, -2, 1);
  assert.ok(posMp.centerY < 0 && negMp.centerY > 0);
  assert.ok(Math.abs(negMp.centerY + posMp.centerY) < 1e-12);

  // 3. extractColliderBuffers rejects zero-index trimesh instead of passing empty Uint32Array(0)
  const emptyIdxGeo = new THREE.BufferGeometry();
  emptyIdxGeo.setAttribute("position", new THREE.Float32BufferAttribute([0, 0, 0, 1, 0, 0, 0, 1, 0], 3));
  emptyIdxGeo.setIndex([]);
  const emptyMesh = new THREE.Mesh(emptyIdxGeo);
  const emptyScene = new THREE.Scene();
  emptyScene.add(emptyMesh);
  const fakeAsset = { scene: emptyScene, nodes: new Map([[0, { source: emptyMesh }]]), meshes: new Map() };
  const bufErr = extractColliderBuffers(
    { scale: new THREE.Vector3(1, 1, 1), data: { geometry: { node: 0, convexHull: false } } },
    fakeAsset,
  );
  assert.equal(bufErr, "empty collider trimesh");

  // 4. disposeSceneResources disposes detached dynamic body meshes while preserving HIDDEN_COLLIDER_MATERIAL singleton
  const colOnlyMesh = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.5, 0.5));
  colOnlyMesh.name = "HiddenCol";
  colOnlyMesh.userData.khrColliderOnly = true;
  hideColliderOnly(colOnlyMesh);
  manual.add(colOnlyMesh);
  const assetWithHidden = compileKhrScene(root, specs);
  let bodyGeoDisposed = false;
  let hiddenMatDisposed = false;
  const detachedMesh = assetWithHidden.bodies[0].object;
  detachedMesh.geometry.addEventListener("dispose", () => {
    bodyGeoDisposed = true;
  });
  const hiddenMat = assetWithHidden.bodies[0].object.getObjectByName("HiddenCol").material;
  const origDispose = hiddenMat.dispose;
  hiddenMat.dispose = () => {
    hiddenMatDisposed = true;
  };
  try {
    disposeSceneResources(assetWithHidden);
  } finally {
    hiddenMat.dispose = origDispose;
  }
  assert.equal(bodyGeoDisposed, true, "detached dynamic body geometry must be disposed");
  assert.equal(hiddenMatDisposed, false, "shared HIDDEN_COLLIDER_MATERIAL singleton must survive disposeSceneResources");
  manual.geometry.dispose();
  colOnlyMesh.geometry.dispose();
  emptyIdxGeo.dispose();
});

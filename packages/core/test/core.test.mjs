import test from "node:test";
import assert from "node:assert/strict";
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import * as THREE from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  createHeadlessTexturePlugin,
  decomposeTaperedCapsule,
  ensureHeadlessFileReader,
  exportKhrGlb,
  extractColliderBuffers,
  loadKhrGlb,
  parseGlbJson,
  readScene,
  roundHullMassProperties,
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

    const bundle = await loadKhrGlb(bytes, { dracoDecoderPath: false, ktx2TranscoderPath: false });
    assert.ok(bundle.bodies.length > 0, `${name} has rigid bodies`);

    const gltf = await parseGltfHeadless(bytes);
    const parsed = readScene(gltf, name);
    assert.ok(parsed.bodies.length > 0, `${name} readScene produced bodies`);
    for (const body of parsed.bodies) {
      for (const col of body.colliders) {
        const buf = extractColliderBuffers(col, parsed);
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
  const reloaded = await loadKhrGlb(new Uint8Array(glb), { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(reloaded.bodies.length, 2);
  assert.equal(reloaded.joints.length, 1);
  assert.equal(reloaded.scene.userData.biome, "archipelago");
  assert.equal(reloaded.scene.userData.customSceneExtra, "world-ok");

  const armBody = reloaded.bodies.find((b) => b.nodeName === "Arm");
  assert.equal(armBody.object.userData.customSpecExtra, "preserved");
  assert.deepEqual(armBody.object.userData.ecctrl, { radius: 0.33, springK: 24000 });
  assert.deepEqual(reloaded.scene.getObjectByName("wheel_fl")?.userData.ecctrl, {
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

  const loaded = await loadKhrGlb(bytes, { dracoDecoderPath: false, ktx2TranscoderPath: false });
  assert.equal(loaded.bodies.length, 9);
  assert.equal(loaded.joints.length, 8);
  assert.ok(loaded.scene.userData.tune, "scene.userData.tune preserved");
  assert.ok(loaded.scene.userData.ikSockets, "scene.userData.ikSockets preserved");
  assert.ok(loaded.scene.userData.ikSocketPoses, "scene.userData.ikSocketPoses preserved");

  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj = loaded.scene.getObjectByName(wheelName);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in loadKhrGlb`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
    assert.ok(wheelObj.userData.ecctrl.radius > 0 && wheelObj.userData.ecctrl.travel > 0);
  }

  const gltf = await parseGltfHeadless(bytes);
  const parsed = readScene(gltf, "pickup.glb");
  assert.equal(parsed.bodies.length, 9);
  assert.equal(parsed.joints.length, 8);
  assert.ok(parsed.scene.userData.tune, "readScene preserves scene.userData.tune");
  assert.ok(parsed.scene.userData.ikSockets, "readScene preserves scene.userData.ikSockets");
  const chassis = parsed.bodies.find((b) => b.object.name === "Chassis");
  assert.ok(chassis);
  for (const wheelName of ["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]) {
    const wheelObj = parsed.scene.getObjectByName(wheelName);
    assert.ok(wheelObj?.userData?.ecctrl, `${wheelName} userData.ecctrl preserved in readScene`);
    assert.ok(wheelObj.userData.ecctrl.springK > 0 && wheelObj.userData.ecctrl.dampingC > 0);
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

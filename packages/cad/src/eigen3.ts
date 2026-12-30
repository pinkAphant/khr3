import type { KhrImplicitShape } from "@khr3/core";
import { type BufferAttribute, type BufferGeometry, Matrix4, Quaternion, Vector3 } from "three";
import type { Quat, Vec3 } from "./types.js";

/** Symmetric 3x3 matrix stored as `[m00, m01, m02, m11, m12, m22]`. */
export type SymMat3 = [number, number, number, number, number, number];

export interface Eigen3Result {
  values: Vec3;
  /** Orthonormal right-handed column eigenvectors `[v0, v1, v2]` with `det = +1`. */
  vectors: [Vec3, Vec3, Vec3];
  /** Canonical (`w >= 0`) rotation quaternion from principal frame to local frame. */
  quat: Quat;
}

/**
 * Scale-normalized 3x3 symmetric Jacobi eigensolver (`A = V * diag(values) * V^T`),
 * immune to subnormal/large-magnitude overflow and enforcing `det(V) = +1` (`SO(3)`).
 */
export function eigenSymmetric3(
  m00: number,
  m01: number,
  m02: number,
  m11: number,
  m12: number,
  m22: number,
): Eigen3Result {
  const scale = Math.max(
    Math.abs(m00),
    Math.abs(m01),
    Math.abs(m02),
    Math.abs(m11),
    Math.abs(m12),
    Math.abs(m22),
  );
  if (!(scale > 0) || !Number.isFinite(scale)) {
    return {
      values: [0, 0, 0],
      vectors: [
        [1, 0, 0],
        [0, 1, 0],
        [0, 0, 1],
      ],
      quat: [0, 0, 0, 1],
    };
  }

  const invScale = 1 / scale;
  const a: [
    [number, number, number],
    [number, number, number],
    [number, number, number],
  ] = [
    [m00 * invScale, m01 * invScale, m02 * invScale],
    [m01 * invScale, m11 * invScale, m12 * invScale],
    [m02 * invScale, m12 * invScale, m22 * invScale],
  ];
  const v: [
    [number, number, number],
    [number, number, number],
    [number, number, number],
  ] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];

  for (let iter = 0; iter < 32; iter++) {
    const a01 = Math.abs(a[0][1]);
    const a02 = Math.abs(a[0][2]);
    const a12 = Math.abs(a[1][2]);
    let p: 0 | 1 = 0;
    let q: 1 | 2 = 1;
    let maxOff = a01;
    if (a02 > maxOff) {
      p = 0;
      q = 2;
      maxOff = a02;
    }
    if (a12 > maxOff) {
      p = 1;
      q = 2;
      maxOff = a12;
    }
    if (maxOff <= 1e-15) break;

    const app = a[p][p];
    const aqq = a[q][q];
    const apq = a[p][q];
    if (maxOff <= 1e-15 * (Math.abs(app) + Math.abs(aqq))) {
      a[p][q] = 0;
      a[q][p] = 0;
      continue;
    }

    const tau = (aqq - app) / (2 * apq);
    const t =
      tau >= 0
        ? 1 / (tau + Math.hypot(1, tau))
        : -1 / (-tau + Math.hypot(1, tau));
    const c = 1 / Math.hypot(1, t);
    const s = t * c;

    a[p][p] = app - t * apq;
    a[q][q] = aqq + t * apq;
    a[p][q] = 0;
    a[q][p] = 0;

    const r = (3 - p - q) as 0 | 1 | 2;
    const arp = a[r][p];
    const arq = a[r][q];
    a[r][p] = c * arp - s * arq;
    a[p][r] = a[r][p];
    a[r][q] = s * arp + c * arq;
    a[q][r] = a[r][q];

    for (let k = 0; k < 3; k++) {
      const ik = k as 0 | 1 | 2;
      const vkp = v[ik][p];
      const vkq = v[ik][q];
      v[ik][p] = c * vkp - s * vkq;
      v[ik][q] = s * vkp + c * vkq;
    }
  }

  const v0 = new Vector3(v[0][0], v[1][0], v[2][0]).normalize();
  const v1 = new Vector3(v[0][1], v[1][1], v[2][1]).normalize();
  const v2 = new Vector3(v[0][2], v[1][2], v[2][2]).normalize();
  if (new Vector3().crossVectors(v0, v1).dot(v2) < 0) {
    v2.negate();
  }
  const basis = new Matrix4().makeBasis(v0, v1, v2);
  const qOut = new Quaternion().setFromRotationMatrix(basis).normalize();
  if (qOut.w < 0) {
    qOut.set(-qOut.x, -qOut.y, -qOut.z, -qOut.w);
  }

  return {
    values: [a[0][0] * scale, a[1][1] * scale, a[2][2] * scale],
    vectors: [
      [v0.x, v0.y, v0.z],
      [v1.x, v1.y, v1.z],
      [v2.x, v2.y, v2.z],
    ],
    quat: [qOut.x, qOut.y, qOut.z, qOut.w],
  };
}

function polySlabMomentsY(
  yA: number,
  yB: number,
  c0: number,
  c1: number,
  c2: number,
): [iR2: number, iYR2: number, iY2R2: number, iR4: number] {
  const ym = 0.5 * (yA + yB);
  const d = 0.5 * (yB - yA);
  if (d <= 0) return [0, 0, 0, 0];
  const a0 = c0 + c1 * ym + c2 * ym * ym;
  const a1 = c1 + 2 * c2 * ym;
  const a2 = c2;
  const d2 = d * d;
  const d3 = d2 * d;
  const iR2 = 2 * d * (a0 + (a2 * d2) / 3);
  const iUR2 = (2 * a1 * d3) / 3;
  const iU2R2 = 2 * d3 * (a0 / 3 + (a2 * d2) / 5);
  const iYR2 = ym * iR2 + iUR2;
  const iY2R2 = ym * ym * iR2 + 2 * ym * iUR2 + iU2R2;
  const iR4 =
    2 * d * (a0 * a0 + ((2 * a0 * a2 + a1 * a1) * d2) / 3 + (a2 * a2 * d2 * d2) / 5);
  return [iR2, iYR2, iY2R2, iR4];
}

/** Exact closed-form unit-density (`density = 1`) principal inertia `[Ixx, Iyy, Izz]` about the shape's local centroid `(0, centerY, 0)`. */
export function implicitUnitPrincipalInertia(shape: KhrImplicitShape): Vec3 {
  switch (shape.type) {
    case "plane":
      return [0, 0, 0];
    case "box": {
      const [sx, sy, sz] = shape.size;
      const v = sx * sy * sz;
      return [
        (v * (sy * sy + sz * sz)) / 12,
        (v * (sx * sx + sz * sz)) / 12,
        (v * (sx * sx + sy * sy)) / 12,
      ];
    }
    case "sphere": {
      const r = shape.radius;
      const v = (4 / 3) * Math.PI * r * r * r;
      const i = 0.4 * v * r * r;
      return [i, i, i];
    }
    case "cylinder": {
      const H = shape.height;
      const rb = shape.radiusBottom;
      const rt = shape.radiusTop;
      const r0 = 0.5 * (rb + rt);
      const slope = (rt - rb) / H;
      const [iR2, iYR2, iY2R2, iR4] = polySlabMomentsY(
        -0.5 * H,
        0.5 * H,
        r0 * r0,
        2 * r0 * slope,
        slope * slope,
      );
      if (!(iR2 > 0)) return [0, 0, 0];
      const vol = Math.PI * iR2;
      const cy = iYR2 / iR2;
      const iyy = 0.5 * Math.PI * iR4;
      const ixx = Math.max(0, Math.PI * (iY2R2 + 0.25 * iR4) - vol * cy * cy);
      return [ixx, iyy, ixx];
    }
    case "capsule": {
      const H = shape.height;
      const h = 0.5 * H;
      const rb = shape.radiusBottom;
      const rt = shape.radiusTop;
      const dr = rb - rt;
      if (H <= Math.abs(dr)) {
        const r = Math.max(rb, rt);
        const v = (4 / 3) * Math.PI * r * r * r;
        const i = 0.4 * v * r * r;
        return [i, i, i];
      }
      const sinT = dr / H;
      const cosT = Math.sqrt(Math.max(0, 1 - sinT * sinT));
      const y1 = -h + rb * sinT;
      const y2 = h + rt * sinT;
      const r1 = rb * cosT;
      const r2 = rt * cosT;
      const s1 = polySlabMomentsY(-h - rb, y1, rb * rb - h * h, -2 * h, -1);
      let s2: [number, number, number, number] = [0, 0, 0, 0];
      if (y2 > y1) {
        const slope = (r2 - r1) / (y2 - y1);
        const r0 = r1 - slope * y1;
        s2 = polySlabMomentsY(y1, y2, r0 * r0, 2 * r0 * slope, slope * slope);
      }
      const s3 = polySlabMomentsY(y2, h + rt, rt * rt - h * h, 2 * h, -1);
      const iR2 = s1[0] + s2[0] + s3[0];
      if (!(iR2 > 0)) return [0, 0, 0];
      const iYR2 = s1[1] + s2[1] + s3[1];
      const iY2R2 = s1[2] + s2[2] + s3[2];
      const iR4 = s1[3] + s2[3] + s3[3];
      const vol = Math.PI * iR2;
      const cy = iYR2 / iR2;
      const iyy = 0.5 * Math.PI * iR4;
      const ixx = Math.max(0, Math.PI * (iY2R2 + 0.25 * iR4) - vol * cy * cy);
      return [ixx, iyy, ixx];
    }
  }
}

/** Rotates a principal inertia diagonal `[Ix, Iy, Iz]` by `quat` (`R * diag * R^T`). */
export function rotatePrincipalInertia(diag: Vec3, quat?: Quat): SymMat3 {
  if (!quat) return [diag[0], 0, 0, diag[1], 0, diag[2]];
  const q = new Quaternion(quat[0], quat[1], quat[2], quat[3]).normalize();
  const m = new Matrix4().makeRotationFromQuaternion(q).elements;
  // Column-major elements: col 0 = (m0,m1,m2), col 1 = (m4,m5,m6), col 2 = (m8,m9,m10)
  const r00 = m[0]!,
    r10 = m[1]!,
    r20 = m[2]!;
  const r01 = m[4]!,
    r11 = m[5]!,
    r21 = m[6]!;
  const r02 = m[8]!,
    r12 = m[9]!,
    r22 = m[10]!;
  const [d0, d1, d2] = diag;
  return [
    r00 * r00 * d0 + r01 * r01 * d1 + r02 * r02 * d2,
    r00 * r10 * d0 + r01 * r11 * d1 + r02 * r12 * d2,
    r00 * r20 * d0 + r01 * r21 * d1 + r02 * r22 * d2,
    r10 * r10 * d0 + r11 * r11 * d1 + r12 * r12 * d2,
    r10 * r20 * d0 + r11 * r21 * d1 + r12 * r22 * d2,
    r20 * r20 * d0 + r21 * r21 * d1 + r22 * r22 * d2,
  ];
}

/**
 * Exact closed-form 3x3 inertia tensor of a watertight 2-manifold `BufferGeometry` of total `mass`
 * evaluated directly about `com` (Tonon 2004 simplex covariance, centered at `com` for zero cancellation).
 */
export function closedMeshComInertia(
  geometry: BufferGeometry,
  mass: number,
  com: Vec3,
): SymMat3 {
  if (!(mass > 0)) return [0, 0, 0, 0, 0, 0];
  const pos = geometry.getAttribute("position") as BufferAttribute | undefined;
  if (!pos) return [0, 0, 0, 0, 0, 0];
  const idx = geometry.index;
  const count = idx ? idx.count : pos.count;
  const [cx, cy, cz] = com;

  let vol6 = 0;
  let cxx = 0,
    cyy = 0,
    czz = 0,
    cxy = 0,
    cxz = 0,
    cyz = 0;

  for (let i = 0; i + 2 < count; i += 3) {
    const i0 = idx ? idx.getX(i) : i;
    const i1 = idx ? idx.getX(i + 1) : i + 1;
    const i2 = idx ? idx.getX(i + 2) : i + 2;
    const ax = pos.getX(i0) - cx,
      ay = pos.getY(i0) - cy,
      az = pos.getZ(i0) - cz;
    const bx = pos.getX(i1) - cx,
      by = pos.getY(i1) - cy,
      bz = pos.getZ(i1) - cz;
    const dx = pos.getX(i2) - cx,
      dy = pos.getY(i2) - cy,
      dz = pos.getZ(i2) - cz;

    const det = ax * (by * dz - bz * dy) + ay * (bz * dx - bx * dz) + az * (bx * dy - by * dx);
    vol6 += det;
    const w = det / 120; // (det / 6) / 20
    const sx = ax + bx + dx;
    const sy = ay + by + dy;
    const sz = az + bz + dz;

    cxx += w * (sx * sx + ax * ax + bx * bx + dx * dx);
    cyy += w * (sy * sy + ay * ay + by * by + dy * dy);
    czz += w * (sz * sz + az * az + bz * bz + dz * dz);
    cxy += w * (sx * sy + ax * ay + bx * by + dx * dy);
    cxz += w * (sx * sz + ax * az + bx * bz + dx * dz);
    cyz += w * (sy * sz + ay * az + by * bz + dy * dz);
  }

  const absVol = Math.abs(vol6) / 6;
  if (!(absVol > 1e-18)) return [0, 0, 0, 0, 0, 0];
  const sign = vol6 < 0 ? -1 : 1;
  const rho = (sign * mass) / absVol;
  const tr = cxx + cyy + czz;
  return [
    rho * (tr - cxx),
    -rho * cxy,
    -rho * cxz,
    rho * (tr - cyy),
    -rho * cyz,
    rho * (tr - czz),
  ];
}

/** Accumulates `partInertiaCom + partMass * (|r|^2 I_3 - r r^T)` (`r = partCom - bodyCom`) into `acc`. */
export function addSteinerInertia(
  acc: SymMat3,
  partInertiaCom: SymMat3,
  partMass: number,
  partCom: Vec3,
  bodyCom: Vec3,
): void {
  if (!(partMass > 0)) return;
  const rx = partCom[0] - bodyCom[0];
  const ry = partCom[1] - bodyCom[1];
  const rz = partCom[2] - bodyCom[2];
  const r2 = rx * rx + ry * ry + rz * rz;
  acc[0] += partInertiaCom[0] + partMass * (r2 - rx * rx);
  acc[1] += partInertiaCom[1] - partMass * rx * ry;
  acc[2] += partInertiaCom[2] - partMass * rx * rz;
  acc[3] += partInertiaCom[3] + partMass * (r2 - ry * ry);
  acc[4] += partInertiaCom[4] - partMass * ry * rz;
  acc[5] += partInertiaCom[5] + partMass * (r2 - rz * rz);
}

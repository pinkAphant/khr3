import { BufferAttribute, BufferGeometry, type Material, Quaternion, Vector3 } from "three";
import type { FaceDir, KhrCadColliderMaterial, KhrCadColliderSpec, KhrCadSolidPayload, Quat, Vec3 } from "./types.js";

export interface HollowBoxOptions {
  name?: string;
  size: Vec3;
  thickness: number;
  open: FaceDir;
  at?: Vec3;
  quat?: Quat;
  densityKgM3?: number;
  material?: Material;
  colliderMaterial?: KhrCadColliderMaterial;
}

interface OrthonormalBasis {
  /** Right-handed basis `(eu, ev, ew)` with `eu x ev = ew` and `ew` pointing out of the `open` face. */
  uAxis: 0 | 1 | 2;
  uSign: 1 | -1;
  vAxis: 0 | 1 | 2;
  vSign: 1 | -1;
  wAxis: 0 | 1 | 2;
  wSign: 1 | -1;
}

function openBasis(open: FaceDir): OrthonormalBasis {
  switch (open) {
    case "+y":
      // (x, -z) -> x cross (-z) = +y; or (+z, +x) -> z cross x = +y
      return { uAxis: 2, uSign: 1, vAxis: 0, vSign: 1, wAxis: 1, wSign: 1 };
    case "-y":
      // (+x, +z) -> x cross z = -y
      return { uAxis: 0, uSign: 1, vAxis: 2, vSign: 1, wAxis: 1, wSign: -1 };
    case "+z":
      // (+x, +y) -> x cross y = +z
      return { uAxis: 0, uSign: 1, vAxis: 1, vSign: 1, wAxis: 2, wSign: 1 };
    case "-z":
      // (+y, +x) -> y cross x = -z
      return { uAxis: 1, uSign: 1, vAxis: 0, vSign: 1, wAxis: 2, wSign: -1 };
    case "+x":
      // (+y, +z) -> y cross z = +x
      return { uAxis: 1, uSign: 1, vAxis: 2, vSign: 1, wAxis: 0, wSign: 1 };
    case "-x":
      // (+z, +y) -> z cross y = -x
      return { uAxis: 2, uSign: 1, vAxis: 1, vSign: 1, wAxis: 0, wSign: -1 };
  }
}

/**
 * Builds a watertight 2-manifold 16-vertex open-face box shell (`hollowBox`) paired with
 * 5 strictly disjoint `KHR_implicit_shapes` `box` colliders (zero corner/edge overlap).
 */
export function hollowBoxSolid(options: HollowBoxOptions): KhrCadSolidPayload {
  const [sx, sy, sz] = options.size;
  const t = options.thickness;
  if (![sx, sy, sz, t].every((n) => Number.isFinite(n) && n > 0)) {
    throw new RangeError("hollowBox requires positive finite size and thickness");
  }
  const basis = openBasis(options.open);
  const dims: Vec3 = [sx, sy, sz];
  const U = dims[basis.uAxis]!;
  const V = dims[basis.vAxis]!;
  const W = dims[basis.wAxis]!;
  if (2 * t >= U || 2 * t >= V || t >= W) {
    throw new RangeError(
      `hollowBox thickness ${t} exceeds cavity bounds for size [${sx}, ${sy}, ${sz}] (open ${options.open})`,
    );
  }
  if (options.densityKgM3 !== undefined && (!Number.isFinite(options.densityKgM3) || options.densityKgM3 <= 0)) {
    throw new RangeError("hollowBox densityKgM3 must be positive and finite");
  }

  const posOffset = new Vector3(...(options.at ?? [0, 0, 0]));
  const rot = options.quat ? new Quaternion(...options.quat).normalize() : new Quaternion(0, 0, 0, 1);

  const toLocalVec = (u: number, v: number, w: number): Vec3 => {
    const p: Vec3 = [0, 0, 0];
    p[basis.uAxis] = u * basis.uSign;
    p[basis.vAxis] = v * basis.vSign;
    p[basis.wAxis] = w * basis.wSign;
    const vec = new Vector3(...p).applyQuaternion(rot).add(posOffset);
    return [vec.x, vec.y, vec.z];
  };

  const toWorldBoxSize = (su: number, sv: number, sw: number): Vec3 => {
    const s: Vec3 = [0, 0, 0];
    s[basis.uAxis] = su;
    s[basis.vAxis] = sv;
    s[basis.wAxis] = sw;
    return s;
  };

  // 16 vertices:
  // 0..3: outer base (w = -W/2), CCW seen from +w: (-U/2,-V/2), (+U/2,-V/2), (+U/2,+V/2), (-U/2,+V/2)
  // 4..7: outer rim  (w = +W/2), same (u,v) order
  // 8..11: inner floor (w = -W/2 + t), (-Ui/2,-Vi/2), (+Ui/2,-Vi/2), (+Ui/2,+Vi/2), (-Ui/2,+Vi/2)
  // 12..15: inner rim  (w = +W/2), same (u,v) order
  const hu = U * 0.5,
    hv = V * 0.5,
    hw = W * 0.5;
  const hui = hu - t,
    hvi = hv - t;

  const rawVerts: Vec3[] = [
    toLocalVec(-hu, -hv, -hw),
    toLocalVec(+hu, -hv, -hw),
    toLocalVec(+hu, +hv, -hw),
    toLocalVec(-hu, +hv, -hw),

    toLocalVec(-hu, -hv, +hw),
    toLocalVec(+hu, -hv, +hw),
    toLocalVec(+hu, +hv, +hw),
    toLocalVec(-hu, +hv, +hw),

    toLocalVec(-hui, -hvi, -hw + t),
    toLocalVec(+hui, -hvi, -hw + t),
    toLocalVec(+hui, +hvi, -hw + t),
    toLocalVec(-hui, +hvi, -hw + t),

    toLocalVec(-hui, -hvi, +hw),
    toLocalVec(+hui, -hvi, +hw),
    toLocalVec(+hui, +hvi, +hw),
    toLocalVec(-hui, +hvi, +hw),
  ];

  const positions = new Float32Array(16 * 3);
  rawVerts.forEach((v, i) => {
    positions[i * 3] = v[0];
    positions[i * 3 + 1] = v[1];
    positions[i * 3 + 2] = v[2];
  });

  const indices: number[] = [];
  const pushQuad = (a: number, b: number, c: number, d: number) => {
    indices.push(a, b, c, a, c, d);
  };

  // Outer bottom (normal -ew): (0, 3, 2, 1)
  pushQuad(0, 3, 2, 1);
  // 4 outer side walls (outward normals)
  pushQuad(0, 1, 5, 4); // -ev
  pushQuad(1, 2, 6, 5); // +eu
  pushQuad(2, 3, 7, 6); // +ev
  pushQuad(3, 0, 4, 7); // -eu

  // Inner cavity floor (normal +ew): (8, 9, 10, 11)
  pushQuad(8, 9, 10, 11);
  // 4 inner cavity walls (normals pointing inward toward cavity center)
  pushQuad(8, 12, 13, 9); // +ev
  pushQuad(9, 13, 14, 10); // -eu
  pushQuad(10, 14, 15, 11); // -ev
  pushQuad(11, 15, 12, 8); // +eu

  // 4 open-rim collar quads at w = +hw (normal +ew)
  pushQuad(4, 5, 13, 12);
  pushQuad(5, 6, 14, 13);
  pushQuad(6, 7, 15, 14);
  pushQuad(7, 4, 12, 15);

  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new BufferAttribute(positions, 3));
  geometry.setIndex(indices);
  // Omit vertex `normal` attribute per glTF 2.0 §3.7.2.1 so flat faces stay crisp across shared 16-vertex manifold corners.
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  // 5 strictly disjoint KHR_implicit_shapes `box` slabs:
  // 1) Base slab: U x V x t at (0, 0, -hw + t/2)
  // 2) -u wall:   t x V x (W - t) at (-hu + t/2, 0, +t/2)
  // 3) +u wall:   t x V x (W - t) at (+hu - t/2, 0, +t/2)
  // 4) -v wall:   (U - 2t) x t x (W - t) at (0, -hv + t/2, +t/2)
  // 5) +v wall:   (U - 2t) x t x (W - t) at (0, +hv - t/2, +t/2)
  const slabs: Array<{ su: number; sv: number; sw: number; cu: number; cv: number; cw: number }> = [
    { su: U, sv: V, sw: t, cu: 0, cv: 0, cw: -hw + t * 0.5 },
    { su: t, sv: V, sw: W - t, cu: -hu + t * 0.5, cv: 0, cw: t * 0.5 },
    { su: t, sv: V, sw: W - t, cu: +hu - t * 0.5, cv: 0, cw: t * 0.5 },
    { su: U - 2 * t, sv: t, sw: W - t, cu: 0, cv: -hv + t * 0.5, cw: t * 0.5 },
    { su: U - 2 * t, sv: t, sw: W - t, cu: 0, cv: +hv - t * 0.5, cw: t * 0.5 },
  ];

  const qTuple = rot.toArray() as unknown as Quat;
  let totalVolume = 0;
  let wx = 0,
    wy = 0,
    wz = 0;
  const colliders: KhrCadColliderSpec[] = slabs.map((s) => {
    const vol = s.su * s.sv * s.sw;
    const pos = toLocalVec(s.cu, s.cv, s.cw);
    totalVolume += vol;
    wx += vol * pos[0];
    wy += vol * pos[1];
    wz += vol * pos[2];
    return {
      shape: { type: "box", size: toWorldBoxSize(s.su, s.sv, s.sw) },
      localPosition: pos,
      localQuaternion: qTuple,
      ...(options.densityKgM3 !== undefined ? { density: options.densityKgM3 } : {}),
      ...options.colliderMaterial,
    };
  });

  const centerOfMass: Vec3 =
    totalVolume > 0 ? [wx / totalVolume, wy / totalVolume, wz / totalVolume] : [posOffset.x, posOffset.y, posOffset.z];

  return {
    ...(options.name ? { name: options.name } : {}),
    geometry,
    ...(options.material ? { material: options.material } : {}),
    colliders,
    volume: totalVolume,
    centerOfMass,
    ...(options.densityKgM3 !== undefined ? { mass: totalVolume * options.densityKgM3 } : {}),
  };
}

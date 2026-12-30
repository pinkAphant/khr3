import type { KhrImplicitShape } from "@khr3/core";
import {
  Box3,
  BoxGeometry,
  type BufferGeometry,
  CapsuleGeometry,
  CylinderGeometry,
  LatheGeometry,
  type Material,
  Mesh,
  MeshStandardMaterial,
  type Object3D,
  PlaneGeometry,
  Quaternion,
  SphereGeometry,
  Vector2,
  Vector3,
} from "three";
import { ensureOutwardWinding } from "./diagnostics.js";
import type { KhrCadColliderSpec, Quat, Vec3 } from "./types.js";

function assertPositiveFinite(value: number, label: string): void {
  if (!Number.isFinite(value) || value <= 0) {
    throw new RangeError(`Expected positive finite ${label}`);
  }
}

function assertNonNegativeFinite(value: number, label: string): void {
  if (!Number.isFinite(value) || value < 0) {
    throw new RangeError(`Expected non-negative finite ${label}`);
  }
}

/** Validates a `KhrImplicitShape` descriptor in SI meters. */
export function validateImplicitShape(shape: KhrImplicitShape): void {
  switch (shape.type) {
    case "box":
      if (!Array.isArray(shape.size) || shape.size.length !== 3) {
        throw new RangeError("Box shape requires a 3-element size tuple");
      }
      shape.size.forEach((v, i) => assertPositiveFinite(v, `box.size[${i}]`));
      return;
    case "sphere":
      assertPositiveFinite(shape.radius, "sphere.radius");
      return;
    case "cylinder":
    case "capsule":
      assertPositiveFinite(shape.height, `${shape.type}.height`);
      assertNonNegativeFinite(shape.radiusTop, `${shape.type}.radiusTop`);
      assertNonNegativeFinite(shape.radiusBottom, `${shape.type}.radiusBottom`);
      if (shape.radiusTop === 0 && shape.radiusBottom === 0) {
        throw new RangeError(`${shape.type} requires radiusTop > 0 or radiusBottom > 0`);
      }
      return;
    case "plane":
      assertNonNegativeFinite(shape.sizeX, "plane.sizeX");
      assertNonNegativeFinite(shape.sizeZ, "plane.sizeZ");
      if ((shape.sizeX === 0) !== (shape.sizeZ === 0)) {
        throw new RangeError("Half-infinite plane is invalid; sizeX and sizeZ must both be 0 or both > 0");
      }
      if (typeof shape.doubleSided !== "boolean") {
        throw new RangeError("plane.doubleSided must be a boolean");
      }
      return;
  }
}

function polySlabVolumeAndMomentY(yA: number, yB: number, c0: number, c1: number, c2: number): [number, number] {
  const ym = 0.5 * (yA + yB);
  const d = 0.5 * (yB - yA);
  if (d <= 0) return [0, 0];
  const a0 = c0 + c1 * ym + c2 * ym * ym;
  const a1 = c1 + 2 * c2 * ym;
  const d2 = d * d;
  const iR2 = 2 * d * (a0 + (c2 * d2) / 3);
  const iYR2 = ym * iR2 + (2 * a1 * d2 * d) / 3;
  return [iR2, iYR2];
}

/** Exact closed-form volume (`m^3`) and local Y center of mass (`m`) of any `KhrImplicitShape`. */
export function implicitShapeMetrics(shape: KhrImplicitShape): { volume: number; centerY: number } {
  validateImplicitShape(shape);
  switch (shape.type) {
    case "plane":
      return { volume: 0, centerY: 0 };
    case "box":
      return { volume: shape.size[0] * shape.size[1] * shape.size[2], centerY: 0 };
    case "sphere":
      return { volume: (4 / 3) * Math.PI * shape.radius ** 3, centerY: 0 };
    case "cylinder": {
      const rb = shape.radiusBottom;
      const rt = shape.radiusTop;
      const s2 = rb * rb + rb * rt + rt * rt;
      const volume = ((Math.PI * shape.height) / 3) * s2;
      const centerY = s2 > 0 ? ((shape.height * 0.5) * (rt * rt - rb * rb)) / (2 * s2) : 0;
      return { volume, centerY };
    }
    case "capsule": {
      const h = shape.height * 0.5;
      const H = shape.height;
      const rb = shape.radiusBottom;
      const rt = shape.radiusTop;
      const dr = rb - rt;
      if (H <= Math.abs(dr)) {
        const r = Math.max(rb, rt);
        return { volume: (4 / 3) * Math.PI * r ** 3, centerY: rb >= rt ? -h : h };
      }
      const sinT = dr / H;
      const cosT = Math.sqrt(Math.max(0, 1 - sinT * sinT));
      const y1 = -h + rb * sinT;
      const y2 = h + rt * sinT;
      const r1 = rb * cosT;
      const r2 = rt * cosT;
      const [v1, m1] = polySlabVolumeAndMomentY(-h - rb, y1, rb * rb - h * h, -2 * h, -1);
      let v2 = 0,
        m2 = 0;
      if (y2 > y1) {
        const slope = (r2 - r1) / (y2 - y1);
        const r0 = r1 - slope * y1;
        [v2, m2] = polySlabVolumeAndMomentY(y1, y2, r0 * r0, 2 * r0 * slope, slope * slope);
      }
      const [v3, m3] = polySlabVolumeAndMomentY(y2, h + rt, rt * rt - h * h, 2 * h, -1);
      const iR2 = v1 + v2 + v3;
      return {
        volume: Math.PI * iR2,
        centerY: iR2 > 0 ? (m1 + m2 + m3) / iR2 : 0,
      };
    }
  }
}

/** Exact analytical volume (`m^3`) of a `KhrImplicitShape` (`0` for `plane`). */
export function implicitVolume(shape: KhrImplicitShape): number {
  return implicitShapeMetrics(shape).volume;
}

function buildTaperedCapsuleGeometry(
  height: number,
  radiusBottom: number,
  radiusTop: number,
  radialSegments: number,
  capSegments: number,
): BufferGeometry {
  const halfH = height * 0.5;
  const dr = radiusBottom - radiusTop;
  if (height <= Math.abs(dr)) {
    const r = Math.max(radiusBottom, radiusTop);
    const y = radiusBottom >= radiusTop ? -halfH : halfH;
    const sphere = new SphereGeometry(r, radialSegments, Math.max(4, capSegments * 2));
    sphere.translate(0, y, 0);
    return sphere;
  }
  const sinT = dr / height;
  const cosT = Math.sqrt(Math.max(0, 1 - sinT * sinT));
  const theta = Math.asin(sinT);
  const y1 = -halfH + radiusBottom * sinT;
  const y2 = halfH + radiusTop * sinT;
  // Exact profile points (r, y) paired with analytical profile meridian normal (nr, ny)
  const profile: Vector2[] = [];
  const profileNormals: Array<[number, number]> = [];
  const pushPoint = (r: number, y: number, nr: number, ny: number) => {
    const clampedR = Math.max(0, r);
    const prev = profile[profile.length - 1];
    if (!prev || Math.hypot(clampedR - prev.x, y - prev.y) > 1e-9) {
      profile.push(new Vector2(clampedR, y));
      const len = Math.hypot(nr, ny) || 1;
      profileNormals.push([nr / len, ny / len]);
    }
  };
  if (radiusBottom > 0) {
    for (let i = 0; i <= capSegments; i++) {
      const a = -Math.PI * 0.5 + ((theta + Math.PI * 0.5) * i) / capSegments;
      const ca = i === 0 ? 0 : Math.cos(a);
      const sa = i === 0 ? -1 : Math.sin(a);
      pushPoint(radiusBottom * ca, -halfH + radiusBottom * sa, ca, sa);
    }
  } else {
    pushPoint(0, -halfH, cosT, sinT);
  }
  if (radiusTop > 0) {
    for (let i = 0; i <= capSegments; i++) {
      const a = theta + ((Math.PI * 0.5 - theta) * i) / capSegments;
      const ca = i === capSegments ? 0 : Math.cos(a);
      const sa = i === capSegments ? 1 : Math.sin(a);
      pushPoint(radiusTop * ca, halfH + radiusTop * sa, ca, sa);
    }
  } else {
    pushPoint(0, halfH, cosT, sinT);
  }
  const lathe = new LatheGeometry(profile, radialSegments);
  ensureOutwardWinding(lathe);
  // Assign exact closed-form surface normals (eliminating Three.js LatheGeometry's
  // phi=0/2pi UV seam crease, polar triangle pinch, and cone-to-cap vertex-averaging kink).
  const pos = lathe.getAttribute("position");
  const nrm = lathe.getAttribute("normal");
  const ringLen = profile.length;
  if (pos && nrm && pos.count === (radialSegments + 1) * ringLen) {
    for (let s = 0; s <= radialSegments; s++) {
      // LatheGeometry uses phi = (s / radialSegments) * 2*PI with x = -r * sin(phi)? Verify from actual vertex x,z, or exact angle:
      const phi = (s === radialSegments ? 0 : s / radialSegments) * Math.PI * 2;
      // In Three.js LatheGeometry: x = r * sin(phi), z = r * cos(phi)
      const sinPhi = Math.sin(phi);
      const cosPhi = Math.cos(phi);
      for (let j = 0; j < ringLen; j++) {
        const idx = s * ringLen + j;
        const [nr, ny] = profileNormals[j]!;
        if (nr <= 1e-12) {
          nrm.setXYZ(idx, 0, ny >= 0 ? 1 : -1, 0);
        } else {
          nrm.setXYZ(idx, nr * sinPhi, ny, nr * cosPhi);
        }
      }
    }
    nrm.needsUpdate = true;
  } else {
    lathe.computeVertexNormals();
  }
  return lathe;
}

export interface ImplicitGeometryOptions {
  radialSegments?: number;
  capSegments?: number;
}

export function declarePrimitive(
  geometry: BufferGeometry,
  shape: KhrImplicitShape,
  localPosition: Vec3 = [0, 0, 0],
  localQuaternion: Quat = [0, 0, 0, 1],
): void {
  validateImplicitShape(shape);
  geometry.userData.cadPrimitive = {
    shape: structuredClone(shape),
    localPosition: [...localPosition] as Vec3,
    localQuaternion: [...localQuaternion] as Quat,
  };
}

export function implicitGeometry(shape: KhrImplicitShape, options: ImplicitGeometryOptions = {}): BufferGeometry {
  validateImplicitShape(shape);
  const radialSegments = Math.max(3, Math.round(options.radialSegments ?? 36));
  const capSegments = Math.max(2, Math.round(options.capSegments ?? 18));
  let geometry: BufferGeometry;
  switch (shape.type) {
    case "box":
      geometry = new BoxGeometry(shape.size[0], shape.size[1], shape.size[2]);
      break;
    case "sphere":
      geometry = new SphereGeometry(shape.radius, radialSegments, Math.max(4, capSegments * 2));
      break;
    case "cylinder":
      geometry = new CylinderGeometry(shape.radiusTop, shape.radiusBottom, shape.height, radialSegments);
      break;
    case "capsule": {
      const maxR = Math.max(shape.radiusTop, shape.radiusBottom);
      if (Math.abs(shape.radiusTop - shape.radiusBottom) <= 1e-9 * maxR) {
        geometry = new CapsuleGeometry(
          (shape.radiusTop + shape.radiusBottom) * 0.5,
          shape.height,
          capSegments,
          radialSegments,
        );
      } else {
        geometry = buildTaperedCapsuleGeometry(
          shape.height,
          shape.radiusBottom,
          shape.radiusTop,
          radialSegments,
          capSegments,
        );
      }
      break;
    }
    case "plane":
      if (shape.sizeX === 0 || shape.sizeZ === 0) {
        throw new RangeError("Infinite KHR plane (sizeX=0, sizeZ=0) cannot build a finite BufferGeometry");
      }
      geometry = new PlaneGeometry(shape.sizeX, shape.sizeZ);
      geometry.rotateX(-Math.PI * 0.5);
      break;
  }
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  declarePrimitive(geometry, shape);
  return geometry;
}

export interface ImplicitMeshOptions extends ImplicitGeometryOptions {
  position?: Vec3;
  quaternion?: Quat;
}

export function implicitMesh(
  name: string,
  shape: KhrImplicitShape,
  material: Material = new MeshStandardMaterial(),
  options: ImplicitMeshOptions = {},
): Mesh {
  const mesh = new Mesh(implicitGeometry(shape, options), material);
  mesh.name = name;
  if (options.position) mesh.position.set(options.position[0], options.position[1], options.position[2]);
  if (options.quaternion) {
    mesh.quaternion
      .set(options.quaternion[0], options.quaternion[1], options.quaternion[2], options.quaternion[3])
      .normalize();
  }
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  return mesh;
}

/** Promote local convex hull colliders to analytical `KhrImplicitShape` primitives when exact. */
export function implicitCollider(input: KhrCadColliderSpec): KhrCadColliderSpec {
  if (input.shape.type !== "convexHull") return input;
  const points = input.shape.vertices;
  if (points.length < 24 || points.length % 3 !== 0) return input;
  const bounds = new Box3().setFromArray(points);
  const size = bounds.getSize(new Vector3());
  const center = bounds.getCenter(new Vector3());
  const eps = size.length() * 1e-6;
  if (!Number.isFinite(eps) || Math.min(...size.toArray()) <= eps) return input;

  const basePos = input.localPosition ?? [0, 0, 0];
  const baseQuat = input.localQuaternion ?? [0, 0, 0, 1];
  const place = (shape: KhrImplicitShape, up = new Vector3(0, 1, 0)): KhrCadColliderSpec => {
    const q = new Quaternion(...baseQuat);
    const p = center.clone().applyQuaternion(q).add(new Vector3(...basePos));
    q.multiply(new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), up)).normalize();
    return {
      ...input,
      shape,
      localPosition: p.toArray() as Vec3,
      localQuaternion: q.toArray() as unknown as Quat,
    };
  };

  let mask = 0;
  for (let i = 0; i < points.length; i += 3) {
    let code = 0;
    for (let j = 0; j < 3; j++) {
      if (Math.abs(points[i + j]! - bounds.max.getComponent(j)) <= eps) code |= 1 << j;
      else if (Math.abs(points[i + j]! - bounds.min.getComponent(j)) > eps) {
        code = -1;
        break;
      }
    }
    if (code >= 0) mask |= 1 << code;
  }
  if (mask === 255) return place({ type: "box", size: size.toArray() as Vec3 });

  const half = size.clone().multiplyScalar(0.5);
  const p = new Vector3();
  for (let j = 0; j < 3; j++) {
    const u = (j + 1) % 3,
      v = (j + 2) % 3;
    const r = half.getComponent(u),
      h = half.getComponent(j);
    if (Math.abs(r - half.getComponent(v)) > eps) continue;
    const rings: [Set<number>, Set<number>] = [new Set(), new Set()];
    let cylinder = true,
      capsule = h >= r,
      poles = 0;
    for (let i = 0; i < points.length && (cylinder || capsule); i += 3) {
      p.fromArray(points, i).sub(center);
      const y = p.getComponent(j),
        x = p.getComponent(u),
        z = p.getComponent(v);
      const radius = Math.hypot(x, z);
      if (Math.abs(Math.abs(y) - h) > eps || (radius > eps && Math.abs(radius - r) > eps)) cylinder = false;
      if (Math.abs(Math.hypot(radius, Math.max(0, Math.abs(y) - (h - r))) - r) > eps) capsule = false;
      if (radius <= eps && Math.abs(Math.abs(y) - h) <= eps) poles |= y > 0 ? 1 : 2;
      if (Math.abs(radius - r) <= eps) {
        const angle = Math.atan2(x, z);
        if (y >= -eps) rings[0].add(angle);
        if (y <= eps) rings[1].add(angle);
      }
    }
    if (!cylinder && !capsule) continue;
    if (
      !rings.every((set) => {
        const a = [...set].sort((m, n) => m - n);
        return (
          a.length >= 12 &&
          a.every((angle, i) => (a[i + 1] ?? a[0]! + 2 * Math.PI) - angle <= Math.PI / 6 + 1e-5)
        );
      })
    )
      continue;
    const up = new Vector3().setComponent(j, 1);
    if (cylinder) return place({ type: "cylinder", radiusTop: r, radiusBottom: r, height: h * 2 }, up);
    if (poles === 3) {
      return h - r <= eps
        ? place({ type: "sphere", radius: r })
        : place({ type: "capsule", radiusTop: r, radiusBottom: r, height: 2 * (h - r) }, up);
    }
  }
  return input;
}

export function primitiveCollider(mesh: Mesh, body: Object3D): KhrCadColliderSpec | undefined {
  const g = mesh.geometry;
  const declared = g.userData.cadPrimitive as
    | { shape: KhrImplicitShape; localPosition: Vec3; localQuaternion: Quat }
    | undefined;
  if (!declared) return undefined;
  body.updateWorldMatrix(true, false);
  mesh.updateWorldMatrix(true, false);
  const relative = body.matrixWorld.clone().invert().multiply(mesh.matrixWorld);
  const pos = new Vector3();
  const q = new Quaternion();
  const scale = new Vector3();
  relative.decompose(pos, q, scale);
  if (scale.distanceToSquared(new Vector3(1, 1, 1)) > 1e-12) {
    throw new RangeError("Bake CAD scale before authoring colliders");
  }
  pos.add(new Vector3(...declared.localPosition).applyQuaternion(q));
  q.multiply(new Quaternion(...declared.localQuaternion));
  return {
    shape: structuredClone(declared.shape),
    localPosition: pos.toArray() as Vec3,
    localQuaternion: q.normalize().toArray() as unknown as Quat,
  };
}

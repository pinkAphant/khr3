import type { KhrColliderSpec } from "@khr3/core/bundle";
import { roundHullMassProperties } from "./mass.js";
import type { KhrImplicitShape } from "@khr3/core";
import {
  Box3,
  BoxGeometry,
  BufferAttribute,
  BufferGeometry,
  CylinderGeometry,
  type Material,
  Mesh,
  MeshStandardMaterial,
  type Object3D,
  PlaneGeometry,
  Quaternion,
  SphereGeometry,
  Vector3,
} from "three";
import type { KhrCadRapier } from "./assembly.js";
import { nativeMass, needsNativeMass, validateCollider } from "./nativeMass.js";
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
  if ("borderRadius" in shape) validateCollider(shape);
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

/** Volume (`m^3`) and local Y center of mass (`m`) of any `KhrImplicitShape`. */
export function implicitShapeMetrics(shape: KhrImplicitShape, rapier?: KhrCadRapier): { volume: number; centerY: number } {
  validateImplicitShape(shape);
  if (needsNativeMass(shape)) {
    const native = nativeMass(rapier, [{ shape, density: 1 }]);
    return { volume: native.mass, centerY: native.center[1] };
  }
  switch (shape.type) {
    case "plane":
      return { volume: 0, centerY: 0 };
    case "box":
      return { volume: shape.size[0] * shape.size[1] * shape.size[2], centerY: 0 };
    case "sphere":
    case "cylinder":
    case "capsule": {
      const { volume, centerY } = roundHullMassProperties(shape);
      return { volume, centerY };
    }
  }
}

/** Volume (`m^3`) of a `KhrImplicitShape` (`0` for `plane`). */
export function implicitVolume(shape: KhrImplicitShape, rapier?: KhrCadRapier): number {
  return implicitShapeMetrics(shape, rapier).volume;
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
  const profile: Array<[number, number]> = [];
  const profileNormals: Array<[number, number]> = [];
  const pushPoint = (r: number, y: number, nr: number, ny: number) => {
    const clampedR = Math.max(0, r);
    const prev = profile[profile.length - 1];
    if (!prev || Math.hypot(clampedR - prev[0], y - prev[1]) > 1e-9) {
      profile.push([clampedR, y]);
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

  // Watertight indexed revolution mesh: shared single vertex at each pole (zero degenerate
  // triangles, zero duplicate pole rings, zero non-manifold seam edges).
  const positions: number[] = [];
  const normals: number[] = [];
  const uvs: number[] = [];
  const indices: number[] = [];
  const ringStarts: number[] = [];

  for (let j = 0; j < profile.length; j++) {
    const [r, y] = profile[j]!;
    const [nr, ny] = profileNormals[j]!;
    const v = profile.length > 1 ? j / (profile.length - 1) : 0;
    if (r <= 1e-12) {
      ringStarts.push(positions.length / 3);
      positions.push(0, y, 0);
      normals.push(0, ny >= 0 ? 1 : -1, 0);
      uvs.push(0.5, v);
    } else {
      ringStarts.push(positions.length / 3);
      for (let s = 0; s < radialSegments; s++) {
        const phi = (s / radialSegments) * Math.PI * 2;
        const sinPhi = Math.sin(phi);
        const cosPhi = Math.cos(phi);
        positions.push(r * sinPhi, y, r * cosPhi);
        normals.push(nr * sinPhi, ny, nr * cosPhi);
        uvs.push(s / radialSegments, v);
      }
    }
  }

  for (let j = 0; j < profile.length - 1; j++) {
    const r0 = profile[j]![0];
    const r1 = profile[j + 1]![0];
    const start0 = ringStarts[j]!;
    const start1 = ringStarts[j + 1]!;
    if (r0 <= 1e-12 && r1 > 1e-12) {
      for (let s = 0; s < radialSegments; s++) {
        const next = (s + 1) % radialSegments;
        indices.push(start0, start1 + next, start1 + s);
      }
    } else if (r0 > 1e-12 && r1 <= 1e-12) {
      for (let s = 0; s < radialSegments; s++) {
        const next = (s + 1) % radialSegments;
        indices.push(start1, start0 + s, start0 + next);
      }
    } else if (r0 > 1e-12 && r1 > 1e-12) {
      for (let s = 0; s < radialSegments; s++) {
        const next = (s + 1) % radialSegments;
        const a = start0 + s;
        const b = start0 + next;
        const c = start1 + s;
        const d = start1 + next;
        indices.push(a, b, d, a, d, c);
      }
    }
  }

  const geo = new BufferGeometry();
  geo.setAttribute("position", new BufferAttribute(new Float32Array(positions), 3));
  geo.setAttribute("normal", new BufferAttribute(new Float32Array(normals), 3));
  geo.setAttribute("uv", new BufferAttribute(new Float32Array(uvs), 2));
  geo.setIndex(indices);
  ensureOutwardWinding(geo);
  return geo;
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
      geometry = buildTaperedCapsuleGeometry(
        shape.height,
        shape.radiusBottom,
        shape.radiusTop,
        radialSegments,
        capSegments,
      );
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
export function implicitCollider(input: KhrColliderSpec): KhrColliderSpec;
export function implicitCollider(input: KhrCadColliderSpec): KhrCadColliderSpec;
export function implicitCollider(input: KhrCadColliderSpec): KhrCadColliderSpec {
  if (input.shape.type !== "convexHull" || input.shape.borderRadius) return input;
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

function boundsMatchCenteredPrimitive(
    geometry: BufferGeometry,
    shape: KhrImplicitShape,
    params: Record<string, number>,
): boolean {
    const pos = geometry.getAttribute("position");
    if (!pos || pos.count === 0) return false;
    const bounds = new Box3().setFromBufferAttribute(pos as BufferAttribute);
    const center = bounds.getCenter(new Vector3());
    const half = bounds.getSize(new Vector3()).multiplyScalar(0.5);
    const eps = Math.max(half.x, half.y, half.z, 1) * 1e-5 + 1e-6;
    if (Math.abs(center.x) > eps || Math.abs(center.y) > eps || Math.abs(center.z) > eps) return false;
    if (shape.type === "box") {
        return (
            Math.abs(half.x - shape.size[0] * 0.5) <= eps &&
            Math.abs(half.y - shape.size[1] * 0.5) <= eps &&
            Math.abs(half.z - shape.size[2] * 0.5) <= eps
        );
    }
    const radialSegs = Math.max(3, Number(params.radialSegments ?? params.widthSegments ?? 16));
    const radialMin = Math.cos(Math.PI / radialSegs);
    if (shape.type === "sphere") {
        const r = shape.radius;
        const polarMin = Math.cos(Math.PI / Math.max(2, Number(params.heightSegments ?? 16)));
        return (
            half.x <= r + eps &&
            half.x >= r * radialMin - eps &&
            half.y <= r + eps &&
            half.y >= r * polarMin - eps &&
            half.z <= r + eps &&
            half.z >= r * radialMin - eps
        );
    }
    if (shape.type === "cylinder" || shape.type === "capsule") {
        const r = Math.max(shape.radiusTop, shape.radiusBottom);
        const expectedHalfY = shape.type === "capsule" ? shape.height * 0.5 + r : shape.height * 0.5;
        return (
            Math.abs(half.y - expectedHalfY) <= eps &&
            half.x <= r + eps &&
            half.x >= r * radialMin - eps &&
            half.z <= r + eps &&
            half.z >= r * radialMin - eps
        );
    }
    return false;
}

function centeredPrimitive(g: BufferGeometry): KhrImplicitShape | undefined {
    const p = (g as BufferGeometry & { parameters?: Record<string, number> }).parameters;
    let candidate: KhrImplicitShape | undefined;
    if (p && g.type === "BoxGeometry" && p.width! > 0 && p.height! > 0 && p.depth! > 0) {
        candidate = { type: "box", size: [p.width!, p.height!, p.depth!] };
    } else if (
        p &&
        g.type === "SphereGeometry" &&
        p.radius! > 0 &&
        p.phiLength === Math.PI * 2 &&
        p.thetaStart === 0 &&
        p.thetaLength === Math.PI
    ) {
        candidate = { type: "sphere", radius: p.radius! };
    } else if (
        p &&
        g.type === "CylinderGeometry" &&
        p.height! > 0 &&
        p.thetaLength === Math.PI * 2 &&
        !p.openEnded &&
        p.radiusTop! >= 0 &&
        p.radiusBottom! >= 0 &&
        (p.radiusTop! > 0 || p.radiusBottom! > 0)
    ) {
        candidate = { type: "cylinder", radiusTop: p.radiusTop!, radiusBottom: p.radiusBottom!, height: p.height! };
    } else if (p && g.type === "CapsuleGeometry" && p.radius! > 0 && p.height! > 0) {
        candidate = { type: "capsule", radiusTop: p.radius!, radiusBottom: p.radius!, height: p.height! };
    }
    if (!candidate || !p || !boundsMatchCenteredPrimitive(g, candidate, p)) return undefined;
    return candidate;
}

export function primitiveCollider(mesh: Mesh, body: Object3D): KhrColliderSpec | undefined {
  const g = mesh.geometry;
  const declared = g.userData.cadPrimitive as
    | { shape: KhrImplicitShape; localPosition: Vec3; localQuaternion: Quat }
    | undefined;
  const shape = declared?.shape ?? centeredPrimitive(g);
  if (!shape) return undefined;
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
  if (declared) {
    pos.add(new Vector3(...declared.localPosition).applyQuaternion(q));
    q.multiply(new Quaternion(...declared.localQuaternion));
  }
  return {
    shape: structuredClone(shape),
    localPosition: pos.toArray() as Vec3,
    localQuaternion: q.normalize().toArray() as unknown as Quat,
  };
}

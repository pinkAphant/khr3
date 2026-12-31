import { Quaternion, Vector3 } from "three";
import type { KhrCadRapier } from "./assembly.js";
import type { KhrCadColliderShape, Quat, Vec3 } from "./types.js";

export interface MassPart {
  shape: KhrCadColliderShape;
  density: number;
  position?: Vec3;
  quaternion?: Quat;
}

export function needsNativeMass(shape: KhrCadColliderShape): boolean {
  return shape.type === "convexMesh" || shape.type === "convexDecomposition" ||
    ("borderRadius" in shape && (shape.borderRadius ?? 0) !== 0);
}

export function validateCollider(shape: KhrCadColliderShape): void {
  const r = "borderRadius" in shape ? shape.borderRadius ?? 0 : 0;
  if (!(Number.isFinite(r) && r >= 0)) throw new RangeError("Invalid borderRadius");
  if ("vertices" in shape) {
    const n = shape.vertices.length / 3;
    if (!Number.isInteger(n) || n < 3 || !shape.vertices.every(Number.isFinite)) {
      throw new RangeError("Invalid mesh collider vertices");
    }
    if ("indices" in shape && (!shape.indices.length || shape.indices.length % 3 || shape.indices.some(i => i >= n))) {
      throw new RangeError("Invalid mesh collider indices");
    }
  }
  if (!r) return;
  switch (shape.type) {
    case "box":
      if (r < Math.min(...shape.size) / 2) return;
      break;
    case "cylinder":
      if ((shape.radiusBottom === shape.radiusTop || !shape.radiusTop || !shape.radiusBottom) &&
          r < Math.min(shape.height / 2, Math.max(shape.radiusBottom, shape.radiusTop))) return;
      break;
    case "convexHull":
    case "convexMesh":
      return;
    case "trimesh":
      if (shape.indices.length === 3) return;
  }
  throw new RangeError(`Invalid borderRadius for ${shape.type}`);
}

function descriptor(rapier: KhrCadRapier, shape: KhrCadColliderShape, rotation: Quaternion) {
  const D = rapier.ColliderDesc;
  const r = "borderRadius" in shape ? shape.borderRadius ?? 0 : 0;
  switch (shape.type) {
    case "box": {
      const [x, y, z] = shape.size;
      return r ? D.roundCuboid(x / 2 - r, y / 2 - r, z / 2 - r, r) : D.cuboid(x / 2, y / 2, z / 2);
    }
    case "sphere":
      return D.ball(shape.radius);
    case "capsule":
      return shape.radiusTop === shape.radiusBottom
        ? D.capsule(shape.height / 2, shape.radiusTop)
        : D.taperedCapsule(shape.height / 2, shape.radiusBottom, shape.radiusTop);
    case "cylinder": {
      const half = shape.height / 2;
      const rad = Math.max(shape.radiusTop, shape.radiusBottom);
      if (shape.radiusTop === 0 || shape.radiusBottom === 0) {
        if (shape.radiusBottom === 0) rotation.multiply(new Quaternion(1, 0, 0, 0));
        return r ? D.roundCone(half - r, rad - r, r) : D.cone(half, rad);
      }
      if (r) return D.roundCylinder(half - r, rad - r, r);
      return shape.radiusTop === shape.radiusBottom
        ? D.cylinder(half, rad)
        : D.taperedCylinder(half, shape.radiusBottom, shape.radiusTop);
    }
    case "plane":
      return null;
    case "convexHull":
      return r ? D.roundConvexHull(shape.vertices, r) : D.convexHull(shape.vertices);
    case "convexMesh":
      return r ? D.roundConvexMesh(shape.vertices, shape.indices, r) : D.convexMesh(shape.vertices, shape.indices);
    case "convexDecomposition":
      return D.convexDecomposition(shape.vertices, shape.indices);
    case "trimesh": {
      if (shape.indices.length !== 3) return D.trimesh(shape.vertices, shape.indices);
      const point = (i: number) => new Vector3().fromArray(shape.vertices, 3 * shape.indices[i]!);
      return r ? D.roundTriangle(point(0), point(1), point(2), r) : D.triangle(point(0), point(1), point(2));
    }
  }
}

/** Let Rapier combine the colliders and diagonalize their inertia in the body's local frame. */
export function nativeMass(rapier: KhrCadRapier | undefined, parts: MassPart[]) {
  if (!rapier) throw new RangeError("Pass initialized { rapier } to compute native collider mass");
  const world = new rapier.World({ x: 0, y: 0, z: 0 });
  try {
    const body = world.createRigidBody(rapier.RigidBodyDesc.dynamic());
    for (const part of parts) {
      if (part.shape.type === "plane") continue;
      if (!(Number.isFinite(part.density) && part.density >= 0)) throw new RangeError("Invalid collider density");
      validateCollider(part.shape);
      const q = part.quaternion ? new Quaternion(...part.quaternion).normalize() : new Quaternion();
      const desc = descriptor(rapier, part.shape, q);
      if (!desc) throw new RangeError(`Rapier could not build ${part.shape.type}`);
      const [x, y, z] = part.position ?? [0, 0, 0];
      world.createCollider(desc.setTranslation(x, y, z).setRotation(q).setDensity(part.density), body);
    }
    body.recomputeMassPropertiesFromColliders();
    const mass = body.mass();
    if (!Number.isFinite(mass) || mass <= 0) throw new RangeError("Native collider mass must be positive and finite");
    const c = body.localCom();
    const i = body.principalInertia();
    const q = body.principalInertiaLocalFrame();
    return {
      mass,
      center: [c.x, c.y, c.z] as Vec3,
      inertia: [i.x, i.y, i.z] as Vec3,
      frame: (q.w < 0 ? [-q.x, -q.y, -q.z, -q.w] : [q.x, q.y, q.z, q.w]) as Quat,
    };
  } finally {
    world.free();
  }
}

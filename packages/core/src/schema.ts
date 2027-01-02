import type { AnimationClip, Object3D, Quaternion, Vector3 } from "three";

export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];
export type KhrCombineMode = "average" | "minimum" | "maximum" | "multiply";

export class KhrValidationError extends Error {
  constructor(message: string) {
    super(message);
    this.name = "KhrValidationError";
  }
}

export const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);

type Round = { height?: number; radiusTop?: number; radiusBottom?: number };

/** Written under `extras.khr3` on a box or cylinder shape. */
export interface KhrShapeExtras {
  /** Rounds the edges inward, so the shape keeps its outer size. */
  borderRadius?: number;
}

// Also read the unnamespaced fields used by early khr3 assets.
type ShapeMetadata = KhrShapeExtras & { khr3?: KhrShapeExtras };

export type KhrSchemaShape = (
  | { type: "box"; box?: { size?: Vec3Tuple } }
  | { type: "sphere"; sphere?: { radius?: number } }
  | { type: "capsule"; capsule?: Round }
  | { type: "cylinder"; cylinder?: Round }
  | { type: "plane"; plane?: { sizeX?: number; sizeZ?: number; doubleSided?: boolean } }
) & { extras?: ShapeMetadata };

export type KhrImplicitShape =
  | { type: "box"; size: Vec3Tuple; borderRadius?: number }
  | { type: "sphere"; radius: number }
  | { type: "cylinder"; height: number; radiusTop: number; radiusBottom: number; borderRadius?: number }
  | { type: "capsule"; height: number; radiusTop: number; radiusBottom: number }
  | { type: "plane"; sizeX: number; sizeZ: number; doubleSided: boolean };

/** Inset cap planes and sloping side before adding a spherical margin.
 * A zero-radius end uses Rapier's separate round cone convention. */
export function insetCylinder(height: number, bottom: number, top: number, border: number): [number, number, number, number] | null {
  const half = height / 2 - border;
  if (!(half > 0 && border > 0)) return null;
  if (!bottom || !top) {
    const wide = Math.max(bottom, top) - border;
    return wide > 0 ? [half, bottom ? wide : 0, top ? wide : 0, border] : null;
  }
  const slope = Math.abs(top - bottom) / height;
  // hypot(1,s) - s loses precision for steep tapers. Its reciprocal form stays positive.
  const factor = Math.hypot(1, slope) + slope;
  const lower = bottom - (bottom > top ? border * factor : border / factor);
  const upper = top - (top > bottom ? border * factor : border / factor);
  return lower > 0 && upper > 0 ? [half, lower, upper, border] : null;
}

export interface KhrPhysicsMaterial {
  staticFriction?: number;
  dynamicFriction?: number;
  restitution?: number;
  frictionCombine?: KhrCombineMode;
  restitutionCombine?: KhrCombineMode;
}

export interface KhrSchemaCollisionFilter {
  collisionSystems?: string[];
  notCollideWithSystems?: string[];
  collideWithSystems?: string[];
}

export type KhrCollisionFilter = KhrSchemaCollisionFilter;

export interface KhrMotion {
  isKinematic?: boolean;
  mass?: number;
  centerOfMass?: Vec3Tuple;
  inertiaDiagonal?: Vec3Tuple;
  inertiaOrientation?: QuatTuple;
  linearVelocity?: Vec3Tuple;
  angularVelocity?: Vec3Tuple;
  gravityFactor?: number;
}

export type KhrGeometryDesc = {
  convexHull?: boolean;
  shape?: number;
  mesh?: number;
  /** Read only: khr3 before 0.45 named the node that holds the mesh instead of the mesh. */
  node?: number;
};

export interface KhrColliderDesc {
  geometry: KhrGeometryDesc;
  physicsMaterial?: number;
  collisionFilter?: number;
}

export type KhrTriggerDesc =
  | { geometry: KhrGeometryDesc; collisionFilter?: number }
  | { nodes: number[]; collisionFilter?: number };

export interface KhrJointLimit {
  linearAxes?: number[];
  angularAxes?: number[];
  min?: number;
  max?: number;
  stiffness?: number;
  damping?: number;
}

export interface KhrJointDrive {
  type: "linear" | "angular";
  axis: number;
  mode: "force" | "acceleration";
  positionTarget?: number;
  velocityTarget?: number;
  stiffness?: number;
  damping?: number;
  maxForce?: number;
}

export interface KhrJointDriveSpec {
  type?: "linear" | "angular";
  mode: "force" | "acceleration";
  axis?: 0 | 1 | 2;
  positionTarget?: number;
  velocityTarget?: number;
  stiffness?: number;
  damping?: number;
  maxForce?: number;
}

export interface KhrJointBreakaway {
  maxForceN?: number;
  maxTorqueNm?: number;
}

export interface KhrJointDesc {
  limits?: KhrJointLimit[];
  drives?: KhrJointDrive[];
  extras?: {
    breakaway?: KhrJointBreakaway;
    khr3?: { breakaway?: KhrJointBreakaway };
  };
}

export interface KhrNodeJoint {
  connectedNode: number;
  joint: number;
  enableCollision?: boolean;
}

export interface KhrNodePhysicsExt {
  motion?: KhrMotion;
  collider?: KhrColliderDesc;
  trigger?: KhrTriggerDesc;
  joint?: KhrNodeJoint;
}

export interface KhrRootPhysicsExt {
  physicsMaterials?: KhrPhysicsMaterial[];
  collisionFilters?: KhrSchemaCollisionFilter[];
  physicsJoints?: KhrJointDesc[];
}

export interface KhrRootShapesExt {
  shapes?: KhrSchemaShape[];
}

export interface KhrAttachmentFrame {
  translation?: Vec3Tuple;
  rotation?: QuatTuple;
}

export type KhrExportNodeTarget =
  | { node: Object3D; nodeName?: string }
  | { node?: Object3D; nodeName: string };

export type KhrExportJointTarget =
  | { connectedNode: Object3D; connectedNodeName?: string }
  | { connectedNode?: Object3D; connectedNodeName: string };

export interface KhrExportNodeFields {
  motion?: KhrMotion;
  collider?: {
    shape?: KhrImplicitShape;
    meshNode?: Object3D;
    meshNodeName?: string;
    convexHull?: boolean;
    friction?: number;
    staticFriction?: number;
    dynamicFriction?: number;
    restitution?: number;
    frictionCombine?: KhrCombineMode;
    restitutionCombine?: KhrCombineMode;
    collisionSystems?: string[];
    collideWithSystems?: string[];
    notCollideWithSystems?: string[];
  };
  trigger?: {
    collisionSystems?: string[];
    collideWithSystems?: string[];
    notCollideWithSystems?: string[];
    shape?: KhrImplicitShape;
    meshNode?: Object3D;
    meshNodeName?: string;
    convexHull?: boolean;
  };
  joint?: KhrExportJointTarget & {
    kind?: "revolute" | "prismatic" | "fixed" | "spherical" | "generic";
    axis?: Vec3Tuple;
    frame?: KhrAttachmentFrame;
    connectedFrame?: KhrAttachmentFrame;
    limits?: [number, number] | readonly KhrJointLimit[] | null;
    limitStiffness?: number;
    limitDamping?: number;
    enableCollision?: boolean;
    drive?: KhrJointDriveSpec | null;
    drives?: KhrJointDriveSpec[];
    breakaway?: KhrJointBreakaway;
  };
  extras?: Record<string, unknown>;
  extensions?: Record<string, unknown>;
}

export type KhrExportNodeSpec = KhrExportNodeTarget & KhrExportNodeFields;

export interface KhrMeshBuffers {
  points: Float32Array;
  indices: Uint32Array;
}

export interface KhrParsedCollider {
  data: KhrColliderDesc;
  sensor: boolean;
  index: number;
  name: string;
  position: Vector3;
  quaternion: Quaternion;
  scale: Vector3;
  /** An animation in the file moves it on its body. */
  animated?: boolean;
}

export interface KhrParsedBody<TBody = unknown> {
  object: Object3D;
  ref: { current: TBody | null };
  motion?: KhrMotion;
  position: Vector3;
  rotation: Quaternion;
  scale: Vector3;
  colliders: KhrParsedCollider[];
  /** An animation in the file moves its node. `object` then stays in the scene, and the body follows it. */
  animated?: boolean;
}

export interface KhrLocalFrame {
  position: Vector3;
  quaternion: Quaternion;
}

export type KhrJointAxisBounds = [
  [number, number] | undefined,
  [number, number] | undefined,
  [number, number] | undefined,
  [number, number] | undefined,
  [number, number] | undefined,
  [number, number] | undefined,
];

/** A spring limit or a limit measured over several axes of one joint. */
export interface KhrCompoundLimit {
  type: "linear" | "angular";
  axes: number[];
  min: number;
  max: number;
  /** `Infinity` for a hard limit. */
  stiffness: number;
  damping: number;
}

export interface CompiledKhrJointLimits {
  lockedAxes: number;
  axisBounds: KhrJointAxisBounds;
  compound: KhrCompoundLimit[];
}

/** Group locks, axis bounds and compound limits for one joint. Masks and bounds index X, Y, Z, then rotations. */
export function compileKhrJointLimits(limits: readonly KhrJointLimit[] = []): CompiledKhrJointLimits {
  const axisBounds: KhrJointAxisBounds = [undefined, undefined, undefined, undefined, undefined, undefined];
  const out: CompiledKhrJointLimits = { lockedAxes: 0, axisBounds, compound: [] };
  let seen = 0;
  for (const limit of limits) {
    const type = limit.angularAxes ? "angular" : "linear";
    const axes = limit.angularAxes ?? limit.linearAxes ?? [];
    const single = axes.length === 1;
    // Over several axes the value is a distance or an angle, which is never negative.
    const min = single ? (limit.min ?? -Infinity) : Math.max(0, limit.min ?? 0);
    const { max = Infinity, stiffness = Infinity, damping = 0 } = limit;
    const zero = min === 0 && max === 0;
    const bits = axes.map((axis) => axis + (type === "angular" ? 3 : 0));
    const free = bits.every((bit) => (seen & (1 << bit)) === 0);
    for (const bit of bits) seen |= 1 << bit;
    if (free && zero && stiffness === Infinity) for (const bit of bits) out.lockedAxes |= 1 << bit;
    else if (free && single && stiffness === Infinity) axisBounds[bits[0]!] = [min, max];
    // Held at zero, each axis is independent.
    else if (zero) for (const axis of axes) out.compound.push({ type, axes: [axis], min, max, stiffness, damping });
    else out.compound.push({ type, axes: [...axes], min, max, stiffness, damping });
  }
  return out;
}

export interface KhrParsedJoint<TBody = unknown, TJoint = unknown> {
  index: number;
  name: string;
  ref: { current: TJoint | null };
  first: KhrParsedBody<TBody>;
  second: KhrParsedBody<TBody>;
  contacts: boolean;
  a: KhrLocalFrame;
  b: KhrLocalFrame;
  limits: KhrJointLimit[];
  lockedAxes: number;
  axisBounds: KhrJointAxisBounds;
  compound: KhrCompoundLimit[];
  /** Nodes of `a` and `b` that an animation moves on their bodies. Each such anchor follows its node. */
  follow?: [number | undefined, number | undefined];
  /** The one free axis, 0-5, or 3 for a ball joint. */
  axis: number | undefined;
  drives: KhrJointDrive[];
  breakaway?: KhrJointBreakaway;
}

export interface KhrParsedAsset<TBody = unknown, TJoint = unknown> {
  scene: Object3D;
  animations: AnimationClip[];
  nodes: Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody<TBody> }>;
  meshes: Map<number, Object3D>;
  bodies: KhrParsedBody<TBody>[];
  joints: KhrParsedJoint<TBody, TJoint>[];
  physics: KhrRootPhysicsExt;
  shapes: KhrSchemaShape[] | undefined;
  parser: { json: unknown; associations: Map<unknown, { nodes?: number; meshes?: number } | undefined> };
  warn: (message: string) => null;
}

export type KhrColliderShape =
  | KhrImplicitShape
  | { type: "convexHull"; vertices: Float32Array; meshNodeName?: string }
  | { type: "trimesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string };

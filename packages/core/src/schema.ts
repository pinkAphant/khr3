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

type Round = { height?: number; radiusTop?: number; radiusBottom?: number };

/** Native collider options emitted under extras.khr3. */
export interface KhrShapeExtras {
  borderRadius?: number;
  /** POINTS are cell centers on a grid anchored at the first point. */
  voxelSize?: number | Vec3Tuple;
  compound?: boolean;
  heightfield?: boolean;
  /** Preserve indexed convex faces, or run native VHACD on a triangle mesh. */
  meshMode?: "convexMesh" | "convexDecomposition";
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
  /** khr3: rounded mesh collider (Rapier roundConvexHull / roundConvexMesh). */
  extras?: ShapeMetadata;
  shape?: number;
  node?: number;
  mesh?: number;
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

export interface KhrJointDesc {
  limits?: KhrJointLimit[];
  drives?: KhrJointDrive[];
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
  collider?: KhrShapeExtras & {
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
  trigger?: KhrShapeExtras & {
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
  };
  extras?: Record<string, unknown>;
  extensions?: Record<string, unknown>;
}

export type KhrExportNodeSpec = KhrExportNodeTarget & KhrExportNodeFields;

export interface KhrMeshBuffers {
  points: Float32Array;
  indices: Uint32Array;
  /** Primitive kind of a non-hull mesh collider: TRIANGLES (default), LINES/LINE_STRIP/LINE_LOOP as segment pairs, or POINTS. */
  kind?: "triangles" | "lines" | "points";
  /** `extras.khr3.compound` on a convexHull mesh collider: one convex hull per mesh primitive (Parry Compound). */
  parts?: Float32Array[];
  /** `extras.khr3.heightfield` on a regular XZ grid mesh collider (Parry HeightField). */
  heightfield?: KhrHeightfield;
}

export interface KhrHeightfield {
  /** Cells along Z (rows) and X (columns); heights has (nrows + 1) * (ncols + 1) entries, column-major. */
  nrows: number;
  ncols: number;
  heights: Float32Array;
  /** Grid extent along X and Z, and the height multiplier (1). */
  scale: { x: number; y: number; z: number };
  /** Grid center in the collider frame (Parry heightfields are centered on X/Z). */
  center: { x: number; y: number; z: number };
}

export interface KhrParsedCollider {
  data: KhrColliderDesc;
  sensor: boolean;
  index: number;
  name: string;
  position: Vector3;
  quaternion: Quaternion;
  scale: Vector3;
}

export interface KhrParsedBody<TBody = unknown> {
  object: Object3D;
  ref: { current: TBody | null };
  motion?: KhrMotion;
  position: Vector3;
  rotation: Quaternion;
  scale: Vector3;
  colliders: KhrParsedCollider[];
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

export interface CompiledKhrJointLimits {
  lockedAxes: number;
  axisBounds: KhrJointAxisBounds;
  springDrives?: KhrJointDrive[];
  unsupported?: string;
}

export function compileKhrJointLimits(limits: readonly KhrJointLimit[] | undefined): CompiledKhrJointLimits {
  let lockedAxes = 0;
  let seenMask = 0;
  const axisBounds: KhrJointAxisBounds = [undefined, undefined, undefined, undefined, undefined, undefined];
  const springDrives: KhrJointDrive[] = [];
  let unsupported: string | undefined;

  for (const limit of limits ?? []) {
    const isAngular = limit.angularAxes !== undefined;
    const axes = (isAngular ? limit.angularAxes : limit.linearAxes) ?? [];
    const offset = isAngular ? 3 : 0;
    const rawStiffness = limit.stiffness;
    const rawDamping = limit.damping;
    if (
      (rawStiffness !== undefined && (!Number.isFinite(rawStiffness) && rawStiffness !== Infinity || rawStiffness < 0)) ||
      (rawDamping !== undefined && (!Number.isFinite(rawDamping) || rawDamping < 0))
    ) {
      unsupported ??= "invalid limit stiffness/damping";
    }
    const finiteStiffness = rawStiffness !== undefined && Number.isFinite(rawStiffness) && rawStiffness >= 0;
    const hasDamping = rawDamping !== undefined && Number.isFinite(rawDamping) && rawDamping > 0;
    // Per KHR_physics_rigid_bodies, omitted stiffness defaults to +Infinity (hard limit),
    // so damping without a finite stiffness must NOT silently downgrade to stiffness = 0.
    const soft = finiteStiffness;
    const dampingOnlyHard = !finiteStiffness && hasDamping;

    const isZeroTarget =
      limit.max === 0 && (limit.min === 0 || (limit.min === undefined && axes.length > 1));
    const isPointTarget =
      isZeroTarget ||
      (axes.length === 1 &&
        limit.min !== undefined &&
        limit.max !== undefined &&
        Number.isFinite(limit.min) &&
        limit.min === limit.max);

    if ((soft && !isPointTarget) || dampingOnlyHard) unsupported ??= "soft limits";

    const locked = !soft && !dampingOnlyHard && isZeroTarget;
    if (!locked && !soft && axes.length > 1) unsupported ??= "coupled limits";

    for (const rawAx of axes) {
      if (rawAx !== 0 && rawAx !== 1 && rawAx !== 2) continue;
      const idx = (offset + rawAx) as 0 | 1 | 2 | 3 | 4 | 5;
      const bit = 1 << idx;
      if ((seenMask & bit) !== 0) unsupported ??= "overlapping joint limits";
      seenMask |= bit;
      if (locked) {
        lockedAxes |= bit;
      } else if (soft && isPointTarget) {
        springDrives.push({
          type: isAngular ? "angular" : "linear",
          axis: rawAx,
          mode: "force",
          positionTarget: limit.min ?? 0,
          velocityTarget: 0,
          stiffness: finiteStiffness ? limit.stiffness! : 0,
          damping: limit.damping ?? 0,
        });
      } else if (axes.length === 1) {
        axisBounds[idx] = [limit.min ?? -Infinity, limit.max ?? Infinity];
      }
    }
  }

  return {
    lockedAxes,
    axisBounds,
    ...(springDrives.length > 0 ? { springDrives } : {}),
    ...(unsupported !== undefined ? { unsupported } : {}),
  };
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
  spherical: boolean;
  axis: number | undefined;
  bounds: [number, number] | undefined;
  drives: KhrJointDrive[];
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
  | { type: "convexHull"; vertices: Float32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "trimesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "convexMesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string; borderRadius?: number }
  | { type: "convexDecomposition"; vertices: Float32Array; indices: Uint32Array; meshNodeName?: string };

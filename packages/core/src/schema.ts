import type { AnimationClip, Object3D, Quaternion, Vector3 } from "three";

type XYZ = [number, number, number];
type Round = { height?: number; radiusTop?: number; radiusBottom?: number };
type Combine = "average" | "minimum" | "maximum" | "multiply";

export type KhrSchemaShape =
  | { type: "box"; box?: { size?: XYZ } }
  | { type: "sphere"; sphere?: { radius?: number } }
  | { type: "capsule"; capsule?: Round }
  | { type: "cylinder"; cylinder?: Round }
  | { type: "plane"; plane?: { sizeX?: number; sizeZ?: number; doubleSided?: boolean } };

export interface KhrPhysicsMaterial {
  staticFriction?: number;
  dynamicFriction?: number;
  restitution?: number;
  frictionCombine?: Combine;
  restitutionCombine?: Combine;
}

export interface KhrSchemaCollisionFilter {
  collisionSystems?: string[];
  notCollideWithSystems?: string[];
  collideWithSystems?: string[];
}

export interface KhrMotion {
  isKinematic?: boolean;
  mass?: number;
  centerOfMass?: XYZ;
  inertiaDiagonal?: XYZ;
  inertiaOrientation?: [number, number, number, number];
  linearVelocity?: XYZ;
  angularVelocity?: XYZ;
  gravityFactor?: number;
}

export type KhrGeometryDesc = {
  convexHull?: boolean;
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

export interface KhrParsedJoint<TBody = unknown, TJoint = unknown> {
  index: number;
  name: string;
  ref: { current: TJoint | null };
  first: KhrParsedBody<TBody>;
  second: KhrParsedBody<TBody>;
  contacts: boolean;
  a: KhrLocalFrame;
  b: KhrLocalFrame;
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

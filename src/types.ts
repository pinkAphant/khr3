import type { Ref, RefObject } from "react";
import type { Group, Object3D, Quaternion, Vector3 } from "three";
import type { ThreeElements } from "@react-three/fiber";
import type {
  ContactForceHandler,
  CollisionEnterHandler,
  CollisionExitHandler,
  IntersectionEnterHandler,
  IntersectionExitHandler,
  RapierRigidBody,
} from "@react-three/rapier";
import type { ImpulseJoint } from "@dimforge/rapier3d-compat";

export type KhrGlbHandlers = {
  onIntersectionEnter?: IntersectionEnterHandler;
  onIntersectionExit?: IntersectionExitHandler;
  onCollisionEnter?: CollisionEnterHandler;
  onCollisionExit?: CollisionExitHandler;
  onContactForce?: ContactForceHandler;
};

export type KhrGlbProps = Omit<ThreeElements["group"], "children" | "ref"> & KhrGlbHandlers & {
  ref?: Ref<Group>;
  src: string;
  onAsset?: (asset: KhrParsedAsset) => void;
};

type XYZ = [number, number, number];
type Round = { height?: number; radiusTop?: number; radiusBottom?: number };
type Combine = "average" | "minimum" | "maximum" | "multiply";

export type KhrImplicitShape =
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

export interface KhrCollisionFilter {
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

export type KhrGeometryDesc = { convexHull?: boolean } & (
  | { shape: number; node?: never }
  | { node: number; shape?: never }
);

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
  collisionFilters?: KhrCollisionFilter[];
  physicsJoints?: KhrJointDesc[];
}

export interface KhrRootShapesExt {
  shapes?: KhrImplicitShape[];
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

export interface KhrParsedBody {
  object: Object3D;
  ref: RefObject<RapierRigidBody | null>;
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

export interface KhrParsedJoint {
  index: number;
  name: string;
  ref: RefObject<ImpulseJoint | undefined>;
  first: KhrParsedBody;
  second: KhrParsedBody;
  contacts: boolean;
  a: KhrLocalFrame;
  b: KhrLocalFrame;
  spherical: boolean;
  axis: number | undefined;
  bounds: [number, number] | undefined;
  drives: KhrJointDrive[];
}

export interface KhrParsedAsset {
  scene: Object3D;
  nodes: Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody }>;
  bodies: KhrParsedBody[];
  joints: KhrParsedJoint[];
  physics: KhrRootPhysicsExt;
  shapes: KhrImplicitShape[] | undefined;
  parser: { json: unknown; associations: Map<unknown, { nodes?: number } | undefined> };
  warn: (message: string) => null;
}

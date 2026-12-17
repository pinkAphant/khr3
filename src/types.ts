import type { Ref } from "react";
import type { Group } from "three";
import type { ThreeElements } from "@react-three/fiber";
import type { IntersectionEnterHandler, IntersectionExitHandler } from "@react-three/rapier";

export type KhrGlbProps = Omit<ThreeElements["group"], "children" | "ref"> & {
  ref?: Ref<Group>;
  src: string;
  onIntersectionEnter?: IntersectionEnterHandler;
  onIntersectionExit?: IntersectionExitHandler;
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

export interface KhrJointDesc {
  limits?: KhrJointLimit[];
  drives?: {
    type: "linear" | "angular";
    axis: number;
    mode: "force" | "acceleration";
    positionTarget?: number;
    velocityTarget?: number;
    stiffness?: number;
    damping?: number;
    maxForce?: number;
  }[];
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

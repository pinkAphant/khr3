import type { ThreeElements } from "@react-three/fiber";
import type { IntersectionEnterHandler, IntersectionExitHandler } from "@react-three/rapier";

export type KhrGlbProps = Pick<ThreeElements["group"], "position" | "rotation" | "quaternion" | "visible" | "name"> & {
  src: string;
  onIntersectionEnter?: IntersectionEnterHandler;
  onIntersectionExit?: IntersectionExitHandler;
};

type XYZ = [number, number, number];
type Round = { height?: number; radiusTop?: number; radiusBottom?: number };
export type Shape =
  | { type: "box"; box?: { size?: XYZ } }
  | { type: "sphere"; sphere?: { radius?: number } }
  | { type: "capsule"; capsule?: Round }
  | { type: "cylinder"; cylinder?: Round }
  | { type: "plane"; plane?: { sizeX?: number; sizeZ?: number; doubleSided?: boolean } };

export interface Collider {
  geometry: { shape?: number; mesh?: number; convexHull?: boolean };
  physicsMaterial?: number;
  collisionFilter?: number;
}
export interface PhysicsNode {
  motion?: {
    isKinematic?: boolean;
    mass?: number;
    centerOfMass?: XYZ;
    inertiaDiagonal?: XYZ;
    inertiaOrientation?: [number, number, number, number];
    linearVelocity?: XYZ;
    angularVelocity?: XYZ;
    gravityFactor?: number;
  };
  collider?: Collider;
  trigger?: Collider | { nodes: number[] };
  joint?: { joint: number; connectedNode: number; enableCollision?: boolean };
}
type Combine = "average" | "minimum" | "maximum" | "multiply";
export interface Physics {
  physicsMaterials?: {
    dynamicFriction?: number; staticFriction?: number; restitution?: number;
    frictionCombine?: Combine; restitutionCombine?: Combine;
  }[];
  collisionFilters?: {
    collisionSystems?: string[]; collideWithSystems?: string[]; notCollideWithSystems?: string[];
  }[];
  physicsJoints?: {
    limits?: { linearAxes?: number[]; angularAxes?: number[]; min?: number; max?: number; stiffness?: number; damping?: number }[];
    drives?: { type: "linear" | "angular"; axis: number; mode?: "force" | "acceleration";
      positionTarget?: number; velocityTarget?: number; stiffness?: number; damping?: number; maxForce?: number }[];
  }[];
}

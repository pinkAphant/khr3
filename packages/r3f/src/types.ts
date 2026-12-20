import type { Ref } from "react";
import type { Group } from "three";
import type { ThreeElements } from "@react-three/fiber";
import type {
  CollisionEnterHandler,
  CollisionExitHandler,
  ContactForceHandler,
  IntersectionEnterHandler,
  IntersectionExitHandler,
  RapierRigidBody,
} from "@react-three/rapier";
import type RAPIER from "@dimforge/rapier3d-compat";
import type {
  KhrParsedAsset as CoreParsedAsset,
  KhrParsedBody as CoreParsedBody,
  KhrParsedJoint as CoreParsedJoint,
} from "@khr3/core";

export type {
  KhrColliderDesc,
  KhrGeometryDesc,
  KhrJointDesc,
  KhrJointDrive,
  KhrJointLimit,
  KhrLocalFrame,
  KhrMeshBuffers,
  KhrMotion,
  KhrNodeJoint,
  KhrNodePhysicsExt,
  KhrParsedCollider,
  KhrPhysicsMaterial,
  KhrRootPhysicsExt,
  KhrRootShapesExt,
  KhrSchemaCollisionFilter as KhrCollisionFilter,
  KhrSchemaShape as KhrImplicitShape,
  KhrTriggerDesc,
} from "@khr3/core";

export type KhrParsedBody = CoreParsedBody<RapierRigidBody>;
export type KhrParsedJoint = CoreParsedJoint<RapierRigidBody, RAPIER.ImpulseJoint>;
export type KhrParsedAsset = CoreParsedAsset<RapierRigidBody, RAPIER.ImpulseJoint>;

export type KhrGlbHandlers = {
  onIntersectionEnter?: IntersectionEnterHandler;
  onIntersectionExit?: IntersectionExitHandler;
  onCollisionEnter?: CollisionEnterHandler;
  onCollisionExit?: CollisionExitHandler;
  onContactForce?: ContactForceHandler;
};

export type KhrGlbProps = Omit<ThreeElements["group"], "children" | "ref"> &
  KhrGlbHandlers & {
    ref?: Ref<Group>;
    src: string;
    onAsset?: (asset: KhrParsedAsset) => void;
  };

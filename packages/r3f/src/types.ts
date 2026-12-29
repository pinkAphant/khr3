import type { Ref, RefObject } from "react";
import type { Group } from "three";
import type { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { ThreeElements } from "@react-three/fiber";
import type {
  CollisionEnterHandler,
  CollisionExitHandler,
  ContactForceHandler,
  IntersectionEnterHandler,
  IntersectionExitHandler,
  RapierRigidBody,
} from "@pinkaphant/react-three-rapier";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import type {
  KhrParsedAsset as CoreParsedAsset,
  KhrParsedBody as CoreParsedBody,
  KhrParsedCollider,
  KhrParsedJoint as CoreParsedJoint,
} from "@khr3/core";

export type {
  CompiledKhrJointLimits,
  KhrColliderDesc,
  KhrGeometryDesc,
  KhrJointAxisBounds,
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

export type KhrColliderProps = KhrGlbHandlers & {
  item: KhrParsedCollider;
  asset: KhrParsedAsset;
  density?: number;
  onCollider?: (collider: RAPIER.Collider | null) => void;
};

export interface KhrJointProps {
  link: KhrParsedJoint;
  firstRef?: RefObject<RapierRigidBody | null>;
  secondRef?: RefObject<RapierRigidBody | null>;
  warn?: (message: string) => unknown;
}

export type KhrSceneProps = Omit<ThreeElements["group"], "children" | "ref"> &
  KhrGlbHandlers & {
    ref?: Ref<Group>;
    asset: KhrParsedAsset;
    fixed?: boolean;
    density?: number;
    onAsset?: (asset: KhrParsedAsset) => void;
  };

export type KhrGlbProps = Omit<KhrSceneProps, "asset"> & {
  src: string;
  useDraco?: boolean | string;
  useMeshopt?: boolean;
  extendLoader?: (loader: GLTFLoader) => void;
};

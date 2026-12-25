import type { Ref, RefObject } from "react";
import type { Group, Quaternion, Vector3 } from "three";
import type { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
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
  KhrParsedCollider,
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

export interface KhrBodyMassOptions {
  /** Node world/local scale applied to `centerOfMass` and `inertiaDiagonal` (`default: [1, 1, 1]`). */
  scale?: Vector3;
  /** Optional uniform density override in `kg/m^3`; `undefined` restores authored KHR mass properties or natural collider densities. */
  density?: number;
  /** Optional rotation mapping KHR node-local axes into the Rapier RigidBody's local frame. */
  nodeToBody?: Quaternion | readonly [number, number, number, number];
}

export type KhrColliderProps = KhrGlbHandlers & {
  item: KhrParsedCollider;
  asset: KhrParsedAsset;
  /** Optional uniform density override in `kg/m^3` for non-sensor colliders. */
  density?: number;
  /** Optional parent RigidBody ref (used immediately for infinite `HalfSpace` planes when provided). */
  parentBody?: RefObject<RapierRigidBody | null>;
  /** Optional ref callback invoked with the live `RAPIER.Collider` on mount and `null` on unmount. */
  onCollider?: (collider: RAPIER.Collider | null) => void;
};

export interface KhrJointProps {
  link: KhrParsedJoint;
  /** Optional first endpoint RigidBody ref override (defaults to `link.first.ref`). */
  firstRef?: RefObject<RapierRigidBody | null>;
  /** Optional second endpoint RigidBody ref override (defaults to `link.second.ref`). */
  secondRef?: RefObject<RapierRigidBody | null>;
}

export type KhrSceneProps = Omit<ThreeElements["group"], "children" | "ref"> &
  KhrGlbHandlers & {
    ref?: Ref<Group>;
    asset: KhrParsedAsset;
    /** Optional uniform density override in `kg/m^3` applied across dynamic rigid bodies. */
    density?: number;
    onAsset?: (asset: KhrParsedAsset) => void;
  };

export type KhrGlbProps = Omit<KhrSceneProps, "asset"> & {
  src: string;
  /** Optional `GLTFLoader` configurator forwarded to R3F `useLoader` (e.g. Draco / KTX2 decoders). */
  extendLoader?: (loader: GLTFLoader) => void;
};

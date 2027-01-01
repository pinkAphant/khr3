import type { Ref } from "react";
import type { Group, Object3D } from "three";
import type { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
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
  KhrCombineMode,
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
  /** Friction and restitution rule this collider carries. */
  version: [RAPIER.CoefficientCombineRule, RAPIER.CoefficientCombineRule];
  /** The body's node. Animated colliders sit on the body as their nodes sit on this one. */
  frame: Object3D;
  /** An animation resized the collider, so the body's mass properties need building again. */
  onResize: () => void;
  /** A copy that only carries another rule. */
  twin?: boolean;
  /** Whether the world mixes combine modes, so that pairs must be matched by version. */
  hooked: boolean;
};

export interface KhrJointProps {
  link: KhrParsedJoint;
  nodes: KhrParsedAsset["nodes"];
  /** Mounted `asset.scene`; joint distances follow the world scale of the group it sits in. */
  mountedScene?: Object3D;
  warn?: (message: string) => unknown;
}

export type KhrSceneProps = Omit<ThreeElements["group"], "children" | "ref"> &
  KhrGlbHandlers & {
    ref?: Ref<Group>;
    asset: KhrParsedAsset;
    onAsset?: (asset: KhrParsedAsset) => void;
  };

export interface KhrGlbLoaderOptions {
  /** Enable Draco geometry decompression (`true` by default) or pass a custom decoder URL/path. */
  draco?: boolean | string;
  /** Enable `EXT_meshopt_compression` decoding (`true` by default). */
  meshopt?: boolean;
  /** Enable `KHR_texture_basisu` KTX2 GPU texture transcoding (`false` by default) or pass a custom Basis transcoder path. */
  ktx2?: boolean | string;
  /** Hook called with the underlying `GLTFLoader` instance to register custom `GLTFLoaderPlugin`s. */
  extendLoader?: (loader: GLTFLoader) => void;
}

export interface KhrGlbPreloadOptions extends KhrGlbLoaderOptions {
  /** Optional initialized Three.js `WebGPURenderer` or `WebGLRenderer` for `KTX2Loader.detectSupport` outside React. */
  renderer?: unknown;
}

export type KhrGlbProps = Omit<KhrSceneProps, "asset"> &
  KhrGlbLoaderOptions & {
    src: string;
  };

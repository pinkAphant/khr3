import type * as THREE from "three";
import type { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { KTX2Loader } from "three/examples/jsm/loaders/KTX2Loader.js";
import type { RawGltfJson } from "@khr3/core";

export { KhrValidationError, PINNED_KHR_SPECS } from "@khr3/core";

/** `RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES` (144) — merges duplicate vertices and suppresses internal seam ghost normals. */
export const KHR_TRIMESH_FLAGS = 144;

export interface LoadKhrGlbOptions {
    loader?: GLTFLoader;
    /** Path/URL to Draco WASM/JS decoders (`false` disables attaching `DRACOLoader`). */
    dracoDecoderPath?: string | false;
    /** Path/URL to Basis Universal KTX2 WASM/JS transcoders (defaults to `"/basis/"`; `false` disables attaching `KTX2Loader`). */
    ktx2TranscoderPath?: string | false;
    /** Optional pre-configured `KTX2Loader` instance (`false` disables attaching `KTX2Loader`). */
    ktx2Loader?: KTX2Loader | false;
}

export interface UseKhrGlbOptions {
    extendLoader?: (loader: GLTFLoader) => void;
    cacheKey?: string;
    /** Path/URL to Draco WASM/JS decoders (`false` disables attaching `DRACOLoader`). */
    dracoDecoderPath?: string | false;
    /** Path/URL to Basis Universal KTX2 WASM/JS transcoders (defaults to `"/basis/"`; `false` disables attaching `KTX2Loader`). */
    ktx2TranscoderPath?: string | false;
}

export type KhrCombineMode = "average" | "minimum" | "maximum" | "multiply";

/** Flat authoring form used by CAD compilers. Serialized glTF uses the nested `KhrSchemaShape`. */
export type KhrImplicitShape =
    | { type: "box"; size: [number, number, number] }
    | { type: "sphere"; radius: number }
    | { type: "cylinder"; height: number; radiusTop: number; radiusBottom: number }
    | { type: "capsule"; height: number; radiusTop: number; radiusBottom: number }
    | { type: "plane"; sizeX: number; sizeZ: number; doubleSided: boolean };

export type KhrMeshColliderGeometry =
    | { type: "convexHull"; vertices: Float32Array; meshNodeName: string }
    | { type: "trimesh"; vertices: Float32Array; indices: Uint32Array; meshNodeName: string };

export type KhrColliderGeometry = KhrImplicitShape | KhrMeshColliderGeometry;
export type KhrColliderShape = KhrColliderGeometry;

export interface KhrCollisionFilter {
    collisionSystems?: string[];
    collideWithSystems?: string[];
    notCollideWithSystems?: string[];
}

export interface KhrColliderSpec {
    /** Adapter density, in kg/m³. KHR has no collider density field. */
    density?: number;
    shape: KhrColliderGeometry;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    friction?: number;
    staticFriction?: number;
    dynamicFriction?: number;
    restitution?: number;
    frictionCombine?: KhrCombineMode;
    restitutionCombine?: KhrCombineMode;
    collisionFilter?: number;
    collisionGroups?: number;
}

/**
 * A `KHR_physics_rigid_bodies` trigger with `geometry`: a volume that reports overlaps and never pushes back.
 * It adds no mass or inertia. A compound trigger (`trigger.nodes`) is accepted on load; its member nodes
 * each carry their own `trigger.geometry` and appear here individually.
 */
export interface KhrTriggerSpec {
    collisionFilter?: number;
    collisionGroups?: number;
    nodeName: string;
    /** The body the trigger moves with: the nearest node with `motion`, itself or an ancestor. `null` means static. */
    ownerBodyNodeName: string | null;
    shape: KhrColliderGeometry;
    /** Pose relative to the owning body's node, or in scene space when the trigger is static. */
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    object: THREE.Object3D;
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

export interface KhrAttachmentFrame {
    translation?: [number, number, number];
    rotation?: [number, number, number, number];
}

export interface KhrJointSpec {
    /** The original KHR table entry, including unimplemented limits and drives. Present after a GLB load. */
    definition?: Record<string, unknown>;
    frame1?: [number, number, number, number];
    frame2?: [number, number, number, number];
    attachmentNodeNames?: [string, string];
    unsupported?: string;
    index: number;
    nodeName: string;
    connectedNodeName: string;
    kind: "revolute" | "prismatic" | "fixed" | "spherical" | "generic";
    /** Linear XYZ followed by angular XYZ, in attachment space. */
    axes?: ("unlimited" | "locked" | [number, number])[];
    softAxes?: number[];
    axis: [number, number, number];
    limits: [number, number] | null;
    limitStiffness?: number;
    limitDamping?: number;
    enableCollision: boolean;
    /** Authoring shorthand. Export encodes this into `drives` when `drives` is empty. */
    drive?: KhrJointDriveSpec | null;
    drives: KhrJointDriveSpec[];
    anchor1: [number, number, number];
    anchor2: [number, number, number];
}

export interface KhrBodySpec {
    nodeName: string;
    isKinematic: boolean;
    hasExplicitMotion?: boolean;
    mass?: number;
    centerOfMass?: [number, number, number];
    inertiaDiagonal?: [number, number, number];
    inertiaOrientation?: [number, number, number, number];
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityFactor?: number;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    colliders: KhrColliderSpec[];
    joint: KhrJointSpec | null;
    object: THREE.Object3D;
}

export interface KhrAssetBundle {
    /** Original document, including KHR tables, node extensions and extras. */
    json?: RawGltfJson;
    collisionFilters?: KhrCollisionFilter[];
    joints?: KhrJointSpec[];
    diagnostics?: string[];
    scene: THREE.Group;
    bodies: KhrBodySpec[];
    /** `KHR_physics_rigid_bodies` triggers. Absent on bundles built before trigger support; treat as empty. */
    triggers?: KhrTriggerSpec[];
}

export type KhrLoadedBundle = KhrAssetBundle;

export interface KhrExportNodeSpec {
    nodeName: string;
    motion?: {
        isKinematic?: boolean;
        mass?: number;
        centerOfMass?: [number, number, number];
        inertiaDiagonal?: [number, number, number];
        inertiaOrientation?: [number, number, number, number];
        linearVelocity?: [number, number, number];
        angularVelocity?: [number, number, number];
        gravityFactor?: number;
    };
    collider?: {
        shape?: KhrImplicitShape;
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
    /** Exactly one of `shape` or `meshNodeName` (with `convexHull`). */
    trigger?: {
        collisionSystems?: string[];
        collideWithSystems?: string[];
        notCollideWithSystems?: string[];
        shape?: KhrImplicitShape;
        meshNodeName?: string;
        convexHull?: boolean;
    };
    joint?: {
        connectedNodeName: string;
        kind: "revolute" | "prismatic" | "fixed" | "spherical";
        /** Direction in the child attachment frame. */
        axis?: [number, number, number];
        /** Local to the authored child node. Defaults to its origin. */
        frame?: KhrAttachmentFrame;
        /** Local to the connected node. Defaults to the matching world pivot. */
        connectedFrame?: KhrAttachmentFrame;
        limits?: [number, number] | null;
        limitStiffness?: number;
        limitDamping?: number;
        enableCollision?: boolean;
        drive?: KhrJointDriveSpec | null;
        drives?: KhrJointDriveSpec[];
    };
    extras?: Record<string, unknown>;
    extensions?: Record<string, unknown>;
}

export interface KhrNodeJoint {
  connectedNode: number;
  joint: number;
  enableCollision?: boolean;
}

export interface KhrNodePhysicsExt {
  motion?: Record<string, unknown>;
  collider?: KhrColliderSpec;
  trigger?: KhrTriggerSpec;
  joint?: KhrNodeJoint;
}

export interface KhrRootPhysicsExt {
  physicsMaterials?: unknown[];
  collisionFilters?: KhrCollisionFilter[];
  physicsJoints?: KhrJointSpec[];
}

export interface KhrRootShapesExt {
  shapes?: KhrSchemaShape[];
}

/** Serialized glTF `KHR_implicit_shapes` shape form (nested per the Khronos schema). */
export type KhrSchemaShape =
    | { type: "box"; box: { size: [number, number, number] } }
    | { type: "sphere"; sphere: { radius: number } }
    | { type: "cylinder"; cylinder: { height: number; radiusTop: number; radiusBottom: number } }
    | { type: "capsule"; capsule: { height: number; radiusTop: number; radiusBottom: number } }
    | { type: "plane"; plane: { sizeX: number; sizeZ: number; doubleSided: boolean } };

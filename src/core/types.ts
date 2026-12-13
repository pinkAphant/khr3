import type * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";
import type { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import type { KTX2Loader } from "three/examples/jsm/loaders/KTX2Loader.js";

export class KhrValidationError extends Error {
    constructor(message: string) {
        super(message);
        this.name = "KhrValidationError";
    }
}

/** `RAPIER.TriMeshFlags.FIX_INTERNAL_EDGES` (144) — merges duplicate vertices and suppresses internal seam ghost normals. */
export const KHR_TRIMESH_FLAGS = 144;

export const PINNED_KHR_SPECS = {
    KHR_implicit_shapes: {
        status: "Release Candidate",
        schemaUrl: "https://github.com/KhronosGroup/glTF/tree/main/extensions/2.0/Khronos/KHR_implicit_shapes",
    },
    KHR_physics_rigid_bodies: {
        status: "Draft",
        schemaUrl: "https://github.com/eoineoineoin/glTF_Physics/tree/master/extensions/2.0/Khronos/KHR_physics_rigid_bodies",
    },
    OMI_vehicle_wheel: {
        status: "OMI Draft",
        schemaUrl: "https://github.com/omigroup/gltf-extensions/tree/main/extensions/2.0/OMI_vehicle_wheel",
    },
    OMI_vehicle_thruster: {
        status: "OMI Draft",
        schemaUrl: "https://github.com/omigroup/gltf-extensions/tree/main/extensions/2.0/OMI_vehicle_thruster",
    },
} as const;

export interface CurvePoint {
    x: number;
    y: number;
    r_in?: number;
    r_out?: number;
    w_in?: number;
    w_out?: number;
}

export interface CurveData {
    points: CurvePoint[];
    samples?: number;
}

export type KhrCurvePoint = CurvePoint;
export type KhrCurveData = CurveData;

export interface KhrCarConfig {
    controlMode?: "VELOCITY" | "POSITION";
    engineHorsepower?: number;
    engineMaxRPM?: number;
    gearRatios?: number[];
    finalDriveRatio?: number;
    transmissionMode?: "auto" | "manual";
    shiftUpRPM?: number;
    shiftDownRPM?: number;
    shiftCooldown?: number;
    steerRate?: number;
    maxSteerAngle?: number;
    reverseTorqueScale?: number;
    reverseRPMScale?: number;
    engineTorqueCurveData?: KhrCurveData;
    steerAngleCurveData?: KhrCurveData;
}

export interface KhrDroneConfig {
    controlMode?: "VELOCITY" | "POSITION" | "FLIGHT" | "6DOF";
    maxYawRate?: number;
    maxHorizSpeed?: number;
    maxVertSpeed?: number;
    maxTiltAngle?: number;
    airDragFactor?: number;
    TILT_P?: number;
    TILT_D?: number;
    YAW_POS_P?: number;
    YAW_VEL_P?: number;
    VERT_POS_P?: number;
    VERT_POS_D?: number;
    HORIZ_POS_P?: number;
    HORIZ_POS_D?: number;
    HORIZ_VEL_P?: number;
    VERT_VEL_P?: number;
}

export interface KhrFlightConfig {
    controlMode?: "VELOCITY" | "POSITION" | "FLIGHT" | "6DOF";
    wingArea?: number;
    aspectRatio?: number;
    liftSlope?: number;
    zeroLiftDrag?: number;
    inducedDragFactor?: number;
    sideForceSlope?: number;
    stallAngle?: number;
    airDensity?: number;
    aeroCenterOffset?: [number, number, number];
    maxPitchRate?: number;
    maxRollRate?: number;
    maxYawRate?: number;
    rateP?: number;
    turnCoordGain?: number;
    controlAuthorityTorque?: number;
    baseControlTorque?: number;
    throttleRate?: number;
    autoThrottleDecay?: boolean;
    linearDamping6DOF?: number;
}

export interface KhrPluginOptions {
    extractRole?: (nodeName: string, extras: Record<string, unknown>) => string | null;
    isSocketNode?: (nodeName: string, extras: Record<string, unknown>) => boolean | string;
}

export interface LoadKhrGlbOptions extends KhrPluginOptions {
    loader?: GLTFLoader;
    /** Path/URL to Draco WASM/JS decoders (`false` disables attaching `DRACOLoader`). */
    dracoDecoderPath?: string | false;
    /** Path/URL to Basis Universal KTX2 WASM/JS transcoders (defaults to `"/basis/"`; `false` disables attaching `KTX2Loader`). */
    ktx2TranscoderPath?: string | false;
    /** Optional pre-configured `KTX2Loader` instance (`false` disables attaching `KTX2Loader`). */
    ktx2Loader?: KTX2Loader | false;
}

export interface UseKhrGlbOptions extends KhrPluginOptions {
    extendLoader?: (loader: GLTFLoader) => void;
    cacheKey?: string;
    /** Path/URL to Draco WASM/JS decoders (`false` disables attaching `DRACOLoader`). */
    dracoDecoderPath?: string | false;
    /** Path/URL to Basis Universal KTX2 WASM/JS transcoders (defaults to `"/basis/"`; `false` disables attaching `KTX2Loader`). */
    ktx2TranscoderPath?: string | false;
}

export interface OmiVehicleWheelSpec {
    radius: number;
    width: number;
    maxForce?: number;
    steering?: boolean;
    propulsion?: boolean;
    maxSteeringAngle?: number;
    suspensionStiffness?: number;
    suspensionDampingCompression?: number;
    suspensionDampingRebound?: number;
    suspensionTravel?: number;
}

export interface EcctrlWheelTag {
    nodeName: string;
    object: THREE.Object3D;
    position: [number, number, number];
    quaternion?: [number, number, number, number];
    radius: number;
    width: number;
    steer: boolean;
    steerInvert?: boolean;
    drive: boolean;
    driveInvert?: boolean;
    brake: boolean;
    travel: number;
    sag: number;
    springK?: number;
    dampingC?: number;
    maxBrakeTorque?: number;
    maxSteeringAngle?: number;
    rollingResistanceCoef?: number;
    wheelDensity?: number;
    driveTorqueWeight?: number;
    tireGripFactor?: number;
    latFrictionEllipseScale?: number;
    relaxLngRate?: number;
    relaxLatRate?: number;
    lngSlipRatioCurveData?: KhrCurveData;
    latSlipRatioCurveData?: KhrCurveData;
}

export interface OmiVehicleThrusterSpec {
    maxForce: number;
    maxGimbalAngle?: number;
}

export interface EcctrlPropellerTag {
    nodeName: string;
    object: THREE.Object3D;
    position: [number, number, number];
    quaternion?: [number, number, number, number];
    maxThrust: number;
    torqueRatio?: number;
    invertThrust?: boolean;
    invertTorque?: boolean;
    spinVisual?: boolean;
    boostMultiplier?: number;
    idleSpin?: number;
    maxGimbalAngle?: number;
}

export type KhrCombineMode = "average" | "minimum" | "maximum" | "multiply";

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

export interface KhrColliderSpec {
    shape: KhrColliderGeometry;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    friction?: number;
    staticFriction?: number;
    dynamicFriction?: number;
    restitution?: number;
    frictionCombine?: KhrCombineMode;
    restitutionCombine?: KhrCombineMode;
    collisionGroups?: number;
}

/**
 * A `KHR_physics_rigid_bodies` trigger with `geometry`: a volume that reports overlaps and never pushes back.
 * It adds no mass or inertia. A compound trigger (`trigger.nodes`) is accepted on load; its member nodes
 * each carry their own `trigger.geometry` and appear here individually.
 */
export interface KhrTriggerSpec {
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

export interface KhrJointSpec {
    index: number;
    nodeName: string;
    connectedNodeName: string;
    kind: "revolute" | "prismatic" | "fixed";
    axis: [number, number, number];
    limits: [number, number] | null;
    limitStiffness?: number;
    limitDamping?: number;
    enableCollision: boolean;
    drive: KhrJointDriveSpec | null;
    drives: KhrJointDriveSpec[];
    anchor1: [number, number, number];
    anchor2: [number, number, number];
    role: string | null;
}

export interface KhrBreakawaySpec {
    latchImpulseNs?: number;
    breakImpulseNs: number;
}

export interface KhrBodySpec {
    nodeName: string;
    isKinematic: boolean;
    hasExplicitMotion?: boolean;
    hasExplicitCom?: boolean;
    hasExplicitInertia?: boolean;
    hasExplicitInertiaOrientation?: boolean;
    mass: number;
    centerOfMass: [number, number, number];
    inertiaDiagonal: [number, number, number];
    inertiaOrientation: [number, number, number, number];
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityFactor?: number;
    localPosition: [number, number, number];
    localQuaternion: [number, number, number, number];
    colliders: KhrColliderSpec[];
    joint: KhrJointSpec | null;
    breakaway?: KhrBreakawaySpec;
    object: THREE.Object3D;
    role: string | null;
}

export interface KhrSocketPose {
    name: string;
    position: [number, number, number];
    quaternion: [number, number, number, number];
    parentPartName: string | null;
}

export interface KhrAssetBundle {
    scene: THREE.Group;
    bodies: KhrBodySpec[];
    /** `KHR_physics_rigid_bodies` triggers. Absent on bundles built before trigger support; treat as empty. */
    triggers?: KhrTriggerSpec[];
    wheels: EcctrlWheelTag[];
    propellers: EcctrlPropellerTag[];
    sockets: Record<string, [number, number, number]>;
    socketPoses: Record<string, KhrSocketPose>;
    totalDynamicMass: number;
    centerOfMass: [number, number, number];
    tune?: Partial<KhrCarConfig>;
    droneTune?: Partial<KhrDroneConfig>;
    flightTune?: Partial<KhrFlightConfig>;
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
        shape?: KhrImplicitShape;
        meshNodeName?: string;
        convexHull?: boolean;
    };
    joint?: {
        connectedNodeName: string;
        kind: "revolute" | "prismatic" | "fixed";
        axis?: [number, number, number];
        limits?: [number, number] | null;
        limitStiffness?: number;
        limitDamping?: number;
        enableCollision?: boolean;
        drive?: KhrJointDriveSpec | null;
        drives?: KhrJointDriveSpec[];
    };
    wheel?: OmiVehicleWheelSpec;
    thruster?: OmiVehicleThrusterSpec;
    extras?: Record<string, unknown>;
    extensions?: Record<string, unknown>;
}

export interface JointRuntime {
    nodeName: string;
    role: string | null;
    kind: KhrJointSpec["kind"];
    object: THREE.Object3D;
    axis: THREE.Vector3;
    limits: [number, number] | null;
    drive: KhrJointDriveSpec | null;
    positionTarget: number | null;
    velocityTarget: number;
    rapierJoint: RAPIER.ImpulseJoint | null;
    parentBody: RAPIER.RigidBody | null;
    childBody: RAPIER.RigidBody | null;
    unlatched: boolean;
    detached: boolean;
    getCoordinate: () => number;
    applyTarget: (target: number) => void;
    applyImpactImpulse: (impulseNs: number) => "intact" | "unlatched" | "detached";
    /**
     * Snap a detached part back onto its parent: rest pose relative to the parent, the parent's
     * point velocity at that pose, the original collision groups and ecctrl ray flag, and a joint
     * rebuilt from the same authored data. `maxDistanceM` limits how far the part may be from its socket.
     */
    reattach: (options?: { maxDistanceM?: number }) => "reattached" | "not_detached" | "too_far" | "unavailable";
}

export type JointRegistry = Set<JointRuntime>;

export const COMBINE_MODES = new Set<KhrCombineMode>(["average", "minimum", "maximum", "multiply"]);
export const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);
export const isFiniteNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
export const isPosNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v > 0;
export const isNonNegNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v >= 0;

export function optFiniteNum(v: unknown, label: string, nonNeg = false): number | undefined {
    if (v === undefined)
        return undefined;
    if (!isFiniteNum(v) || (nonNeg && v < 0)) {
        throw new KhrValidationError(`Invalid ${label}: expected finite number${nonNeg ? " >= 0" : ""}`);
    }
    return v;
}

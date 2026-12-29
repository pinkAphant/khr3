export type Vec3Tuple = [number, number, number];
export type QuatTuple = [number, number, number, number];

export class KhrValidationError extends Error {
    constructor(message: string) {
        super(message);
        this.name = "KhrValidationError";
    }
}

export const PINNED_KHR_SPECS = {
    KHR_implicit_shapes: {
        status: "Legacy glTF 2.0 extension",
        schemaUrl: "https://github.com/eoineoineoin/glTF_Physics/tree/9dc61cb3474ff9a51f58d3592f79d5c9e572056a/extensions/2.0/Khronos/KHR_implicit_shapes",
    },
    KHR_physics_rigid_bodies: {
        status: "Review Draft",
        schemaUrl: "https://github.com/eoineoineoin/glTF_Physics/tree/9dc61cb3474ff9a51f58d3592f79d5c9e572056a/extensions/2.0/Khronos/KHR_physics_rigid_bodies",
    },
} as const;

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

export interface KhrCollisionFilter {
    collisionSystems?: string[];
    collideWithSystems?: string[];
    notCollideWithSystems?: string[];
}

export interface KhrColliderSpec {
    /** Adapter density, in kg/m^3. KHR has no collider density field. */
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

export type KhrExportNodeTarget =
    | { node: import("three").Object3D; nodeName?: string }
    | { node?: import("three").Object3D; nodeName: string };

export type KhrExportJointTarget =
    | { connectedNode: import("three").Object3D; connectedNodeName?: string }
    | { connectedNode?: import("three").Object3D; connectedNodeName: string };

export interface KhrExportNodeFields {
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
        meshNode?: import("three").Object3D;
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
    /** Exactly one of `shape` or `meshNode`/`meshNodeName` (with `convexHull`). */
    trigger?: {
        collisionSystems?: string[];
        collideWithSystems?: string[];
        notCollideWithSystems?: string[];
        shape?: KhrImplicitShape;
        meshNode?: import("three").Object3D;
        meshNodeName?: string;
        convexHull?: boolean;
    };
    joint?: KhrExportJointTarget & {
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

export type KhrExportNodeSpec = KhrExportNodeTarget & KhrExportNodeFields;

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

/** @internal */
export function readFiniteVec3(val: unknown, fieldLabel: string): Vec3Tuple {
    if (!Array.isArray(val) || val.length !== 3 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 3-tuple`);
    }
    return [val[0], val[1], val[2]];
}

/** @internal */
export function readUnitQuat(val: unknown, fieldLabel: string): QuatTuple {
    if (!Array.isArray(val) || val.length !== 4 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 4-tuple`);
    }
    const norm = Math.hypot(val[0], val[1], val[2], val[3]);
    if (!(norm > 1e-6))
        throw new KhrValidationError(`Invalid ${fieldLabel}: zero-norm quaternion`);
    return [val[0] / norm, val[1] / norm, val[2] / norm, val[3] / norm];
}

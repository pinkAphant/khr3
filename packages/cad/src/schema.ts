import type { KhrMotion } from "@khr3/core";
import type { CadParamUnit } from "./authoring.js";
import type { FaceDir, KhrCadColliderMaterial, Quat, ShellFace, Vec3 } from "./types.js";

/**
 * Pure JSON-serializable scalar expression:
 * - numeric literal (`0.6`)
 * - parameter reference or arithmetic formula (`"$width"`, `"(height - wall) * 0.5"`)
 * - formula object (`{ expr: "height - wall * 0.5" }`)
 * - affine/combinator parameter object (`{ param: "width", scale: 0.5 }`, `{ param: "height", Sub: "$wall" }`)
 */
export type KhrCadExpr =
  | number
  | string
  | { expr: string }
  | {
      param: string;
      scale?: number;
      offset?: number;
      Add?: KhrCadExpr;
      Sub?: KhrCadExpr;
      Mul?: KhrCadExpr;
      Div?: KhrCadExpr;
    };

export type KhrCadVec2Expr = [KhrCadExpr, KhrCadExpr];
export type KhrCadVec3Expr = [KhrCadExpr, KhrCadExpr, KhrCadExpr];

export interface KhrCadParam {
  id: string;
  label: string;
  unit: CadParamUnit;
  default: number;
  min: number;
  max: number;
  step?: number;
  handle?: {
    /** Coordinate frame of `position` and `tangent`: `"asset"` (default) or a body `id`. */
    frame?: "asset" | string;
    position: KhrCadVec3Expr;
    tangent: Vec3;
  };
}

export type SolidProfileExpr =
  | { kind: "annulus"; diameterM: KhrCadExpr; boreM: KhrCadExpr; segments: KhrCadExpr }
  | { kind: "arch"; diameterM: KhrCadExpr; boreM: KhrCadExpr; segments: KhrCadExpr }
  | {
      kind: "door";
      widthM: KhrCadExpr;
      heightM: KhrCadExpr;
      openingWidthM: KhrCadExpr;
      openingHeightM: KhrCadExpr;
    }
  | { kind: "polygon"; outline: readonly KhrCadVec2Expr[] }
  | { kind: "perforated"; outline: readonly KhrCadVec2Expr[]; holes: readonly (readonly KhrCadVec2Expr[])[] };

export interface KhrCadVisualStyle {
  color?: string | number;
  roughness?: number;
  metalness?: number;
  opacity?: number;
}

export type KhrCadSolid =
  | ({
      kind: "box";
      name?: string;
      size: KhrCadVec3Expr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      collider?: boolean;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "sphere";
      name?: string;
      radius: KhrCadExpr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      collider?: boolean;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "cylinder";
      name?: string;
      height: KhrCadExpr;
      radiusBottom: KhrCadExpr;
      radiusTop?: KhrCadExpr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      collider?: boolean;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "capsule";
      name?: string;
      height: KhrCadExpr;
      radiusBottom: KhrCadExpr;
      radiusTop?: KhrCadExpr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      collider?: boolean;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "hollowBox";
      name?: string;
      size: KhrCadVec3Expr;
      thickness: KhrCadExpr;
      open: FaceDir;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      density?: KhrCadExpr;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "profile";
      name?: string;
      depth: KhrCadExpr;
      profile: SolidProfileExpr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      density?: KhrCadExpr;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "panel";
      name?: string;
      surface: string;
      tag: string;
      thickness: KhrCadExpr;
      density?: KhrCadExpr;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle);

export type KhrCadJointAnchor =
  | {
      on: {
        body: string;
        part?: string;
        edge: [FaceDir, FaceDir];
      };
      towards?: FaceDir;
    }
  | {
      worldPivot: KhrCadVec3Expr;
      worldAxis: Vec3;
    };

export interface KhrCadBreakawaySpec {
  maxForceN?: KhrCadExpr;
  maxTorqueNm?: KhrCadExpr;
}

export interface KhrCadJointDriveDoc {
  mode?: "force" | "acceleration";
  positionTarget?: KhrCadExpr;
  positionTargetDeg?: KhrCadExpr;
  velocityTarget?: KhrCadExpr;
  stiffness?: KhrCadExpr;
  damping?: KhrCadExpr;
  maxForce?: KhrCadExpr;
}

export interface KhrCadJointSpec {
  parent: string;
  kind: "revolute" | "prismatic" | "fixed" | "spherical";
  /**
   * Joint pivot and axis specification. When omitted, defaults to the child body's center
   * (or world origin `[0, 0, 0]` if it has no bounds) with world axis `[1, 0, 0]` (`+X`).
   */
  anchor?: KhrCadJointAnchor;
  /** Angular bounds in degrees (for `revolute`). */
  rangeDeg?: [KhrCadExpr, KhrCadExpr] | null;
  /** Linear bounds in meters (for `prismatic`) or angular bounds in radians (for `revolute`). */
  range?: [KhrCadExpr, KhrCadExpr] | null;
  enableCollision?: boolean;
  /** Two-stage magnetic/mechanical latch torque (`N·m`) around closed target (`0 rad` by default). */
  latchTorqueNm?: KhrCadExpr;
  /** Two-stage linear detent force (`N`) around closed target (`0 m` by default). */
  latchForceN?: KhrCadExpr;
  latchStiffness?: KhrCadExpr;
  damping?: KhrCadExpr;
  drive?: KhrCadJointDriveDoc;
  breakaway?: KhrCadBreakawaySpec;
}

export interface KhrCadSocketSpec {
  id: string;
  at?: KhrCadVec3Expr;
  quat?: Quat;
  extras?: Record<string, unknown>;
}

export interface KhrCadTriggerSpec {
  id: string;
  shape:
    | { kind: "box"; size: KhrCadVec3Expr }
    | { kind: "sphere"; radius: KhrCadExpr }
    | { kind: "cylinder"; height: KhrCadExpr; radiusBottom: KhrCadExpr; radiusTop?: KhrCadExpr }
    | { kind: "capsule"; height: KhrCadExpr; radiusBottom: KhrCadExpr; radiusTop?: KhrCadExpr };
  at?: KhrCadVec3Expr;
  quat?: Quat;
  collisionSystems?: string[];
  collideWithSystems?: string[];
  notCollideWithSystems?: string[];
  extras?: Record<string, unknown>;
}

export interface KhrCadBodySpec extends KhrCadVisualStyle {
  id: string;
  at?: KhrCadVec3Expr;
  quat?: Quat;
  motion?: "fixed" | "dynamic" | "kinematic" | KhrMotion;
  density?: KhrCadExpr;
  colliderMaterial?: KhrCadColliderMaterial;
  solids: readonly KhrCadSolid[];
  sockets?: readonly KhrCadSocketSpec[];
  triggers?: readonly KhrCadTriggerSpec[];
  joint?: KhrCadJointSpec;
  extras?: Record<string, unknown>;
}

export interface KhrCadSurfaceSpec {
  positions: readonly KhrCadVec3Expr[];
  triangles: readonly ShellFace[];
  faceTags: readonly string[];
  minCos?: number;
}

export interface KhrCadDocument {
  name: string;
  params?: readonly KhrCadParam[];
  surfaces?: Readonly<Record<string, KhrCadSurfaceSpec>>;
  bodies: readonly KhrCadBodySpec[];
  sockets?: readonly KhrCadSocketSpec[];
  triggers?: readonly KhrCadTriggerSpec[];
  extras?: Record<string, unknown>;
}

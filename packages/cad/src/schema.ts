import type { CadLengthUnit, CadParamUnit } from "./authoring.js";
import type { SolidMeshColliderMode } from "./revolveSolid.js";
import type { SweepFrameMode } from "./sweepSolid.js";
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
  | { expr: string; unit?: CadParamUnit }
  | { value: number; unit: CadParamUnit }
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
  /** Derived default. Explicit overrides detach this dependency for one evaluation. */
  expression?: KhrCadExpr;
  /** Preferred display unit, independent of the parameter's numeric domain. */
  displayUnit?: CadParamUnit;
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
  | {
      kind: "perforated";
      outline: readonly KhrCadVec2Expr[];
      holes: readonly (readonly KhrCadVec2Expr[])[];
    }
  | {
      kind: "gear";
      teeth: KhrCadExpr;
      moduleM: KhrCadExpr;
      boreM?: KhrCadExpr;
      pressureAngleDeg?: KhrCadExpr;
    };

export interface KhrCadVisualStyle {
  color?: string | number;
  roughness?: number;
  metalness?: number;
  opacity?: number;
}

export interface KhrCadDeformExpr {
  twistDeg?: KhrCadExpr;
  twistAxis?: "x" | "y" | "z";
  displace?: {
    amount: KhrCadExpr;
    frequency?: KhrCadExpr;
    octaves?: KhrCadExpr;
    seed?: KhrCadExpr;
  };
}

export type KhrCadSolid =
  | ({
      kind: "box";
      borderRadius?: KhrCadExpr;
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
      segments?: number;
      capSegments?: number;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      collider?: boolean;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "cylinder";
      borderRadius?: KhrCadExpr;
      name?: string;
      height: KhrCadExpr;
      radiusBottom: KhrCadExpr;
      radiusTop?: KhrCadExpr;
      segments?: number;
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
      segments?: number;
      capSegments?: number;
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
      deform?: KhrCadDeformExpr;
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
    } & KhrCadVisualStyle)
  | ({
      kind: "loft";
      name?: string;
      /** Ordered, equally sampled closed sections. Omit repeated closing points. */
      rings: readonly (readonly KhrCadVec3Expr[])[];
      at?: KhrCadVec3Expr;
      quat?: Quat;
      density?: KhrCadExpr;
      deform?: KhrCadDeformExpr;
      colliderMode?: "convexHull" | "trimesh";
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "revolve";
      name?: string;
      /** 2D `[radius, y]` profile points (`radius >= 0`). Close loop (`first === last`) for rings/tori. */
      profile: readonly KhrCadVec2Expr[];
      segments?: KhrCadExpr;
      angleDeg?: KhrCadExpr;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      density?: KhrCadExpr;
      deform?: KhrCadDeformExpr;
      colliderMode?: SolidMeshColliderMode;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | ({
      kind: "sweep";
      name?: string;
      section: KhrCadSweepSectionExpr;
      path: KhrCadSweepPathExpr;
      frame?: SweepFrameMode;
      twistDeg?: KhrCadExpr;
      closed?: boolean;
      at?: KhrCadVec3Expr;
      quat?: Quat;
      density?: KhrCadExpr;
      deform?: KhrCadDeformExpr;
      colliderMode?: SolidMeshColliderMode;
      colliderMaterial?: KhrCadColliderMaterial;
    } & KhrCadVisualStyle)
  | {
      kind: "repeat";
      name?: string;
      mode: "linear" | "radial" | "phyllotaxis";
      count: KhrCadExpr;
      solid: KhrCadSolid;
      /** Offset per step (`linear`). */
      step?: KhrCadVec3Expr;
      /** Starting offset (`linear`). */
      start?: KhrCadVec3Expr;
      /** Euler rotation step in degrees (`linear`). */
      rotateStepDeg?: KhrCadVec3Expr;
      /** Orbit radius (`radial`) or outer disk radius (`phyllotaxis`). */
      radius?: KhrCadExpr;
      /** Axis for `radial` orbit or `phyllotaxis` normal (default `"y"`). */
      axis?: "x" | "y" | "z";
      /** Center offset (`radial` / `phyllotaxis`). */
      at?: KhrCadVec3Expr;
      /** Start angle in degrees (`radial`, default `0`). */
      startAngleDeg?: KhrCadExpr;
      /** Total angular span in degrees (`radial`, default `360`). */
      sweepAngleDeg?: KhrCadExpr;
      /** Rotate each instance to face outward around the orbit (`radial`, default `true`). */
      alignToAngle?: boolean;
      /** Divergence angle in degrees (`phyllotaxis`, default `137.508` golden angle). */
      angleDeg?: KhrCadExpr;
    }
  | {
      kind: "mirror";
      name?: string;
      axis: "x" | "y" | "z";
      /** Keep the unmirrored source solid alongside its reflection (default `true`). */
      keepOriginal?: boolean;
      solid: KhrCadSolid;
    };

export type KhrCadSweepSectionExpr =
  | { kind: "circle"; radius: KhrCadExpr; segments?: KhrCadExpr }
  | { kind: "rect"; width: KhrCadExpr; height: KhrCadExpr; cornerRadius?: KhrCadExpr; cornerSegments?: KhrCadExpr }
  | { kind: "superellipse"; width: KhrCadExpr; height: KhrCadExpr; exponent?: KhrCadExpr; segments?: KhrCadExpr }
  | { kind: "polygon"; points: readonly KhrCadVec2Expr[] };

export type KhrCadSweepPathExpr =
  | { kind: "points"; points: readonly KhrCadVec3Expr[]; closed?: boolean }
  | { kind: "spline"; controlPoints: readonly KhrCadVec3Expr[]; segments?: KhrCadExpr; closed?: boolean }
  | { kind: "circle"; radius: KhrCadExpr; segments?: KhrCadExpr; axis?: "x" | "y" | "z" }
  | { kind: "torusKnot"; p?: KhrCadExpr; q?: KhrCadExpr; majorRadius: KhrCadExpr; minorRadius: KhrCadExpr; segments?: KhrCadExpr };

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
    | { kind: "box"; borderRadius?: KhrCadExpr; size: KhrCadVec3Expr }
    | { kind: "sphere"; radius: KhrCadExpr }
    | { kind: "cylinder"; borderRadius?: KhrCadExpr; height: KhrCadExpr; radiusBottom: KhrCadExpr; radiusTop?: KhrCadExpr }
    | { kind: "capsule"; height: KhrCadExpr; radiusBottom: KhrCadExpr; radiusTop?: KhrCadExpr };
  at?: KhrCadVec3Expr;
  quat?: Quat;
  collisionSystems?: string[];
  collideWithSystems?: string[];
  notCollideWithSystems?: string[];
  extras?: Record<string, unknown>;
}

export interface KhrCadMotion {
  isKinematic?: boolean;
  mass?: KhrCadExpr;
  centerOfMass?: KhrCadVec3Expr;
  inertiaDiagonal?: KhrCadVec3Expr;
  inertiaOrientation?: Quat;
  linearVelocity?: KhrCadVec3Expr;
  angularVelocity?: KhrCadVec3Expr;
  gravityFactor?: KhrCadExpr;
}

export interface KhrCadBodySpec extends KhrCadVisualStyle {
  id: string;
  at?: KhrCadVec3Expr;
  quat?: Quat;
  motion?: "fixed" | "dynamic" | "kinematic" | KhrCadMotion;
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
  /** Length of bare literals. Explicit parameter units always take precedence. */
  units?: CadLengthUnit;
  name: string;
  params?: readonly KhrCadParam[];
  surfaces?: Readonly<Record<string, KhrCadSurfaceSpec>>;
  bodies: readonly KhrCadBodySpec[];
  sockets?: readonly KhrCadSocketSpec[];
  triggers?: readonly KhrCadTriggerSpec[];
  extras?: Record<string, unknown>;
}

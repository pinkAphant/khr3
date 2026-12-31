"""AUTO-GENERATED from TypeScript schemas in @khr3/core and @khr3/cad.

Do not edit by hand — regenerate with `npm run codegen`.
"""

from __future__ import annotations

import sys
from typing import Any, Literal, TypeAlias, TypedDict

if sys.version_info >= (3, 11):
    from typing import NotRequired
else:
    NotRequired = Any  # type: ignore[assignment,misc]

SCHEMA_VERSION: str = "0.38.0"

COMBINE_MODES: tuple[str, ...] = ("average", "minimum", "maximum", "multiply")
SHAPE_TYPES: tuple[str, ...] = ("box", "sphere", "capsule", "cylinder", "plane")
FACE_DIRS: tuple[str, ...] = ("+x", "-x", "+y", "-y", "+z", "-z")
PROFILE_KINDS: tuple[str, ...] = ("annulus", "arch", "door", "polygon", "perforated", "gear")
SOLID_KINDS: tuple[str, ...] = ("box", "sphere", "cylinder", "capsule", "hollowBox", "profile", "panel", "loft", "revolve", "sweep", "repeat", "mirror")
SWEEP_SECTION_KINDS: tuple[str, ...] = ("circle", "rect", "superellipse", "polygon")
SWEEP_PATH_KINDS: tuple[str, ...] = ("points", "spline", "circle", "torusKnot")
JOINT_KINDS: tuple[str, ...] = ("revolute", "prismatic", "fixed", "spherical")

Vec3Tuple: TypeAlias = list[float]
QuatTuple: TypeAlias = list[float]
KhrCombineMode: TypeAlias = Literal["average", "minimum", "maximum", "multiply"]
KhrSchemaShape: TypeAlias = dict[str, Any]
Vec2: TypeAlias = list[float]
Vec3: TypeAlias = Vec3Tuple
Quat: TypeAlias = QuatTuple
ShellFace: TypeAlias = list[float]
FaceDir: TypeAlias = Literal["+x", "-x", "+y", "-y", "+z", "-z"]
CadLengthUnit: TypeAlias = Literal["m", "mm", "cm", "in", "ft"]
CadParamUnit: TypeAlias = Literal["m", "mm", "cm", "in", "ft", "kg", "g", "lb", "s", "ms", "rad", "deg", "kg/m3", "kg/m³", "g/cm3", "kg*m2", "kg*mm2", "m/s", "mm/s", "rad/s", "deg/s", "N", "Nm", "Ns", "hp", "W", "N/m", "Ns/m", "Nm/rad", "Nms/rad", "Hz", "1/m", "ratio", "count"]
SolidMeshColliderMode: TypeAlias = Literal["convexHull", "segments", "trimesh"]
SweepFrameMode: TypeAlias = Literal["rmf", "frenet"]
KhrCadExpr: TypeAlias = float | str | dict[str, Any]
KhrCadVec2Expr: TypeAlias = list[KhrCadExpr]
KhrCadVec3Expr: TypeAlias = list[KhrCadExpr]
SolidProfileExpr: TypeAlias = dict[str, Any]
KhrCadSolid: TypeAlias = dict[str, Any]
KhrCadSweepSectionExpr: TypeAlias = dict[str, Any]
KhrCadSweepPathExpr: TypeAlias = dict[str, Any]
KhrCadJointAnchor: TypeAlias = dict[str, Any]

class KhrPhysicsMaterial(TypedDict):
    staticFriction: NotRequired[float]
    dynamicFriction: NotRequired[float]
    restitution: NotRequired[float]
    frictionCombine: NotRequired[KhrCombineMode]
    restitutionCombine: NotRequired[KhrCombineMode]

class KhrSchemaCollisionFilter(TypedDict):
    collisionSystems: NotRequired[list[str]]
    notCollideWithSystems: NotRequired[list[str]]
    collideWithSystems: NotRequired[list[str]]

class KhrMotion(TypedDict):
    isKinematic: NotRequired[bool]
    mass: NotRequired[float]
    centerOfMass: NotRequired[Vec3Tuple]
    inertiaDiagonal: NotRequired[Vec3Tuple]
    inertiaOrientation: NotRequired[QuatTuple]
    linearVelocity: NotRequired[Vec3Tuple]
    angularVelocity: NotRequired[Vec3Tuple]
    gravityFactor: NotRequired[float]

class KhrColliderDesc(TypedDict):
    geometry: KhrGeometryDesc
    physicsMaterial: NotRequired[float]
    collisionFilter: NotRequired[float]

class KhrJointLimit(TypedDict):
    linearAxes: NotRequired[list[float]]
    angularAxes: NotRequired[list[float]]
    min: NotRequired[float]
    max: NotRequired[float]
    stiffness: NotRequired[float]
    damping: NotRequired[float]

class KhrJointDrive(TypedDict):
    type: Literal["linear", "angular"]
    axis: float
    mode: Literal["force", "acceleration"]
    positionTarget: NotRequired[float]
    velocityTarget: NotRequired[float]
    stiffness: NotRequired[float]
    damping: NotRequired[float]
    maxForce: NotRequired[float]

class KhrJointDesc(TypedDict):
    limits: NotRequired[list[KhrJointLimit]]
    drives: NotRequired[list[KhrJointDrive]]

class KhrNodeJoint(TypedDict):
    connectedNode: float
    joint: float
    enableCollision: NotRequired[bool]

class KhrNodePhysicsExt(TypedDict):
    motion: NotRequired[KhrMotion]
    collider: NotRequired[KhrColliderDesc]
    trigger: NotRequired[Any]
    joint: NotRequired[KhrNodeJoint]

class KhrRootPhysicsExt(TypedDict):
    physicsMaterials: NotRequired[list[KhrPhysicsMaterial]]
    collisionFilters: NotRequired[list[KhrSchemaCollisionFilter]]
    physicsJoints: NotRequired[list[KhrJointDesc]]

class KhrRootShapesExt(TypedDict):
    shapes: NotRequired[list[KhrSchemaShape]]

class KhrCadColliderMaterial(TypedDict):
    friction: NotRequired[float]
    staticFriction: NotRequired[float]
    dynamicFriction: NotRequired[float]
    restitution: NotRequired[float]
    frictionCombine: NotRequired[KhrCombineMode]
    restitutionCombine: NotRequired[KhrCombineMode]
    collisionSystems: NotRequired[list[str]]
    collideWithSystems: NotRequired[list[str]]
    notCollideWithSystems: NotRequired[list[str]]

class KhrCadParam(TypedDict):
    expression: NotRequired[KhrCadExpr]
    displayUnit: NotRequired[CadParamUnit]
    id: str
    label: str
    unit: CadParamUnit
    default: float
    min: float
    max: float
    step: NotRequired[float]
    handle: NotRequired[dict[str, Any]]

class KhrCadVisualStyle(TypedDict):
    color: NotRequired[str | float]
    roughness: NotRequired[float]
    metalness: NotRequired[float]
    opacity: NotRequired[float]

class KhrCadDeformExpr(TypedDict):
    twistDeg: NotRequired[KhrCadExpr]
    twistAxis: NotRequired[Literal["x", "y", "z"]]
    displace: NotRequired[dict[str, Any]]

class KhrCadBreakawaySpec(TypedDict):
    maxForceN: NotRequired[KhrCadExpr]
    maxTorqueNm: NotRequired[KhrCadExpr]

class KhrCadJointDriveDoc(TypedDict):
    mode: NotRequired[Literal["force", "acceleration"]]
    positionTarget: NotRequired[KhrCadExpr]
    positionTargetDeg: NotRequired[KhrCadExpr]
    velocityTarget: NotRequired[KhrCadExpr]
    stiffness: NotRequired[KhrCadExpr]
    damping: NotRequired[KhrCadExpr]
    maxForce: NotRequired[KhrCadExpr]

class KhrCadJointSpec(TypedDict):
    parent: str
    kind: Literal["revolute", "prismatic", "fixed", "spherical"]
    anchor: NotRequired[KhrCadJointAnchor]
    rangeDeg: NotRequired[list[KhrCadExpr] | None]
    range: NotRequired[list[KhrCadExpr] | None]
    enableCollision: NotRequired[bool]
    latchTorqueNm: NotRequired[KhrCadExpr]
    latchForceN: NotRequired[KhrCadExpr]
    latchStiffness: NotRequired[KhrCadExpr]
    damping: NotRequired[KhrCadExpr]
    drive: NotRequired[KhrCadJointDriveDoc]
    breakaway: NotRequired[KhrCadBreakawaySpec]

class KhrCadSocketSpec(TypedDict):
    id: str
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    extras: NotRequired[dict[str, Any]]

class KhrCadTriggerSpec(TypedDict):
    id: str
    shape: dict[str, Any]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    collisionSystems: NotRequired[list[str]]
    collideWithSystems: NotRequired[list[str]]
    notCollideWithSystems: NotRequired[list[str]]
    extras: NotRequired[dict[str, Any]]

class KhrCadMotion(TypedDict):
    isKinematic: NotRequired[bool]
    mass: NotRequired[KhrCadExpr]
    centerOfMass: NotRequired[KhrCadVec3Expr]
    inertiaDiagonal: NotRequired[KhrCadVec3Expr]
    inertiaOrientation: NotRequired[Quat]
    linearVelocity: NotRequired[KhrCadVec3Expr]
    angularVelocity: NotRequired[KhrCadVec3Expr]
    gravityFactor: NotRequired[KhrCadExpr]

class KhrCadBodySpec(KhrCadVisualStyle):
    id: str
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    motion: NotRequired[Literal["fixed"] | Literal["dynamic"] | Literal["kinematic"] | KhrCadMotion]
    density: NotRequired[KhrCadExpr]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]
    solids: list[KhrCadSolid]
    sockets: NotRequired[list[KhrCadSocketSpec]]
    triggers: NotRequired[list[KhrCadTriggerSpec]]
    joint: NotRequired[KhrCadJointSpec]
    extras: NotRequired[dict[str, Any]]

class KhrCadSurfaceSpec(TypedDict):
    positions: list[KhrCadVec3Expr]
    triangles: list[ShellFace]
    faceTags: list[str]
    minCos: NotRequired[float]

class KhrCadDocument(TypedDict):
    units: NotRequired[CadLengthUnit]
    name: str
    params: NotRequired[list[KhrCadParam]]
    surfaces: NotRequired[dict[str, KhrCadSurfaceSpec]]
    bodies: list[KhrCadBodySpec]
    sockets: NotRequired[list[KhrCadSocketSpec]]
    triggers: NotRequired[list[KhrCadTriggerSpec]]
    extras: NotRequired[dict[str, Any]]

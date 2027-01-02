"""AUTO-GENERATED from TypeScript schemas in @khr3/core and @khr3/cad.

Do not edit by hand — regenerate with `npm run codegen`.
"""

from typing import Any, Literal, NotRequired, TypeAlias, TypedDict

SCHEMA_VERSION: str = "0.46.0"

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

class KhrGeometryDesc(TypedDict):
    convexHull: NotRequired[bool]
    shape: NotRequired[int]
    mesh: NotRequired[int]
    node: NotRequired[int]

class KhrColliderDesc(TypedDict):
    geometry: KhrGeometryDesc
    physicsMaterial: NotRequired[int]
    collisionFilter: NotRequired[int]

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
    extras: NotRequired[dict[str, Any]]

class KhrNodeJoint(TypedDict):
    connectedNode: int
    joint: int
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
    shapes: NotRequired["list[KhrSchemaShape]"]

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

class KhrCadTextureSpec(TypedDict):
    data: NotRequired[list[float]]
    base64: NotRequired[str]
    width: float
    height: float
    channels: NotRequired[Literal[1, 2, 3, 4]]
    wrapS: NotRequired[Literal["repeat", "clamp", "mirror"]]
    wrapT: NotRequired[Literal["repeat", "clamp", "mirror"]]
    filter: NotRequired[Literal["linear", "nearest"]]
    repeat: NotRequired[Vec2]
    offset: NotRequired[Vec2]
    rotation: NotRequired[float]
    texCoord: NotRequired[float]

class KhrCadVisualStyle(TypedDict):
    materialName: NotRequired[str]
    color: NotRequired[str | float]
    roughness: NotRequired[float]
    metalness: NotRequired[float]
    opacity: NotRequired[float]
    emissive: NotRequired[str | float]
    emissiveIntensity: NotRequired[float]
    alphaMode: NotRequired[Literal["opaque", "mask", "blend"]]
    alphaCutoff: NotRequired[float]
    doubleSided: NotRequired[bool]
    normalScale: NotRequired[float]
    occlusionStrength: NotRequired[float]
    baseColorTexture: NotRequired[KhrCadTextureSpec]
    metallicRoughnessTexture: NotRequired[KhrCadTextureSpec]
    normalTexture: NotRequired[KhrCadTextureSpec]
    emissiveTexture: NotRequired[KhrCadTextureSpec]
    occlusionTexture: NotRequired[KhrCadTextureSpec]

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
    motion: NotRequired[Literal["fixed", "dynamic", "kinematic"] | KhrCadMotion]
    density: NotRequired[KhrCadExpr]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]
    solids: "list[KhrCadSolid]"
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

class KhrSchemaShapeBox(TypedDict):
    type: Literal["box"]
    box: NotRequired[dict[str, Any]]
    extras: NotRequired[Any]

class KhrSchemaShapeSphere(TypedDict):
    type: Literal["sphere"]
    sphere: NotRequired[dict[str, Any]]
    extras: NotRequired[Any]

class KhrSchemaShapeCapsule(TypedDict):
    type: Literal["capsule"]
    capsule: NotRequired[Any]
    extras: NotRequired[Any]

class KhrSchemaShapeCylinder(TypedDict):
    type: Literal["cylinder"]
    cylinder: NotRequired[Any]
    extras: NotRequired[Any]

class KhrSchemaShapePlane(TypedDict):
    type: Literal["plane"]
    plane: NotRequired[dict[str, Any]]
    extras: NotRequired[Any]

class SolidProfileExprAnnulus(TypedDict):
    kind: Literal["annulus"]
    diameterM: KhrCadExpr
    boreM: KhrCadExpr
    segments: KhrCadExpr

class SolidProfileExprArch(TypedDict):
    kind: Literal["arch"]
    diameterM: KhrCadExpr
    boreM: KhrCadExpr
    segments: KhrCadExpr

class SolidProfileExprDoor(TypedDict):
    kind: Literal["door"]
    widthM: KhrCadExpr
    heightM: KhrCadExpr
    openingWidthM: KhrCadExpr
    openingHeightM: KhrCadExpr

class SolidProfileExprPolygon(TypedDict):
    kind: Literal["polygon"]
    outline: list[KhrCadVec2Expr]

class SolidProfileExprPerforated(TypedDict):
    kind: Literal["perforated"]
    outline: list[KhrCadVec2Expr]
    holes: list[list[KhrCadVec2Expr]]

class SolidProfileExprGear(TypedDict):
    kind: Literal["gear"]
    teeth: KhrCadExpr
    moduleM: KhrCadExpr
    boreM: NotRequired[KhrCadExpr]
    pressureAngleDeg: NotRequired[KhrCadExpr]

class KhrCadSolidBox(KhrCadVisualStyle):
    kind: Literal["box"]
    borderRadius: NotRequired[KhrCadExpr]
    name: NotRequired[str]
    size: KhrCadVec3Expr
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidSphere(KhrCadVisualStyle):
    kind: Literal["sphere"]
    name: NotRequired[str]
    radius: KhrCadExpr
    segments: NotRequired[float]
    capSegments: NotRequired[float]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidCylinder(KhrCadVisualStyle):
    kind: Literal["cylinder"]
    borderRadius: NotRequired[KhrCadExpr]
    name: NotRequired[str]
    height: KhrCadExpr
    radiusBottom: KhrCadExpr
    radiusTop: NotRequired[KhrCadExpr]
    segments: NotRequired[float]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidCapsule(KhrCadVisualStyle):
    kind: Literal["capsule"]
    name: NotRequired[str]
    height: KhrCadExpr
    radiusBottom: KhrCadExpr
    radiusTop: NotRequired[KhrCadExpr]
    segments: NotRequired[float]
    capSegments: NotRequired[float]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidHollowBox(KhrCadVisualStyle):
    kind: Literal["hollowBox"]
    name: NotRequired[str]
    size: KhrCadVec3Expr
    thickness: KhrCadExpr
    open: FaceDir
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    density: NotRequired[KhrCadExpr]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidProfile(KhrCadVisualStyle):
    kind: Literal["profile"]
    name: NotRequired[str]
    depth: KhrCadExpr
    profile: "SolidProfileExpr"
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    density: NotRequired[KhrCadExpr]
    deform: NotRequired[KhrCadDeformExpr]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidPanel(KhrCadVisualStyle):
    kind: Literal["panel"]
    name: NotRequired[str]
    surface: str
    tag: str
    thickness: KhrCadExpr
    density: NotRequired[KhrCadExpr]
    collider: NotRequired[bool]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidLoft(KhrCadVisualStyle):
    kind: Literal["loft"]
    name: NotRequired[str]
    rings: list[list[KhrCadVec3Expr]]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    density: NotRequired[KhrCadExpr]
    deform: NotRequired[KhrCadDeformExpr]
    collider: NotRequired[bool]
    colliderMode: NotRequired[Literal["convexHull", "trimesh"]]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidRevolve(KhrCadVisualStyle):
    kind: Literal["revolve"]
    name: NotRequired[str]
    profile: list[KhrCadVec2Expr]
    segments: NotRequired[KhrCadExpr]
    angleDeg: NotRequired[KhrCadExpr]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    density: NotRequired[KhrCadExpr]
    deform: NotRequired[KhrCadDeformExpr]
    collider: NotRequired[bool]
    colliderMode: NotRequired[SolidMeshColliderMode]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidSweep(KhrCadVisualStyle):
    kind: Literal["sweep"]
    name: NotRequired[str]
    section: "KhrCadSweepSectionExpr"
    path: "KhrCadSweepPathExpr"
    frame: NotRequired[SweepFrameMode]
    twistDeg: NotRequired[KhrCadExpr]
    closed: NotRequired[bool]
    at: NotRequired[KhrCadVec3Expr]
    quat: NotRequired[Quat]
    density: NotRequired[KhrCadExpr]
    deform: NotRequired[KhrCadDeformExpr]
    collider: NotRequired[bool]
    colliderMode: NotRequired[SolidMeshColliderMode]
    colliderMaterial: NotRequired[KhrCadColliderMaterial]

class KhrCadSolidRepeat(TypedDict):
    kind: Literal["repeat"]
    name: NotRequired[str]
    mode: Literal["linear", "radial", "phyllotaxis"]
    count: KhrCadExpr
    solid: "KhrCadSolid"
    step: NotRequired[KhrCadVec3Expr]
    start: NotRequired[KhrCadVec3Expr]
    rotateStepDeg: NotRequired[KhrCadVec3Expr]
    radius: NotRequired[KhrCadExpr]
    axis: NotRequired[Literal["x", "y", "z"]]
    at: NotRequired[KhrCadVec3Expr]
    startAngleDeg: NotRequired[KhrCadExpr]
    sweepAngleDeg: NotRequired[KhrCadExpr]
    alignToAngle: NotRequired[bool]
    angleDeg: NotRequired[KhrCadExpr]

class KhrCadSolidMirror(TypedDict):
    kind: Literal["mirror"]
    name: NotRequired[str]
    axis: Literal["x", "y", "z"]
    keepOriginal: NotRequired[bool]
    solid: "KhrCadSolid"

class KhrCadSweepSectionExprCircle(TypedDict):
    kind: Literal["circle"]
    radius: KhrCadExpr
    segments: NotRequired[KhrCadExpr]

class KhrCadSweepSectionExprRect(TypedDict):
    kind: Literal["rect"]
    width: KhrCadExpr
    height: KhrCadExpr
    cornerRadius: NotRequired[KhrCadExpr]
    cornerSegments: NotRequired[KhrCadExpr]

class KhrCadSweepSectionExprSuperellipse(TypedDict):
    kind: Literal["superellipse"]
    width: KhrCadExpr
    height: KhrCadExpr
    exponent: NotRequired[KhrCadExpr]
    segments: NotRequired[KhrCadExpr]

class KhrCadSweepSectionExprPolygon(TypedDict):
    kind: Literal["polygon"]
    points: list[KhrCadVec2Expr]

class KhrCadSweepPathExprPoints(TypedDict):
    kind: Literal["points"]
    points: list[KhrCadVec3Expr]
    closed: NotRequired[bool]

class KhrCadSweepPathExprSpline(TypedDict):
    kind: Literal["spline"]
    controlPoints: list[KhrCadVec3Expr]
    segments: NotRequired[KhrCadExpr]
    closed: NotRequired[bool]

class KhrCadSweepPathExprCircle(TypedDict):
    kind: Literal["circle"]
    radius: KhrCadExpr
    segments: NotRequired[KhrCadExpr]
    axis: NotRequired[Literal["x", "y", "z"]]

class KhrCadSweepPathExprTorusKnot(TypedDict):
    kind: Literal["torusKnot"]
    p: NotRequired[KhrCadExpr]
    q: NotRequired[KhrCadExpr]
    majorRadius: KhrCadExpr
    minorRadius: KhrCadExpr
    segments: NotRequired[KhrCadExpr]

KhrSchemaShape: TypeAlias = KhrSchemaShapeBox | KhrSchemaShapeSphere | KhrSchemaShapeCapsule | KhrSchemaShapeCylinder | KhrSchemaShapePlane
SolidProfileExpr: TypeAlias = SolidProfileExprAnnulus | SolidProfileExprArch | SolidProfileExprDoor | SolidProfileExprPolygon | SolidProfileExprPerforated | SolidProfileExprGear
KhrCadSolid: TypeAlias = KhrCadSolidBox | KhrCadSolidSphere | KhrCadSolidCylinder | KhrCadSolidCapsule | KhrCadSolidHollowBox | KhrCadSolidProfile | KhrCadSolidPanel | KhrCadSolidLoft | KhrCadSolidRevolve | KhrCadSolidSweep | KhrCadSolidRepeat | KhrCadSolidMirror
KhrCadSweepSectionExpr: TypeAlias = KhrCadSweepSectionExprCircle | KhrCadSweepSectionExprRect | KhrCadSweepSectionExprSuperellipse | KhrCadSweepSectionExprPolygon
KhrCadSweepPathExpr: TypeAlias = KhrCadSweepPathExprPoints | KhrCadSweepPathExprSpline | KhrCadSweepPathExprCircle | KhrCadSweepPathExprTorusKnot

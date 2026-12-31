import {
    KhrValidationError,
    type KhrCollisionFilter,
    type KhrCombineMode,
    type KhrImplicitShape,
    type KhrJointDriveSpec,
    type KhrNodePhysicsExt,
    type KhrRootPhysicsExt,
    type KhrRootShapesExt,
    type QuatTuple,
    type Vec3Tuple,
} from "./schema.js";

export interface DecodedMotion {
    isKinematic: boolean;
    hasExplicitMotion?: boolean;
    mass?: number;
    centerOfMass?: [number, number, number];
    inertiaDiagonal?: [number, number, number];
    inertiaOrientation?: [number, number, number, number];
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityFactor?: number;
}

/** ASCII "glTF" little-endian fourCC. */
export const GLB_MAGIC = 0x46546c67;
/** ASCII "JSON" little-endian fourCC. */
export const GLB_JSON_CHUNK = 0x4e4f534a;
/** ASCII "BIN\0" little-endian fourCC. */
export const GLB_BIN_CHUNK = 0x004e4942;

export const SCALE_UNIFORM_TOL = 1e-6;
export const COMBINE_MODES = new Set<KhrCombineMode>(["average", "minimum", "maximum", "multiply"]);

export const isObj = (v: unknown): v is Record<string, unknown> =>
    typeof v === "object" && v !== null && !Array.isArray(v);
export const isFiniteNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
export const isPosNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v > 0;
export const isNonNegNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v >= 0;

export function optFiniteNum(v: unknown, label: string, nonNeg = false): number | undefined {
    if (v === undefined) return undefined;
    if (!isFiniteNum(v) || (nonNeg && v < 0)) {
        throw new KhrValidationError(`Invalid ${label}: expected finite number${nonNeg ? " >= 0" : ""}`);
    }
    return v;
}

export interface RawGltfJson {
    asset?: {
        version?: string;
        minVersion?: string;
        [k: string]: unknown;
    };
    scene?: number;
    scenes?: Array<{
        nodes?: number[];
        extras?: Record<string, unknown>;
    }>;
    buffers?: Array<{
        uri?: string;
        byteLength?: number;
        [k: string]: unknown;
    }>;
    bufferViews?: Array<{
        buffer?: number;
        byteOffset?: number;
        byteLength?: number;
        [k: string]: unknown;
    }>;
    images?: Array<{
        bufferView?: number;
        mimeType?: string;
        uri?: string;
        [k: string]: unknown;
    }>;
    meshes?: Array<Record<string, unknown>>;
    extras?: Record<string, unknown>;
    extensionsUsed?: string[];
    extensionsRequired?: string[];
    extensions?: {
        KHR_implicit_shapes?: KhrRootShapesExt;
        KHR_physics_rigid_bodies?: KhrRootPhysicsExt;
        KHR_lights_punctual?: {
            lights?: Array<Record<string, unknown>>;
            [k: string]: unknown;
        };
        [ext: string]: unknown;
    };
    nodes?: Array<{
        name?: string;
        mesh?: number;
        children?: number[];
        extras?: Record<string, unknown>;
        extensions?: {
            KHR_physics_rigid_bodies?: KhrNodePhysicsExt;
            KHR_lights_punctual?: Record<string, unknown>;
            [ext: string]: unknown;
        };
    }>;
}

export interface MutableGltfJson {
    scene?: number;
    scenes?: Array<{
        nodes?: number[];
        extras?: Record<string, unknown>;
    }>;
    extras?: Record<string, unknown>;
    extensionsUsed?: string[];
    extensionsRequired?: string[];
    extensions?: Record<string, unknown>;
    nodes?: Array<{
        name?: string;
        mesh?: number;
        children?: number[];
        translation?: number[];
        rotation?: number[];
        extras?: Record<string, unknown>;
        extensions?: Record<string, unknown>;
    }>;
}

export function readFiniteVec3(val: unknown, fieldLabel: string): Vec3Tuple {
    if (!Array.isArray(val) || val.length !== 3 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 3-tuple`);
    }
    return [val[0], val[1], val[2]];
}

export function readUnitQuat(val: unknown, fieldLabel: string): QuatTuple {
    if (!Array.isArray(val) || val.length !== 4 || !val.every((n) => typeof n === "number" && Number.isFinite(n))) {
        throw new KhrValidationError(`Invalid ${fieldLabel}: expected finite 4-tuple`);
    }
    const norm = Math.hypot(val[0], val[1], val[2], val[3]);
    if (!(norm > 1e-6)) throw new KhrValidationError(`Invalid ${fieldLabel}: zero-norm quaternion`);
    return [val[0] / norm, val[1] / norm, val[2] / norm, val[3] / norm];
}

export interface KhrGlbValidationResult {
    valid: boolean;
    issues: string[];
    gltf: RawGltfJson;
}

export function asBufferSlice(
    source: ArrayBuffer | ArrayBufferView,
    byteOffset?: number,
    byteLength?: number,
): { buf: ArrayBuffer; off: number; len: number } {
    if (source instanceof ArrayBuffer) {
        const off = byteOffset ?? 0;
        const len = byteLength ?? source.byteLength - off;
        return { buf: source, off, len };
    }
    const baseOff = source.byteOffset + (byteOffset ?? 0);
    const len = byteLength ?? source.byteLength - (byteOffset ?? 0);
    return { buf: source.buffer as ArrayBuffer, off: baseOff, len };
}

export function validateGlbHeader(buffer: ArrayBuffer | ArrayBufferView, byteOffset?: number, byteLength?: number): number {
    const { buf, off, len } = asBufferSlice(buffer, byteOffset, byteLength);
    if (len < 20 || off < 0 || off + len > buf.byteLength) {
        throw new KhrValidationError("GLB buffer shorter than 20-byte header");
    }
    const view = new DataView(buf, off, len);
    if (view.getUint32(0, true) !== GLB_MAGIC) throw new KhrValidationError("Invalid GLB magic");
    if (view.getUint32(4, true) !== 2) throw new KhrValidationError("Unsupported glTF version");
    if (view.getUint32(8, true) !== len) throw new KhrValidationError("GLB declared length does not match supplied byte length");
    if ((len & 3) !== 0) throw new KhrValidationError("GLB total byte length is not 4-byte aligned");
    const jsonLen = view.getUint32(12, true);
    if (view.getUint32(16, true) !== GLB_JSON_CHUNK) throw new KhrValidationError("Missing GLB JSON chunk");
    if (jsonLen === 0 || (jsonLen & 3) !== 0) throw new KhrValidationError("GLB JSON chunk length is not 4-byte aligned");
    if (20 + jsonLen > len) throw new KhrValidationError("Truncated GLB JSON chunk");
    return jsonLen;
}

export function parseGlbJson(buffer: ArrayBuffer | ArrayBufferView): RawGltfJson {
    const { buf, off } = asBufferSlice(buffer);
    const jsonLen = validateGlbHeader(buffer);
    try {
        const parsed = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, off + 20, jsonLen)));
        if (!isObj(parsed)) throw new KhrValidationError("GLB JSON root must be an object");
        return parsed as RawGltfJson;
    } catch (err) {
        if (err instanceof KhrValidationError) throw err;
        throw new KhrValidationError("Malformed GLB JSON chunk");
    }
}

function nativeOptions(raw: Record<string, unknown>) {
    const extras = isObj(raw.extras) ? raw.extras : {};
    const { borderRadius, meshMode } = isObj(extras.khr3) ? extras.khr3 : extras;
    if (borderRadius !== undefined && !isNonNegNum(borderRadius)) throw new KhrValidationError("Invalid collider borderRadius");
    if (meshMode !== undefined && meshMode !== "convexMesh" && meshMode !== "convexDecomposition") {
        throw new KhrValidationError("Invalid collider meshMode");
    }
    return { borderRadius, meshMode } as const;
}

export function decodeShape(raw: Record<string, unknown>, idx: number): KhrImplicitShape {
    if (!isObj(raw)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] must be an object`);
    const type = raw.type;
    const { borderRadius } = nativeOptions(raw);
    const border = borderRadius ? { borderRadius } : {};
    if (type === "box") {
        if (raw.box !== undefined && !isObj(raw.box)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid box`);
        const box = isObj(raw.box) ? raw.box : {};
        const size = box.size === undefined ? [1, 1, 1] : box.size;
        if (!Array.isArray(size) || size.length !== 3 || !size.every(isPosNum)) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid box.size`);
        }
        return { type: "box", size: [size[0], size[1], size[2]], ...border };
    }
    if (type === "sphere") {
        if (raw.sphere !== undefined && !isObj(raw.sphere)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid sphere`);
        const sphere = isObj(raw.sphere) ? raw.sphere : {};
        const radius = sphere.radius === undefined ? 0.5 : sphere.radius;
        if (!isPosNum(radius)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid sphere.radius`);
        return { type: "sphere", radius };
    }
    if (type === "cylinder" || type === "capsule") {
        if (raw[type] !== undefined && !isObj(raw[type])) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}`);
        const g = isObj(raw[type]) ? (raw[type] as Record<string, unknown>) : {};
        const height = g.height === undefined ? (type === "cylinder" ? 2.0 : 1.0) : g.height;
        if (!isPosNum(height)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.height`);
        const radiusTop = g.radiusTop === undefined ? 0.5 : g.radiusTop;
        const radiusBottom = g.radiusBottom === undefined ? 0.5 : g.radiusBottom;
        if (!isNonNegNum(radiusTop)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.radiusTop`);
        if (!isNonNegNum(radiusBottom) || !(radiusTop || radiusBottom)) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.radiusBottom`);
        }
        return { type, height, radiusTop, radiusBottom, ...border };
    }
    if (type === "plane") {
        if (raw.plane !== undefined && !isObj(raw.plane)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane`);
        const plane = isObj(raw.plane) ? raw.plane : {};
        const sizeX = plane.sizeX === undefined ? 0 : plane.sizeX;
        const sizeZ = plane.sizeZ === undefined ? 0 : plane.sizeZ;
        const doubleSided = plane.doubleSided === undefined ? false : plane.doubleSided;
        if (!isNonNegNum(sizeX)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.sizeX`);
        if (!isNonNegNum(sizeZ)) throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.sizeZ`);
        if ((sizeX === 0) !== (sizeZ === 0)) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] half-infinite plane (${sizeX}, ${sizeZ}) is invalid`);
        }
        if (typeof doubleSided !== "boolean") throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.doubleSided`);
        return { type: "plane", sizeX, sizeZ, doubleSided };
    }
    throw new KhrValidationError(`KHR_implicit_shapes[${idx}] unsupported shape type "${String(type)}"`);
}

function optCombineMode(v: unknown, label: string): KhrCombineMode | undefined {
    if (v === undefined) return undefined;
    if (typeof v !== "string" || !COMBINE_MODES.has(v as KhrCombineMode)) {
        throw new KhrValidationError(`Invalid ${label}: "${String(v)}"`);
    }
    return v as KhrCombineMode;
}

export function decodePhysicsMaterial(
    rawMaterials: Array<Record<string, unknown>>,
    idx: unknown,
    ownerName: string,
): {
    friction?: number;
    staticFriction?: number;
    dynamicFriction?: number;
    restitution?: number;
    frictionCombine?: KhrCombineMode;
    restitutionCombine?: KhrCombineMode;
} {
    if (idx === undefined) return {};
    if (typeof idx !== "number" || !Number.isInteger(idx) || idx < 0 || idx >= rawMaterials.length) {
        throw new KhrValidationError(`Node "${ownerName}" references out-of-bounds physicsMaterial ${String(idx)}`);
    }
    const mat = rawMaterials[idx];
    if (!isObj(mat)) throw new KhrValidationError(`Invalid physicsMaterials[${idx}] on "${ownerName}"`);
    const dynF = optFiniteNum(mat.dynamicFriction, `physicsMaterials[${idx}].dynamicFriction`, true);
    const statF = optFiniteNum(mat.staticFriction, `physicsMaterials[${idx}].staticFriction`, true);
    const rest = optFiniteNum(mat.restitution, `physicsMaterials[${idx}].restitution`, true);
    const frictionCombine = optCombineMode(mat.frictionCombine, `physicsMaterials[${idx}].frictionCombine`);
    const restitutionCombine = optCombineMode(mat.restitutionCombine, `physicsMaterials[${idx}].restitutionCombine`);
    return {
        ...(dynF !== undefined || statF !== undefined ? { friction: dynF ?? statF } : {}),
        ...(statF === undefined ? {} : { staticFriction: statF }),
        ...(dynF === undefined ? {} : { dynamicFriction: dynF }),
        ...(rest === undefined ? {} : { restitution: rest }),
        ...(frictionCombine === undefined ? {} : { frictionCombine }),
        ...(restitutionCombine === undefined ? {} : { restitutionCombine }),
    };
}

export function readCollisionFilters(raw: unknown[]): KhrCollisionFilter[] {
    return raw.map((f, i) => {
        if (!isObj(f) || (f.collideWithSystems !== undefined && f.notCollideWithSystems !== undefined)) {
            throw new KhrValidationError(`Invalid collisionFilters[${i}]`);
        }
        for (const key of ["collisionSystems", "collideWithSystems", "notCollideWithSystems"]) {
            const names = f[key];
            if (names !== undefined && (!Array.isArray(names) || names.some((n) => typeof n !== "string" || !n))) {
                throw new KhrValidationError(`Invalid collisionFilters[${i}].${key}`);
            }
        }
        return f as KhrCollisionFilter;
    });
}

const axisVector = (axis: 0 | 1 | 2): [number, number, number] => (axis === 0 ? [1, 0, 0] : axis === 1 ? [0, 1, 0] : [0, 0, 1]);

export function decodeJointDrives(rawDrives: unknown[], jointIdx: number, nodeName: string): KhrJointDriveSpec[] {
    return rawDrives.map((d, i) => {
        const label = `physicsJoints[${jointIdx}].drives[${i}] on "${nodeName}"`;
        if (!isObj(d)) throw new KhrValidationError(`${label} must be an object`);
        if (d.mode !== "force" && d.mode !== "acceleration") throw new KhrValidationError(`${label} missing valid drive.mode`);
        if (d.axis !== 0 && d.axis !== 1 && d.axis !== 2) throw new KhrValidationError(`${label} missing valid drive.axis (0|1|2)`);
        if (d.type !== "linear" && d.type !== "angular") throw new KhrValidationError(`${label} invalid drive.type`);
        const positionTarget = optFiniteNum(d.positionTarget, `${label} drive.positionTarget`);
        const velocityTarget = optFiniteNum(d.velocityTarget, `${label} drive.velocityTarget`);
        const stiffness = optFiniteNum(d.stiffness, `${label} drive.stiffness`, true);
        const damping = optFiniteNum(d.damping, `${label} drive.damping`, true);
        const maxForce = optFiniteNum(d.maxForce, `${label} drive.maxForce`, true);
        return {
            ...(d.type ? { type: d.type } : {}),
            mode: d.mode,
            axis: d.axis,
            ...(positionTarget === undefined ? {} : { positionTarget }),
            ...(velocityTarget === undefined ? {} : { velocityTarget }),
            ...(stiffness === undefined ? {} : { stiffness }),
            ...(damping === undefined ? {} : { damping }),
            ...(maxForce === undefined ? {} : { maxForce }),
        };
    });
}

type AxisState = "unlimited" | "locked" | [number, number];
type LimitGain = { stiffness?: number; damping?: number } | undefined;

export interface DecodedJointConstraints {
    kind: "fixed" | "revolute" | "prismatic" | "spherical" | "generic";
    axes: AxisState[];
    softAxes: number[];
    axis: [number, number, number];
    limits: [number, number] | null;
    limitStiffness?: number;
    limitDamping?: number;
    drives: KhrJointDriveSpec[];
    unsupported?: string;
}

export function decodeJointConstraints(raw: unknown, jointIdx: number, nodeName: string): DecodedJointConstraints {
    if (!isObj(raw)) throw new KhrValidationError(`physicsJoints[${jointIdx}] out of bounds for "${nodeName}"`);
    if (raw.limits !== undefined && !Array.isArray(raw.limits)) {
        throw new KhrValidationError(`physicsJoints[${jointIdx}].limits on "${nodeName}" must be an array`);
    }
    if (raw.drives !== undefined && !Array.isArray(raw.drives)) {
        throw new KhrValidationError(`physicsJoints[${jointIdx}].drives on "${nodeName}" must be an array`);
    }
    const rawLimits = (raw.limits ?? []) as unknown[];
    const rawDrives = (raw.drives ?? []) as unknown[];
    const lin: [AxisState, AxisState, AxisState] = ["unlimited", "unlimited", "unlimited"];
    const ang: [AxisState, AxisState, AxisState] = ["unlimited", "unlimited", "unlimited"];
    const linGain: [LimitGain, LimitGain, LimitGain] = [undefined, undefined, undefined];
    const angGain: [LimitGain, LimitGain, LimitGain] = [undefined, undefined, undefined];
    let unsupported: string | undefined;
    const softAxes: number[] = [];

    const applyAxes = (axesRaw: unknown, lim: Record<string, unknown>, state: AxisState[], gains: LimitGain[]): void => {
        if (axesRaw === undefined) return;
        if (!Array.isArray(axesRaw) || !axesRaw.length || axesRaw.length > 3 || new Set(axesRaw).size !== axesRaw.length) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}].limits axes on "${nodeName}" must be an array`);
        }
        const axes = axesRaw.map((ax) => {
            if (ax !== 0 && ax !== 1 && ax !== 2) {
                throw new KhrValidationError(`physicsJoints[${jointIdx}].limits invalid axis ${String(ax)} on "${nodeName}"`);
            }
            return ax;
        });
        const min = optFiniteNum(lim.min, `physicsJoints[${jointIdx}] limit.min on "${nodeName}"`);
        const max = optFiniteNum(lim.max, `physicsJoints[${jointIdx}] limit.max on "${nodeName}"`);
        if (min !== undefined && max !== undefined && min > max) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}] limit.min > limit.max on "${nodeName}"`);
        }
        const stiffness = optFiniteNum(lim.stiffness, `physicsJoints[${jointIdx}] limit.stiffness on "${nodeName}"`, true);
        const damping = optFiniteNum(lim.damping, `physicsJoints[${jointIdx}] limit.damping on "${nodeName}"`, true);
        const soft = stiffness !== undefined || damping !== undefined;
        const locked = !soft && (min === 0 || (min === undefined && axes.length > 1)) && max === 0;
        if (!locked && axes.length > 1) unsupported = "coupled multi-axis limit";
        if (soft) {
            for (const ax of axes) softAxes.push((state === lin ? 0 : 3) + ax);
        }
        for (const ax of axes) {
            if (state[ax] !== "unlimited") unsupported = "overlapping joint limits";
            state[ax] = locked ? "locked" : [min ?? -Infinity, max ?? Infinity];
            if (soft) {
                gains[ax] = {
                    ...(stiffness === undefined ? {} : { stiffness }),
                    ...(damping === undefined ? {} : { damping }),
                };
            }
        }
    };

    for (const lim of rawLimits) {
        if (!isObj(lim)) throw new KhrValidationError(`physicsJoints[${jointIdx}].limits entry on "${nodeName}" must be an object`);
        if ((lim.linearAxes === undefined) === (lim.angularAxes === undefined)) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}] limit needs exactly one axes array`);
        }
        applyAxes(lim.linearAxes, lim, lin, linGain);
        applyAxes(lim.angularAxes, lim, ang, angGain);
    }

    const freeLin = ([0, 1, 2] as const).filter((ax) => lin[ax] !== "locked");
    const freeAng = ([0, 1, 2] as const).filter((ax) => ang[ax] !== "locked");
    let kind: DecodedJointConstraints["kind"];
    let axis: [number, number, number] = [0, 1, 0];
    let limits: [number, number] | null = null;
    let gain: LimitGain;

    if (freeLin.length === 0 && freeAng.length === 0) {
        kind = "fixed";
    } else if (freeLin.length === 0 && freeAng.length === 1) {
        kind = "revolute";
        axis = axisVector(freeAng[0]!);
        const s = ang[freeAng[0]!];
        limits = Array.isArray(s) ? s : null;
        gain = angGain[freeAng[0]!];
    } else if (freeAng.length === 0 && freeLin.length === 1) {
        kind = "prismatic";
        axis = axisVector(freeLin[0]!);
        const s = lin[freeLin[0]!];
        limits = Array.isArray(s) ? s : null;
        gain = linGain[freeLin[0]!];
    } else if (freeLin.length === 0 && ang.every((s) => s === "unlimited")) {
        kind = "spherical";
    } else {
        kind = "generic";
    }

    const drives = decodeJointDrives(rawDrives, jointIdx, nodeName);
    for (const drive of drives) {
        const angular = kind === "revolute";
        if (
            kind === "fixed" ||
            kind === "generic" ||
            kind === "spherical" ||
            drive.axis !== (angular ? freeAng[0] : freeLin[0]) ||
            drive.type !== (angular ? "angular" : "linear")
        ) {
            unsupported ??= "drive on a constrained axis";
        }
    }
    if (drives.length > 1) unsupported ??= "multiple drives";
    else if (drives[0]?.maxForce !== undefined) unsupported ??= "motor maxForce";
    return {
        kind,
        axes: [...lin, ...ang],
        softAxes,
        ...(unsupported ? { unsupported } : {}),
        axis,
        limits,
        ...(gain?.stiffness === undefined ? {} : { limitStiffness: gain.stiffness }),
        ...(gain?.damping === undefined ? {} : { limitDamping: gain.damping }),
        drives,
    };
}

export function validateColliderGeometryRef(
    geo: unknown,
    ownerName: string,
    shapesCount: number,
    nodesCount: number,
    meshesCount: number,
    label: "collider" | "trigger" = "collider",
): { kind: "implicit"; shape: number } | { kind: "mesh"; node?: number; mesh?: number; convexHull: boolean; meshMode?: "convexMesh" | "convexDecomposition"; borderRadius?: number } {
    if (!isObj(geo)) throw new KhrValidationError(`Node "${ownerName}" is missing ${label}.geometry object`);
    const hasShape = geo.shape !== undefined;
    const hasMeshRef = geo.node !== undefined || geo.mesh !== undefined;
    if (geo.convexHull !== undefined && typeof geo.convexHull !== "boolean") {
        throw new KhrValidationError(`Node "${ownerName}" has non-boolean ${label}.geometry.convexHull`);
    }
    if (hasShape && hasMeshRef) {
        throw new KhrValidationError(`Node "${ownerName}" ${label}.geometry cannot mix implicit shape with mesh collider fields`);
    }
    if (hasShape) {
        if (typeof geo.shape !== "number" || !Number.isInteger(geo.shape) || geo.shape < 0 || geo.shape >= shapesCount) {
            throw new KhrValidationError(`Node "${ownerName}" references missing ${label}.geometry.shape ${String(geo.shape)}`);
        }
        return { kind: "implicit", shape: geo.shape };
    }
    if (hasMeshRef) {
        let node: number | undefined;
        let mesh: number | undefined;
        if (geo.node !== undefined) {
            if (typeof geo.node !== "number" || !Number.isInteger(geo.node) || geo.node < 0 || geo.node >= nodesCount) {
                throw new KhrValidationError(`Node "${ownerName}" has out-of-bounds ${label}.geometry.node ${String(geo.node)}`);
            }
            node = geo.node;
        }
        if (geo.mesh !== undefined) {
            if (typeof geo.mesh !== "number" || !Number.isInteger(geo.mesh) || geo.mesh < 0 || geo.mesh >= meshesCount) {
                throw new KhrValidationError(`Node "${ownerName}" has out-of-bounds ${label}.geometry.mesh ${String(geo.mesh)}`);
            }
            mesh = geo.mesh;
        }
        const { meshMode, borderRadius } = nativeOptions(geo);
        if ((meshMode === "convexMesh" && !geo.convexHull) || (meshMode === "convexDecomposition" && (geo.convexHull || borderRadius))) {
            throw new KhrValidationError(`Incompatible collider options on "${ownerName}"`);
        }
        return { kind: "mesh", node, mesh, convexHull: Boolean(geo.convexHull),
            ...(meshMode && { meshMode }), ...(borderRadius && { borderRadius }) };
    }
    throw new KhrValidationError(`Node "${ownerName}" ${label}.geometry must specify shape, node, or mesh`);
}

export type KhrTriggerDefRef =
    | { kind: "geometry"; geometry: ReturnType<typeof validateColliderGeometryRef>; collisionFilter?: number }
    | { kind: "compound"; nodes: number[] };

export function validateTriggerDef(
    trig: unknown,
    nodeIdx: number,
    ownerName: string,
    rawNodes: readonly unknown[],
    parentIdx: ArrayLike<number>,
    shapesCount: number,
    meshesCount: number,
    filtersCount: number,
): KhrTriggerDefRef {
    if (!isObj(trig)) throw new KhrValidationError(`Node "${ownerName}" has invalid trigger (expected object)`);
    const hasGeometry = trig.geometry !== undefined;
    const hasNodes = trig.nodes !== undefined;
    if (hasGeometry === hasNodes) {
        throw new KhrValidationError(`Node "${ownerName}" trigger must specify exactly one of geometry or nodes`);
    }
    if (hasNodes) {
        if (trig.collisionFilter !== undefined) {
            throw new KhrValidationError(`Node "${ownerName}" compound trigger cannot specify collisionFilter`);
        }
        if (!Array.isArray(trig.nodes) || trig.nodes.length === 0) {
            throw new KhrValidationError(`Node "${ownerName}" trigger.nodes must be a non-empty array`);
        }
        const seen = new Set<number>();
        for (const n of trig.nodes) {
            if (typeof n !== "number" || !Number.isInteger(n) || n < 0 || n >= rawNodes.length) {
                throw new KhrValidationError(`Node "${ownerName}" has out-of-bounds trigger.nodes entry ${String(n)}`);
            }
            if (seen.has(n)) throw new KhrValidationError(`Node "${ownerName}" trigger.nodes repeats node ${n}`);
            seen.add(n);
            let p = parentIdx[n]!;
            while (p !== -1 && p !== nodeIdx) p = parentIdx[p]!;
            if (p !== nodeIdx) throw new KhrValidationError(`Node "${ownerName}" trigger.nodes entry ${n} is not a descendant`);
            const member = rawNodes[n];
            const memberPhys = isObj(member) && isObj(member.extensions) ? member.extensions.KHR_physics_rigid_bodies : undefined;
            if (!isObj(memberPhys) || memberPhys.trigger === undefined) {
                throw new KhrValidationError(`Node "${ownerName}" trigger.nodes entry ${n} has no trigger property`);
            }
        }
        return { kind: "compound", nodes: [...seen] };
    }
    const geometry = validateColliderGeometryRef(trig.geometry, ownerName, shapesCount, rawNodes.length, meshesCount, "trigger");
    if (geometry.kind === "mesh" && geometry.node !== undefined && geometry.mesh !== undefined) {
        const target = rawNodes[geometry.node];
        const targetMesh = isObj(target) ? target.mesh : undefined;
        if (targetMesh !== undefined && targetMesh !== geometry.mesh) {
            throw new KhrValidationError(
                `Node "${ownerName}" trigger.geometry.node (${geometry.node}) mesh (${String(targetMesh)}) does not match trigger.geometry.mesh (${geometry.mesh})`,
            );
        }
    }
    if (trig.collisionFilter !== undefined) {
        const f = trig.collisionFilter;
        if (typeof f !== "number" || !Number.isInteger(f) || f < 0 || f >= filtersCount) {
            throw new KhrValidationError(`Node "${ownerName}" trigger references out-of-bounds collisionFilter ${String(f)}`);
        }
        return { kind: "geometry", geometry, collisionFilter: f };
    }
    return { kind: "geometry", geometry };
}

export function decodeMotion(
    motion: unknown,
    hasMotion: boolean,
    name: string,
): DecodedMotion {
    if (!isObj(motion)) throw new KhrValidationError(`Node "${name}" has invalid motion`);
    if (motion.isKinematic !== undefined && typeof motion.isKinematic !== "boolean") {
        throw new KhrValidationError(`Node "${name}" has non-boolean motion.isKinematic`);
    }
    const result: DecodedMotion = {
        hasExplicitMotion: hasMotion,
        isKinematic: Boolean(motion.isKinematic),
    };
    for (const key of ["mass", "gravityFactor"] as const) {
        if (motion[key] !== undefined) result[key] = optFiniteNum(motion[key], `${name}.motion.${key}`, key === "mass");
    }
    for (const key of ["centerOfMass", "linearVelocity", "angularVelocity", "inertiaDiagonal"] as const) {
        if (motion[key] !== undefined) result[key] = readFiniteVec3(motion[key], `${name}.motion.${key}`);
    }
    if (result.inertiaDiagonal?.some((n) => n < 0)) {
        throw new KhrValidationError(`Node "${name}" has invalid motion.inertiaDiagonal`);
    }
    if (motion.inertiaOrientation !== undefined) {
        result.inertiaOrientation = readUnitQuat(motion.inertiaOrientation, `${name}.motion.inertiaOrientation`);
    }
    return result;
}

export function scanGlbChunks(source: ArrayBuffer | ArrayBufferView, jsonLen: number) {
    const { buf, off, len } = asBufferSlice(source);
    const dv = new DataView(buf, off, len);
    const byteLength = dv.byteLength;
    const issues: string[] = [];
    let offset = 20 + jsonLen;
    let chunkIndex = 1;
    let binChunkLength: number | undefined;
    let binBytes: Uint8Array | undefined;
    while (offset < byteLength) {
        if (offset + 8 > byteLength) throw new KhrValidationError("Truncated GLB chunk header");
        const chunkLength = dv.getUint32(offset, true);
        const chunkType = dv.getUint32(offset + 4, true);
        if ((chunkLength & 3) !== 0) {
            throw new KhrValidationError(`GLB chunk[${chunkIndex}] length (${chunkLength}) is not 4-byte aligned`);
        }
        if (offset + 8 + chunkLength > byteLength) throw new KhrValidationError("Truncated GLB chunk payload");
        if (chunkType === GLB_JSON_CHUNK) issues.push("GLB contains duplicate JSON chunks");
        if (chunkType === GLB_BIN_CHUNK) {
            if (binChunkLength !== undefined) issues.push("GLB contains duplicate BIN chunks");
            else if (chunkIndex !== 1) issues.push("GLB BIN chunk must immediately follow the JSON chunk");
            binChunkLength = chunkLength;
            binBytes = new Uint8Array(buf, off + offset + 8, chunkLength);
        }
        offset += 8 + chunkLength;
        chunkIndex++;
    }
    return { issues, binChunkLength, binBytes, trailingOffset: 20 + jsonLen };
}

function readGlbChunks(source: ArrayBuffer | ArrayBufferView) {
    const { buf, off: byteOffset, len: byteLength } = asBufferSlice(source);
    const jsonLen = validateGlbHeader(buf, byteOffset, byteLength);
    const chunks = scanGlbChunks(source, jsonLen);
    let gltf: RawGltfJson;
    try {
        const parsed = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, byteOffset + 20, jsonLen)));
        if (!isObj(parsed)) throw new KhrValidationError("GLB JSON root must be an object");
        gltf = parsed as RawGltfJson;
    } catch (err) {
        if (err instanceof KhrValidationError) throw err;
        throw new KhrValidationError("Malformed GLB JSON chunk");
    }
    return { gltf, ...chunks };
}

export function assertSupportedAssetVersion(gltf: RawGltfJson): void {
    if (gltf.asset?.version !== "2.0") {
        throw new KhrValidationError("Expected glTF asset.version 2.0; glTF 2.1 draft features are not supported");
    }
    if (gltf.asset.minVersion !== undefined && gltf.asset.minVersion !== "2.0") {
        throw new KhrValidationError("Unsupported glTF asset.minVersion; expected 2.0 or omitted");
    }
}

export function validateDocument(
    gltf: RawGltfJson,
    binChunkLength: number | undefined,
    issues: string[] = [],
): KhrGlbValidationResult {
    if (!isObj(gltf as unknown)) throw new KhrValidationError("GLB JSON root must be an object");
    const capture = (fn: () => void): void => {
        try {
            fn();
        } catch (err) {
            issues.push(err instanceof Error ? err.message : String(err));
        }
    };
    capture(() => assertSupportedAssetVersion(gltf));
    const buffers = Array.isArray(gltf.buffers) ? gltf.buffers : [];
    if (gltf.buffers !== undefined && !Array.isArray(gltf.buffers)) {
        issues.push("gltf.buffers must be an array");
    } else if (buffers.length > 0 && isObj(buffers[0]) && buffers[0].uri === undefined) {
        if (binChunkLength === undefined) issues.push("gltf.buffers[0] has no uri and GLB has no BIN chunk");
        else if (typeof buffers[0].byteLength === "number" && buffers[0].byteLength > binChunkLength) {
            issues.push(`gltf.buffers[0].byteLength (${buffers[0].byteLength}) exceeds BIN chunk length (${binChunkLength})`);
        }
    }
    buffers.forEach((buffer, i) => {
        if (!isObj(buffer) || !isPosNum(buffer.byteLength) || !Number.isSafeInteger(buffer.byteLength)) {
            issues.push(`gltf.buffers[${i}] needs a positive integer byteLength`);
        }
        if (isObj(buffer) && (i > 0 || buffer.uri !== undefined) && (typeof buffer.uri !== "string" || !buffer.uri.trim())) {
            issues.push(`gltf.buffers[${i}] needs a URI`);
        }
    });
    const bufferViews = Array.isArray(gltf.bufferViews) ? gltf.bufferViews : [];
    if (gltf.bufferViews !== undefined && !Array.isArray(gltf.bufferViews)) {
        issues.push("gltf.bufferViews must be an array");
    } else {
        bufferViews.forEach((bv, idx) => {
            if (!isObj(bv)) {
                issues.push(`gltf.bufferViews[${idx}] must be an object`);
                return;
            }
            if (typeof bv.buffer !== "number" || !Number.isInteger(bv.buffer) || bv.buffer < 0 || bv.buffer >= buffers.length) {
                issues.push(`gltf.bufferViews[${idx}] references out-of-bounds buffer ${String(bv.buffer)}`);
                return;
            }
            const bOffset = bv.byteOffset === undefined ? 0 : bv.byteOffset;
            const bLen = bv.byteLength;
            if (!isNonNegNum(bOffset) || !Number.isSafeInteger(bOffset) || !isPosNum(bLen) || !Number.isSafeInteger(bLen)) {
                issues.push(`gltf.bufferViews[${idx}] has invalid byteOffset/byteLength`);
                return;
            }
            const length = buffers[bv.buffer]?.byteLength;
            if (typeof length === "number" && bOffset + bLen > length) issues.push(`gltf.bufferViews[${idx}] exceeds declared buffer length`);
            if (bv.buffer === 0 && buffers[0]?.uri === undefined && binChunkLength !== undefined && bOffset + bLen > binChunkLength) {
                issues.push(`gltf.bufferViews[${idx}] exceeds BIN chunk length`);
            }
        });
    }
    if (gltf.images !== undefined && !Array.isArray(gltf.images)) {
        issues.push("gltf.images must be an array");
    } else if (Array.isArray(gltf.images)) {
        gltf.images.forEach((img, idx) => {
            if (!isObj(img)) {
                issues.push(`gltf.images[${idx}] must be an object`);
                return;
            }
            if (img.bufferView !== undefined) {
                if (typeof img.bufferView !== "number" || !Number.isInteger(img.bufferView) || img.bufferView < 0 || img.bufferView >= bufferViews.length) {
                    issues.push(`gltf.images[${idx}] references out-of-bounds bufferView ${String(img.bufferView)}`);
                }
            }
        });
    }
    const rawMeshes = Array.isArray(gltf.meshes) ? gltf.meshes : [];
    if (gltf.meshes !== undefined && !Array.isArray(gltf.meshes)) issues.push("gltf.meshes must be an array");
    const rawNodes = Array.isArray(gltf.nodes) ? gltf.nodes : [];
    if (gltf.nodes !== undefined && !Array.isArray(gltf.nodes)) issues.push("gltf.nodes must be an array");
    const rawScenes = Array.isArray(gltf.scenes) ? gltf.scenes : [];
    if (gltf.scenes !== undefined && !Array.isArray(gltf.scenes)) issues.push("gltf.scenes must be an array");
    if (gltf.scene !== undefined) {
        if (typeof gltf.scene !== "number" || !Number.isInteger(gltf.scene) || gltf.scene < 0 || gltf.scene >= rawScenes.length) {
            issues.push(`gltf.scene index ${String(gltf.scene)} is out of bounds`);
        }
    }
    rawScenes.forEach((sc, sIdx) => {
        if (!isObj(sc)) {
            issues.push(`gltf.scenes[${sIdx}] must be an object`);
            return;
        }
        if (sc.nodes !== undefined) {
            if (!Array.isArray(sc.nodes)) {
                issues.push(`gltf.scenes[${sIdx}].nodes must be an array`);
                return;
            }
            sc.nodes.forEach((nIdx, pos) => {
                if (typeof nIdx !== "number" || !Number.isInteger(nIdx) || nIdx < 0 || nIdx >= rawNodes.length) {
                    issues.push(`gltf.scenes[${sIdx}].nodes[${pos}] index ${String(nIdx)} is out of bounds`);
                }
            });
        }
    });
    const nodeLabels = rawNodes.map((n, i) => (isObj(n) && typeof n.name === "string" && n.name.length > 0 ? n.name : `node_${i}`));
    const parentIdx = new Int32Array(rawNodes.length).fill(-1);
    rawNodes.forEach((n, i) => {
        if (!isObj(n)) {
            issues.push(`gltf.nodes[${i}] must be an object`);
            return;
        }
        if (n.mesh !== undefined) {
            if (typeof n.mesh !== "number" || !Number.isInteger(n.mesh) || n.mesh < 0 || n.mesh >= rawMeshes.length) {
                issues.push(`Node "${nodeLabels[i]}" references out-of-bounds mesh ${String(n.mesh)}`);
            }
        }
        if (n.children !== undefined) {
            if (!Array.isArray(n.children)) {
                issues.push(`Node "${nodeLabels[i]}" children must be an array`);
                return;
            }
            for (const c of n.children) {
                if (typeof c !== "number" || !Number.isInteger(c) || c < 0 || c >= rawNodes.length) {
                    issues.push(`Node "${nodeLabels[i]}" has out-of-bounds child index ${String(c)}`);
                    continue;
                }
                if (c === i) {
                    issues.push(`Node "${nodeLabels[i]}" cannot be a child of itself`);
                    continue;
                }
                if (parentIdx[c] !== -1) {
                    issues.push(`Node "${nodeLabels[c]}" has multiple parents`);
                    continue;
                }
                let cyclic = false;
                for (let anc = i; anc !== -1; anc = parentIdx[anc]!) {
                    if (anc === c) {
                        cyclic = true;
                        break;
                    }
                }
                if (cyclic) {
                    issues.push(`Node "${nodeLabels[c]}" has cyclic parent in node hierarchy`);
                    continue;
                }
                parentIdx[c] = i;
            }
        }
    });
    rawScenes.forEach((scene, i) => {
        if (!Array.isArray(scene?.nodes)) return;
        const roots = new Set<number>();
        for (const root of scene.nodes) {
            if (roots.has(root)) issues.push(`Scene ${i} repeats root node ${root}`);
            if ((parentIdx[root] ?? -1) >= 0) issues.push(`Scene ${i} root node ${root} already has a parent`);
            roots.add(root);
        }
    });
    if (gltf.extensions !== undefined && !isObj(gltf.extensions)) {
        issues.push("gltf.extensions must be an object");
        return { valid: false, issues, gltf };
    }
    const rootExt = gltf.extensions ?? {};
    let shapesCount = 0;
    if (rootExt.KHR_implicit_shapes !== undefined) {
        if (!isObj(rootExt.KHR_implicit_shapes)) {
            issues.push("KHR_implicit_shapes extension must be an object");
        } else if (rootExt.KHR_implicit_shapes.shapes !== undefined) {
            if (!Array.isArray(rootExt.KHR_implicit_shapes.shapes)) {
                issues.push("KHR_implicit_shapes.shapes must be an array");
            } else {
                shapesCount = rootExt.KHR_implicit_shapes.shapes.length;
                rootExt.KHR_implicit_shapes.shapes.forEach((s, idx) =>
                    capture(() => decodeShape(s as unknown as Record<string, unknown>, idx)),
                );
            }
        }
    }
    let rawMaterials: Array<Record<string, unknown>> = [];
    let rawFilters: Array<Record<string, unknown>> = [];
    let rawJoints: Array<Record<string, unknown>> = [];
    if (rootExt.KHR_physics_rigid_bodies !== undefined) {
        const khr = rootExt.KHR_physics_rigid_bodies;
        if (!isObj(khr)) {
            issues.push("KHR_physics_rigid_bodies extension must be an object");
        } else {
            if (khr.physicsMaterials !== undefined) {
                if (!Array.isArray(khr.physicsMaterials)) {
                    issues.push("KHR_physics_rigid_bodies.physicsMaterials must be an array");
                } else {
                    rawMaterials = khr.physicsMaterials as Array<Record<string, unknown>>;
                    rawMaterials.forEach((_, idx) => capture(() => decodePhysicsMaterial(rawMaterials, idx, "root")));
                }
            }
            if (khr.collisionFilters !== undefined) {
                if (!Array.isArray(khr.collisionFilters)) {
                    issues.push("KHR_physics_rigid_bodies.collisionFilters must be an array");
                } else {
                    rawFilters = khr.collisionFilters as Array<Record<string, unknown>>;
                    capture(() => readCollisionFilters(rawFilters));
                }
            }
            if (khr.physicsJoints !== undefined) {
                if (!Array.isArray(khr.physicsJoints)) {
                    issues.push("KHR_physics_rigid_bodies.physicsJoints must be an array");
                } else {
                    rawJoints = khr.physicsJoints as Array<Record<string, unknown>>;
                    rawJoints.forEach((j, idx) => capture(() => decodeJointConstraints(j, idx, "root")));
                }
            }
        }
    }
    rawNodes.forEach((node, i) => {
        if (!isObj(node) || node.extensions === undefined) return;
        if (!isObj(node.extensions)) {
            issues.push(`Node "${nodeLabels[i]}" extensions must be an object`);
            return;
        }
        const phys = node.extensions.KHR_physics_rigid_bodies;
        if (phys === undefined) return;
        if (!isObj(phys)) {
            issues.push(`Node "${nodeLabels[i]}" has invalid KHR_physics_rigid_bodies`);
            return;
        }
        if (phys.motion !== undefined) capture(() => decodeMotion(phys.motion, true, nodeLabels[i]!));
        if (phys.collider !== undefined) {
            if (!isObj(phys.collider)) {
                issues.push(`Node "${nodeLabels[i]}" has invalid collider (expected object)`);
            } else {
                const col = phys.collider;
                capture(() => {
                    const ref = validateColliderGeometryRef(col.geometry, nodeLabels[i]!, shapesCount, rawNodes.length, rawMeshes.length);
                    if (ref.kind === "mesh" && ref.node !== undefined && ref.mesh !== undefined) {
                        const targetMesh = rawNodes[ref.node]?.mesh;
                        if (targetMesh !== undefined && targetMesh !== ref.mesh) {
                            throw new KhrValidationError(
                                `Node "${nodeLabels[i]}" collider.geometry.node (${ref.node}) mesh (${String(targetMesh)}) does not match collider.geometry.mesh (${ref.mesh})`,
                            );
                        }
                    }
                });
                if (col.physicsMaterial !== undefined) {
                    if (typeof col.physicsMaterial !== "number" || !Number.isInteger(col.physicsMaterial) || col.physicsMaterial < 0 || col.physicsMaterial >= rawMaterials.length) {
                        issues.push(`Node "${nodeLabels[i]}" references out-of-bounds physicsMaterial ${String(col.physicsMaterial)}`);
                    }
                }
                if (col.collisionFilter !== undefined) {
                    if (typeof col.collisionFilter !== "number" || !Number.isInteger(col.collisionFilter) || col.collisionFilter < 0 || col.collisionFilter >= rawFilters.length) {
                        issues.push(`Node "${nodeLabels[i]}" references out-of-bounds collisionFilter ${String(col.collisionFilter)}`);
                    }
                }
            }
        }
        if (phys.trigger !== undefined) {
            capture(() => validateTriggerDef(phys.trigger, i, nodeLabels[i]!, rawNodes, parentIdx, shapesCount, rawMeshes.length, rawFilters.length));
        }
        if (phys.joint !== undefined) {
            if (!isObj(phys.joint)) {
                issues.push(`Node "${nodeLabels[i]}" has invalid joint`);
            } else {
                const rawJ = phys.joint;
                if (typeof rawJ.joint !== "number" || !Number.isInteger(rawJ.joint) || rawJ.joint < 0 || rawJ.joint >= rawJoints.length) {
                    issues.push(`Joint on "${nodeLabels[i]}" references out-of-bounds physicsJoints index ${String(rawJ.joint)}`);
                }
                if (rawJ.enableCollision !== undefined && typeof rawJ.enableCollision !== "boolean") {
                    issues.push(`Joint on "${nodeLabels[i]}" has non-boolean enableCollision`);
                }
                if (typeof rawJ.connectedNode !== "number" || !Number.isInteger(rawJ.connectedNode) || rawJ.connectedNode < 0 || rawJ.connectedNode >= rawNodes.length) {
                    issues.push(`Joint on "${nodeLabels[i]}" references out-of-bounds connectedNode ${String(rawJ.connectedNode)}`);
                }
            }
        }
    });
    return { valid: issues.length === 0, issues, gltf };
}

export function validateKhrGlb(source: ArrayBuffer | ArrayBufferView): KhrGlbValidationResult {
    const { gltf, issues, binChunkLength } = readGlbChunks(source);
    return validateDocument(gltf, binChunkLength, issues);
}

export function packJsonToGlb(gltf: Record<string, unknown>): ArrayBuffer {
    const jsonBytes = new TextEncoder().encode(JSON.stringify(gltf));
    const paddedJsonLen = (jsonBytes.byteLength + 3) & ~3;
    const totalLen = 20 + paddedJsonLen;
    const out = new ArrayBuffer(totalLen);
    const dv = new DataView(out);
    const u8 = new Uint8Array(out);
    dv.setUint32(0, GLB_MAGIC, true);
    dv.setUint32(4, 2, true);
    dv.setUint32(8, totalLen, true);
    dv.setUint32(12, paddedJsonLen, true);
    dv.setUint32(16, GLB_JSON_CHUNK, true);
    u8.set(jsonBytes, 20);
    u8.fill(0x20, 20 + jsonBytes.byteLength, 20 + paddedJsonLen);
    return out;
}

export function patchGlbJsonChunk(source: ArrayBuffer | ArrayBufferView, mutator: (gltf: MutableGltfJson) => void): ArrayBuffer {
    const { buf, off: byteOffset, len: byteLength } = asBufferSlice(source);
    const { gltf, issues, trailingOffset } = readGlbChunks(source);
    if (issues.length) throw new KhrValidationError(issues.join("; "));
    mutator(gltf as MutableGltfJson);
    const nextJson = new TextEncoder().encode(JSON.stringify(gltf));
    const paddedJsonLen = (nextJson.byteLength + 3) & ~3;
    const trailingLength = byteLength - trailingOffset;
    const totalLen = 20 + paddedJsonLen + trailingLength;
    const out = new ArrayBuffer(totalLen);
    const outDv = new DataView(out);
    const outU8 = new Uint8Array(out);
    outDv.setUint32(0, GLB_MAGIC, true);
    outDv.setUint32(4, 2, true);
    outDv.setUint32(8, totalLen, true);
    outDv.setUint32(12, paddedJsonLen, true);
    outDv.setUint32(16, GLB_JSON_CHUNK, true);
    outU8.set(nextJson, 20);
    outU8.fill(0x20, 20 + nextJson.byteLength, 20 + paddedJsonLen);
    if (trailingLength > 0) {
        outU8.set(new Uint8Array(buf, byteOffset + trailingOffset, trailingLength), 20 + paddedJsonLen);
    }
    return out;
}

export interface GltfNodeJson {
    name?: string;
    mesh?: number;
    children?: number[];
    translation?: number[];
    rotation?: number[];
    scale?: number[];
    extras?: Record<string, unknown>;
    extensions?: Record<string, unknown>;
    [key: string]: unknown;
}

export interface GltfAccessorJson {
    bufferView?: number;
    byteOffset?: number;
    componentType: number;
    count: number;
    type: string;
    min?: number[];
    max?: number[];
}

export interface GltfBufferViewJson {
    buffer: number;
    byteOffset?: number;
    byteLength: number;
    byteStride?: number;
}

export interface GltfMeshJson {
    name?: string;
    primitives: {
        attributes: Record<string, number>;
        indices?: number;
        material?: number;
        mode?: number;
    }[];
}

export interface GltfRootJson {
    asset?: { version?: string; generator?: string; extras?: Record<string, unknown> };
    extensionsUsed?: string[];
    extensionsRequired?: string[];
    extensions?: Record<string, unknown>;
    nodes?: GltfNodeJson[];
    meshes?: GltfMeshJson[];
    accessors?: GltfAccessorJson[];
    bufferViews?: GltfBufferViewJson[];
    textures?: unknown[];
    extras?: Record<string, unknown>;
    [key: string]: unknown;
}

function asObjRecord(value: unknown): Record<string, unknown> | null {
    if (!value || typeof value !== "object" || Array.isArray(value)) return null;
    return value as Record<string, unknown>;
}

function stripOmiHolder(holder: { extensions?: Record<string, unknown>; extras?: Record<string, unknown> }): void {
    if (holder.extensions) {
        for (const key of Object.keys(holder.extensions)) {
            if (key.startsWith("OMI_")) delete holder.extensions[key];
        }
    }
    const stuffed = asObjRecord(holder.extras?.gltfExtensions);
    if (!stuffed) return;
    for (const key of Object.keys(stuffed)) {
        if (key.startsWith("OMI_")) delete stuffed[key];
    }
    if (Object.keys(stuffed).length === 0 && holder.extras) delete holder.extras.gltfExtensions;
}

function stripOmiExtensions(gltf: GltfRootJson): void {
    stripOmiHolder(gltf);
    for (const node of gltf.nodes ?? []) stripOmiHolder(node);
    if (gltf.extensionsUsed) {
        const used = gltf.extensionsUsed.filter((name) => !name.startsWith("OMI_"));
        if (used.length === 0) delete gltf.extensionsUsed;
        else gltf.extensionsUsed = used;
    }
    if (gltf.extensionsRequired) {
        const required = gltf.extensionsRequired.filter((name) => !name.startsWith("OMI_"));
        if (required.length === 0) delete gltf.extensionsRequired;
        else gltf.extensionsRequired = required;
    }
}

export function patchLegacyGlbJsonChunk(originalBuffer: ArrayBuffer, mutator: (gltf: GltfRootJson) => void): ArrayBuffer {
    return patchGlbJsonChunk(originalBuffer, (rawGltf) => {
        const gltf = rawGltf as GltfRootJson;
        mutator(gltf);
        stripOmiExtensions(gltf);
    });
}

export function finiteNumberArray(value: readonly number[], length?: number): boolean {
    return (length === undefined || value.length === length) && value.every(Number.isFinite);
}

export function nearScalar(actual: number, expected: number, tolerance = 1e-5): boolean {
    return Number.isFinite(actual) && Math.abs(actual - expected) <= tolerance * Math.max(1, Math.abs(expected));
}

export function validateExpectedPayload(actual: unknown, expected: unknown, path: string, errors: string[]): void {
    if (typeof expected === "number") {
        if (typeof actual !== "number" || !nearScalar(actual, expected)) {
            errors.push(`${path} expected ${expected}, got ${String(actual)}`);
        }
        return;
    }
    if (typeof expected === "string" || typeof expected === "boolean" || expected === null) {
        if (actual !== expected) errors.push(`${path} expected ${String(expected)}, got ${String(actual)}`);
        return;
    }
    if (Array.isArray(expected)) {
        if (!Array.isArray(actual) || actual.length !== expected.length) {
            errors.push(`${path} expected ${expected.length} entries`);
            return;
        }
        for (let i = 0; i < expected.length; i++) validateExpectedPayload(actual[i], expected[i], `${path}[${i}]`, errors);
        return;
    }
    if (typeof expected === "object" && expected !== null) {
        if (typeof actual !== "object" || actual === null) {
            errors.push(`${path} is missing`);
            return;
        }
        for (const [key, value] of Object.entries(expected)) {
            if (value !== undefined) validateExpectedPayload((actual as Record<string, unknown>)[key], value, `${path}.${key}`, errors);
        }
    }
}

export function parseRawGlbJsonDocument<T = Record<string, unknown>>(buffer: ArrayBuffer | Uint8Array): T {
    return parseGlbJson(buffer) as unknown as T;
}

export function extractGlbJsonManifest(buffer: ArrayBuffer): { manifestJson: string; extensionsUsed: string[] } {
    if (buffer.byteLength < 20) return { manifestJson: "{}", extensionsUsed: [] };
    const parsed = parseRawGlbJsonDocument<{ extensionsUsed?: string[] }>(buffer);
    return {
        manifestJson: JSON.stringify(parsed, null, 2),
        extensionsUsed: Array.isArray(parsed.extensionsUsed) ? parsed.extensionsUsed : [],
    };
}

export function validateRawGlbJointReferences(buffer: ArrayBuffer): string[] {
    const errors: string[] = [];
    try {
        const doc = parseRawGlbJsonDocument<{
            nodes?: Array<{
                name?: string;
                extensions?: { KHR_physics_rigid_bodies?: { joint?: { connectedNode?: unknown } } };
            }>;
        }>(buffer);
        const nodes = doc.nodes ?? [];
        for (let index = 0; index < nodes.length; index++) {
            const node = nodes[index];
            const joint = node?.extensions?.KHR_physics_rigid_bodies?.joint;
            if (!joint) continue;
            const connected = joint.connectedNode;
            if (typeof connected !== "number" || !Number.isInteger(connected) || connected < 0 || connected >= nodes.length) {
                errors.push(`Joint "${node?.name ?? `node_${index}`}" targets missing connectedNode index ${String(connected)}`);
            }
        }
    } catch (err) {
        errors.push(`Invalid GLB JSON: ${err instanceof Error ? err.message : String(err)}`);
    }
    return errors;
}

export interface JointGraphNode {
  name?: string;
  extensions?: Record<string, unknown>;
}

interface JointReference {
  joint?: number;
  connectedNode?: number;
}

function jointOf(node: JointGraphNode | undefined): JointReference | undefined {
  const physics = node?.extensions?.KHR_physics_rigid_bodies as
    | { joint?: JointReference }
    | undefined;
  return physics?.joint;
}

export function validateJointGraph(nodes: readonly JointGraphNode[]): string[] {
  const errors: string[] = [];
  const parents = new Map<number, number>();
  const nameCounts = new Map<string, number>();
  nodes.forEach((node) => {
    if (node.name) nameCounts.set(node.name, (nameCounts.get(node.name) ?? 0) + 1);
  });

  nodes.forEach((node, index) => {
    const joint = jointOf(node);
    if (!joint) return;
    const connected = joint.connectedNode;
    if (
      typeof connected !== "number" ||
      !Number.isInteger(connected) ||
      connected < 0 ||
      connected >= nodes.length
    ) {
      errors.push(
        `Node[${index}] "${node.name ?? ""}" joint has invalid connectedNode ${String(connected)} (expected integer in [0, ${nodes.length - 1}])`,
      );
      return;
    }
    if (connected === index) {
      errors.push(`Node[${index}] "${node.name ?? ""}" joint cannot connect to itself`);
    }
    parents.set(index, connected);
    if (node.name && (nameCounts.get(node.name) ?? 0) > 1) {
      errors.push(`Joint node "${node.name}" is ambiguous because its name is duplicated`);
    }
    const targetName = nodes[connected]?.name;
    if (targetName && (nameCounts.get(targetName) ?? 0) > 1) {
      errors.push(`Joint target "${targetName}" is ambiguous because its name is duplicated`);
    }
  });

  const visited = new Set<number>();
  for (const start of parents.keys()) {
    if (visited.has(start)) continue;
    const path = new Set<number>();
    const chain: number[] = [];
    let current: number | undefined = start;
    while (current !== undefined && !visited.has(current)) {
      if (path.has(current)) {
        errors.push(`Joint graph contains a cycle involving Node[${current}] "${nodes[current]?.name ?? ""}"`);
        break;
      }
      path.add(current);
      chain.push(current);
      current = parents.get(current);
    }
    chain.forEach((index) => visited.add(index));
  }
  return [...new Set(errors)];
}

export interface GlbValidationReport {
  valid: boolean;
  errors: string[];
  warnings: string[];
  stats: {
    byteSize: number;
    nodes: number;
    meshes: number;
    triangles: number;
    joints: number;
    shapes: number;
    textures: number;
  };
}

export interface GlbValidationOptions {
  /**
   * When true, intra-mesh 3D triangle-triangle intersections fail validation (`errors`)
   * instead of emitting `warnings`.
   */
  failOnSelfIntersection?: boolean;
}

interface ExtractedValidationTri {
  triIdx: number;
  ax: number;
  ay: number;
  az: number;
  bx: number;
  by: number;
  bz: number;
  cx: number;
  cy: number;
  cz: number;
  unx: number;
  uny: number;
  unz: number;
  planeD: number;
  minX: number;
  minY: number;
  minZ: number;
  maxX: number;
  maxY: number;
  maxZ: number;
  k0: string;
  k1: string;
  k2: string;
}

function edgeStrictlyPiercesTri(
  px: number,
  py: number,
  pz: number,
  qx: number,
  qy: number,
  qz: number,
  tri: ExtractedValidationTri,
  planeEps: number,
  baryMargin: number,
): boolean {
  const dp = px * tri.unx + py * tri.uny + pz * tri.unz - tri.planeD;
  const dq = qx * tri.unx + qy * tri.uny + qz * tri.unz - tri.planeD;
  if (Math.abs(dp) <= planeEps || Math.abs(dq) <= planeEps || dp * dq >= 0) {
    return false;
  }
  const t = dp / (dp - dq);
  const ix = px + (qx - px) * t;
  const iy = py + (qy - py) * t;
  const iz = pz + (qz - pz) * t;

  const v0x = tri.bx - tri.ax;
  const v0y = tri.by - tri.ay;
  const v0z = tri.bz - tri.az;
  const v1x = tri.cx - tri.ax;
  const v1y = tri.cy - tri.ay;
  const v1z = tri.cz - tri.az;
  const v2x = ix - tri.ax;
  const v2y = iy - tri.ay;
  const v2z = iz - tri.az;

  const d00 = v0x * v0x + v0y * v0y + v0z * v0z;
  const d01 = v0x * v1x + v0y * v1y + v0z * v1z;
  const d11 = v1x * v1x + v1y * v1y + v1z * v1z;
  const d20 = v2x * v0x + v2y * v0y + v2z * v0z;
  const d21 = v2x * v1x + v2y * v1y + v2z * v1z;
  const denom = d00 * d11 - d01 * d01;
  if (Math.abs(denom) <= 1e-20) return false;

  const invDenom = 1.0 / denom;
  const v = (d11 * d20 - d01 * d21) * invDenom;
  const w = (d00 * d21 - d01 * d20) * invDenom;
  const u = 1.0 - v - w;
  return u > baryMargin && v > baryMargin && w > baryMargin;
}

function anyEdgePiercesTri(
  src: ExtractedValidationTri,
  dst: ExtractedValidationTri,
  planeEps: number,
  baryMargin: number,
): boolean {
  return (
    edgeStrictlyPiercesTri(src.ax, src.ay, src.az, src.bx, src.by, src.bz, dst, planeEps, baryMargin) ||
    edgeStrictlyPiercesTri(src.bx, src.by, src.bz, src.cx, src.cy, src.cz, dst, planeEps, baryMargin) ||
    edgeStrictlyPiercesTri(src.cx, src.cy, src.cz, src.ax, src.ay, src.az, dst, planeEps, baryMargin)
  );
}

function trianglesProperlySelfIntersect(
  a: ExtractedValidationTri,
  b: ExtractedValidationTri,
  planeEps: number,
): boolean {
  if (
    a.maxX < b.minX - planeEps ||
    a.minX > b.maxX + planeEps ||
    a.maxY < b.minY - planeEps ||
    a.minY > b.maxY + planeEps ||
    a.maxZ < b.minZ - planeEps ||
    a.minZ > b.maxZ + planeEps
  ) {
    return false;
  }
  if (
    a.k0 === b.k0 ||
    a.k0 === b.k1 ||
    a.k0 === b.k2 ||
    a.k1 === b.k0 ||
    a.k1 === b.k1 ||
    a.k1 === b.k2 ||
    a.k2 === b.k0 ||
    a.k2 === b.k1 ||
    a.k2 === b.k2
  ) {
    return false;
  }
  if (anyEdgePiercesTri(a, b, planeEps, 1e-4) || anyEdgePiercesTri(b, a, planeEps, 1e-4)) {
    return true;
  }
  return anyEdgePiercesTri(a, b, planeEps, -1e-5) && anyEdgePiercesTri(b, a, planeEps, -1e-5);
}

/**
 * Khronos glTF 2.0 + KHR_physics_rigid_bodies + KHR_implicit_shapes binary validator.
 * Includes mesh integrity and single-parent assembly checks for CAD interchange.
 */
export function validateGlbBinary(
  buffer: ArrayBuffer | ArrayBufferView,
  options?: GlbValidationOptions,
): GlbValidationReport {
  const errors: string[] = [];
  const warnings: string[] = [];

  const stats = {
    byteSize: buffer.byteLength,
    nodes: 0,
    meshes: 0,
    triangles: 0,
    joints: 0,
    shapes: 0,
    textures: 0,
  };

  let gltf: GltfRootJson;
  let binBytes: Uint8Array | undefined;
  try {
    const chunks = readGlbChunks(buffer);
    binBytes = chunks.binBytes;
    const khrResult = validateDocument(chunks.gltf, chunks.binChunkLength, chunks.issues);
    errors.push(...khrResult.issues);
    gltf = khrResult.gltf as GltfRootJson;
  } catch (e) {
    return {
      valid: false,
      errors: [e instanceof Error ? e.message : String(e)],
      warnings,
      stats,
    };
  }

  const nodes = gltf.nodes ?? [];
  const meshes = gltf.meshes ?? [];
  const accessors = gltf.accessors ?? [];
  const bufferViews = gltf.bufferViews ?? [];
  const implicitExt = gltf.extensions?.KHR_implicit_shapes as { shapes?: unknown[] } | undefined;
  const physExt = gltf.extensions?.KHR_physics_rigid_bodies as { physicsJoints?: unknown[] } | undefined;

  stats.nodes = nodes.length;
  stats.meshes = meshes.length;
  stats.textures = (gltf.textures ?? []).length;
  stats.shapes = implicitExt?.shapes?.length ?? 0;
  stats.joints = physExt?.physicsJoints?.length ?? 0;

  // Validate mesh primitives, accessors, triangles, unit normals, duplicate faces, and self-intersections
  let nonUnitNormalCount = 0;
  let nanVertexCount = 0;
  let outOfBoundsIndexCount = 0;
  let degenerateTriCount = 0;
  let duplicateTriCount = 0;
  let selfIntersectingPairCount = 0;
  const degenerateDetails: string[] = [];
  const duplicateDetails: string[] = [];
  const selfIntersectDetails: string[] = [];

  for (let mIdx = 0; mIdx < meshes.length; mIdx++) {
    const mesh = meshes[mIdx]!;
    const meshLabel = `Mesh[${mIdx}] "${mesh.name ?? "unnamed"}"`;
    for (let pIdx = 0; pIdx < mesh.primitives.length; pIdx++) {
      const prim = mesh.primitives[pIdx]!;
      if (prim.mode !== undefined && prim.mode !== 4) continue;
      const posIdx = prim.attributes.POSITION;
      const normIdx = prim.attributes.NORMAL;
      if (posIdx === undefined) {
        errors.push(`${meshLabel} prim[${pIdx}] missing POSITION attribute`);
        continue;
      }
      const posAcc = accessors[posIdx];
      if (!posAcc) {
        errors.push(`Out-of-bounds POSITION accessor ${posIdx}`);
        continue;
      }
      if (posAcc.componentType !== 5126 || posAcc.type !== "VEC3") {
        errors.push(
          `${meshLabel} prim[${pIdx}] POSITION accessor ${posIdx} must be VEC3 FLOAT (5126), got ${posAcc.type}/${posAcc.componentType}`,
        );
        continue;
      }

      if (prim.indices !== undefined) {
        const idxAcc = accessors[prim.indices];
        if (!idxAcc) {
          errors.push(`Out-of-bounds indices accessor ${prim.indices}`);
          continue;
        }
        if (
          idxAcc.componentType !== 5121 &&
          idxAcc.componentType !== 5123 &&
          idxAcc.componentType !== 5125
        ) {
          errors.push(
            `${meshLabel} prim[${pIdx}] indices accessor ${prim.indices} has invalid componentType ${idxAcc.componentType}`,
          );
          continue;
        }
        stats.triangles += Math.floor(idxAcc.count / 3);
      } else {
        stats.triangles += Math.floor(posAcc.count / 3);
      }

      if (binBytes && posAcc.bufferView !== undefined) {
        const bv = bufferViews[posAcc.bufferView];
        if (!bv) {
          errors.push(`Out-of-bounds bufferView ${posAcc.bufferView} on POSITION accessor ${posIdx}`);
          continue;
        }
        const byteOff = (bv.byteOffset ?? 0) + (posAcc.byteOffset ?? 0);
        const stride = bv.byteStride ?? 12;
        const dv = new DataView(binBytes.buffer, binBytes.byteOffset, binBytes.byteLength);

        let minX = Infinity;
        let minY = Infinity;
        let minZ = Infinity;
        let maxX = -Infinity;
        let maxY = -Infinity;
        let maxZ = -Infinity;

        for (let i = 0; i < posAcc.count; i++) {
          const o = byteOff + i * stride;
          if (o + 12 > binBytes.byteLength) {
            errors.push(`POSITION accessor ${posIdx} exceeds BIN chunk bounds`);
            break;
          }
          const x = dv.getFloat32(o, true);
          const y = dv.getFloat32(o + 4, true);
          const z = dv.getFloat32(o + 8, true);
          if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
            nanVertexCount++;
          } else {
            if (x < minX) minX = x;
            if (y < minY) minY = y;
            if (z < minZ) minZ = z;
            if (x > maxX) maxX = x;
            if (y > maxY) maxY = y;
            if (z > maxZ) maxZ = z;
          }
        }

        const hasValidBounds = Number.isFinite(minX) && Number.isFinite(maxX);
        const diagSq = hasValidBounds
          ? (maxX - minX) ** 2 + (maxY - minY) ** 2 + (maxZ - minZ) ** 2
          : 1.0;
        const diag = Math.sqrt(Math.max(1e-12, diagSq));
        const areaTwiceEps = Math.max(1e-12, diagSq * 1e-11);
        const quantScale = 1.0 / Math.max(1e-7, diag * 1e-5);
        const planeEps = Math.max(1e-7, diag * 1e-5);

        const seenOrientedFaceKeys = new Set<string>();
        const seenUnorientedFaceKeys = new Set<string>();
        const extractedTris: ExtractedValidationTri[] = [];

        const quantKey = (x: number, y: number, z: number): string =>
          `${Math.round(x * quantScale)},${Math.round(y * quantScale)},${Math.round(z * quantScale)}`;

        const checkTri = (triIdx: number, i0: number, i1: number, i2: number): void => {
          if (
            i0 < 0 ||
            i1 < 0 ||
            i2 < 0 ||
            i0 >= posAcc.count ||
            i1 >= posAcc.count ||
            i2 >= posAcc.count
          ) {
            outOfBoundsIndexCount++;
            return;
          }
          if (i0 === i1 || i1 === i2 || i2 === i0) {
            degenerateTriCount++;
            if (degenerateDetails.length < 4) {
              degenerateDetails.push(
                `${meshLabel} prim[${pIdx}] tri[${triIdx}] repeated index (${i0},${i1},${i2})`,
              );
            }
            return;
          }
          const o0 = byteOff + i0 * stride;
          const o1 = byteOff + i1 * stride;
          const o2 = byteOff + i2 * stride;
          if (
            o0 + 12 > binBytes!.byteLength ||
            o1 + 12 > binBytes!.byteLength ||
            o2 + 12 > binBytes!.byteLength
          ) {
            outOfBoundsIndexCount++;
            return;
          }
          const ax = dv.getFloat32(o0, true);
          const ay = dv.getFloat32(o0 + 4, true);
          const az = dv.getFloat32(o0 + 8, true);
          const bx = dv.getFloat32(o1, true);
          const by = dv.getFloat32(o1 + 4, true);
          const bz = dv.getFloat32(o1 + 8, true);
          const cx = dv.getFloat32(o2, true);
          const cy = dv.getFloat32(o2 + 4, true);
          const cz = dv.getFloat32(o2 + 8, true);

          const e1x = bx - ax;
          const e1y = by - ay;
          const e1z = bz - az;
          const e2x = cx - ax;
          const e2y = cy - ay;
          const e2z = cz - az;

          const nx = e1y * e2z - e1z * e2y;
          const ny = e1z * e2x - e1x * e2z;
          const nz = e1x * e2y - e1y * e2x;
          const crossLen = Math.sqrt(nx * nx + ny * ny + nz * nz);
          if (!Number.isFinite(crossLen) || crossLen <= areaTwiceEps) {
            degenerateTriCount++;
            if (degenerateDetails.length < 4) {
              degenerateDetails.push(`${meshLabel} prim[${pIdx}] tri[${triIdx}] zero area`);
            }
            return;
          }

          const k0 = quantKey(ax, ay, az);
          const k1 = quantKey(bx, by, bz);
          const k2 = quantKey(cx, cy, cz);

          const orientedKey =
            k0 <= k1 && k0 <= k2
              ? `${k0}|${k1}|${k2}`
              : k1 <= k0 && k1 <= k2
                ? `${k1}|${k2}|${k0}`
                : `${k2}|${k0}|${k1}`;
          const sorted = [k0, k1, k2].sort();
          const unorientedKey = `${sorted[0]}|${sorted[1]}|${sorted[2]}`;

          if (seenOrientedFaceKeys.has(orientedKey)) {
            duplicateTriCount++;
            if (duplicateDetails.length < 4) {
              duplicateDetails.push(`${meshLabel} prim[${pIdx}] tri[${triIdx}] duplicate coincident face`);
            }
            return;
          }
          seenOrientedFaceKeys.add(orientedKey);

          if (seenUnorientedFaceKeys.has(unorientedKey) && options?.failOnSelfIntersection) {
            duplicateTriCount++;
            if (duplicateDetails.length < 4) {
              duplicateDetails.push(`${meshLabel} prim[${pIdx}] tri[${triIdx}] opposite-winding coincident face`);
            }
            return;
          }
          seenUnorientedFaceKeys.add(unorientedKey);

          const invCross = 1.0 / crossLen;
          const unx = nx * invCross;
          const uny = ny * invCross;
          const unz = nz * invCross;
          extractedTris.push({
            triIdx,
            ax,
            ay,
            az,
            bx,
            by,
            bz,
            cx,
            cy,
            cz,
            unx,
            uny,
            unz,
            planeD: unx * ax + uny * ay + unz * az,
            minX: Math.min(ax, bx, cx),
            minY: Math.min(ay, by, cy),
            minZ: Math.min(az, bz, cz),
            maxX: Math.max(ax, bx, cx),
            maxY: Math.max(ay, by, cy),
            maxZ: Math.max(az, bz, cz),
            k0,
            k1,
            k2,
          });
        };

        if (prim.indices !== undefined) {
          const idxAcc = accessors[prim.indices];
          if (idxAcc && idxAcc.bufferView !== undefined) {
            const ibv = bufferViews[idxAcc.bufferView];
            if (ibv) {
              const iByteOff = (ibv.byteOffset ?? 0) + (idxAcc.byteOffset ?? 0);
              const elemBytes =
                idxAcc.componentType === 5121 ? 1 : idxAcc.componentType === 5123 ? 2 : 4;
              const iStride = ibv.byteStride ?? elemBytes;
              const readIdx = (k: number): number => {
                const io = iByteOff + k * iStride;
                if (io + elemBytes > binBytes!.byteLength) return -1;
                if (idxAcc.componentType === 5121) return dv.getUint8(io);
                if (idxAcc.componentType === 5123) return dv.getUint16(io, true);
                return dv.getUint32(io, true);
              };
              const triTotal = Math.floor(idxAcc.count / 3);
              for (let t = 0; t < triTotal; t++) {
                checkTri(t, readIdx(t * 3), readIdx(t * 3 + 1), readIdx(t * 3 + 2));
              }
            }
          }
        } else {
          const triTotal = Math.floor(posAcc.count / 3);
          for (let t = 0; t < triTotal; t++) {
            checkTri(t, t * 3, t * 3 + 1, t * 3 + 2);
          }
        }

        if (hasValidBounds && extractedTris.length >= 2 && extractedTris.length <= 12000) {
          const G = 12;
          const spanX = Math.max(1e-6, maxX - minX);
          const spanY = Math.max(1e-6, maxY - minY);
          const spanZ = Math.max(1e-6, maxZ - minZ);
          const buckets = new Map<number, number[]>();

          const clampCell = (v: number, lo: number, span: number): number =>
            Math.max(0, Math.min(G - 1, Math.floor(((v - lo) / span) * G)));

          for (let idx = 0; idx < extractedTris.length; idx++) {
            const tr = extractedTris[idx]!;
            const x0 = clampCell(tr.minX, minX, spanX);
            const x1 = clampCell(tr.maxX, minX, spanX);
            const y0 = clampCell(tr.minY, minY, spanY);
            const y1 = clampCell(tr.maxY, minY, spanY);
            const z0 = clampCell(tr.minZ, minZ, spanZ);
            const z1 = clampCell(tr.maxZ, minZ, spanZ);
            for (let gx = x0; gx <= x1; gx++) {
              for (let gy = y0; gy <= y1; gy++) {
                for (let gz = z0; gz <= z1; gz++) {
                  const key = (gx * G + gy) * G + gz;
                  let list = buckets.get(key);
                  if (!list) {
                    list = [];
                    buckets.set(key, list);
                  }
                  list.push(idx);
                }
              }
            }
          }

          const nTris = extractedTris.length;
          const testedPairs = new Set<number>();
          buckets.forEach((list) => {
            if (list.length < 2) return;
            for (let i = 0; i < list.length; i++) {
              const aIdx = list[i]!;
              for (let j = i + 1; j < list.length; j++) {
                const bIdx = list[j]!;
                const lo = aIdx < bIdx ? aIdx : bIdx;
                const hi = aIdx < bIdx ? bIdx : aIdx;
                const pairKey = lo * nTris + hi;
                if (testedPairs.has(pairKey)) continue;
                testedPairs.add(pairKey);

                const triA = extractedTris[lo]!;
                const triB = extractedTris[hi]!;
                if (trianglesProperlySelfIntersect(triA, triB, planeEps)) {
                  selfIntersectingPairCount++;
                  if (selfIntersectDetails.length < 4) {
                    selfIntersectDetails.push(
                      `${meshLabel} prim[${pIdx}] tri[${triA.triIdx}]x[${triB.triIdx}]`,
                    );
                  }
                }
              }
            }
          });
        }
      }

      if (normIdx !== undefined) {
        const normAcc = accessors[normIdx];
        if (!normAcc) {
          errors.push(`Out-of-bounds NORMAL accessor ${normIdx}`);
        } else if (normAcc.componentType !== 5126 || normAcc.type !== "VEC3") {
          errors.push(
            `${meshLabel} prim[${pIdx}] NORMAL accessor ${normIdx} must be VEC3 FLOAT (5126), got ${normAcc.type}/${normAcc.componentType}`,
          );
        } else if (binBytes && normAcc.bufferView !== undefined) {
          const bv = bufferViews[normAcc.bufferView];
          if (bv) {
            const byteOff = (bv.byteOffset ?? 0) + (normAcc.byteOffset ?? 0);
            const stride = bv.byteStride ?? 12;
            const dv = new DataView(binBytes.buffer, binBytes.byteOffset, binBytes.byteLength);
            for (let i = 0; i < normAcc.count; i++) {
              const o = byteOff + i * stride;
              if (o + 12 > binBytes.byteLength) break;
              const nx = dv.getFloat32(o, true);
              const ny = dv.getFloat32(o + 4, true);
              const nz = dv.getFloat32(o + 8, true);
              const len = Math.sqrt(nx * nx + ny * ny + nz * nz);
              if (!Number.isFinite(len) || Math.abs(len - 1.0) > 0.02) {
                nonUnitNormalCount++;
              }
            }
          }
        }
      }

      if (prim.attributes.TEXCOORD_0 === undefined) {
        warnings.push(`${meshLabel} prim[${pIdx}] missing TEXCOORD_0`);
      }
    }
  }

  if (nanVertexCount > 0) errors.push(`${nanVertexCount} non-finite (NaN/Inf) vertex positions found`);
  if (outOfBoundsIndexCount > 0) {
    errors.push(`${outOfBoundsIndexCount} out-of-bounds triangle vertex indices found`);
  }
  if (degenerateTriCount > 0) {
    errors.push(
      `${degenerateTriCount} degenerate triangles found (${degenerateDetails.join("; ")})`,
    );
  }
  if (duplicateTriCount > 0) {
    errors.push(
      `${duplicateTriCount} duplicate coincident triangles found (${duplicateDetails.join("; ")})`,
    );
  }
  if (selfIntersectingPairCount > 0) {
    const msg = `${selfIntersectingPairCount} self-intersecting triangle pairs found (${selfIntersectDetails.join("; ")})`;
    if (options?.failOnSelfIntersection) {
      errors.push(msg);
    } else {
      warnings.push(msg);
    }
  }
  if (nonUnitNormalCount > 0) {
    errors.push(`${nonUnitNormalCount} non-unit vertex normals (|n| != 1.0) found`);
  }

  errors.push(...validateJointGraph(nodes));
  const uniqueErrors = [...new Set(errors)];

  return {
    valid: uniqueErrors.length === 0,
    errors: uniqueErrors,
    warnings,
    stats,
  };
}

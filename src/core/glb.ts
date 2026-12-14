import {
    COMBINE_MODES,
    isFiniteNum,
    isNonNegNum,
    isObj,
    isPosNum,
    type KhrCombineMode,
    type KhrImplicitShape,
    type KhrJointDriveSpec,
    type KhrJointSpec,
    KhrValidationError,
    optFiniteNum,
} from "./types.js";

/** ASCII "glTF" little-endian fourCC. */
export const GLB_MAGIC = 0x46546c67;
/** ASCII "JSON" little-endian fourCC. */
export const GLB_JSON_CHUNK = 0x4e4f534a;
/** ASCII "BIN\0" little-endian fourCC. */
export const GLB_BIN_CHUNK = 0x004e4942;

export interface RawGltfJson {
    asset?: {
        version?: string;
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
        KHR_implicit_shapes?: {
            shapes?: Array<Record<string, unknown>>;
        };
        KHR_physics_rigid_bodies?: {
            physicsMaterials?: Array<Record<string, unknown>>;
            collisionFilters?: Array<Record<string, unknown>>;
            physicsJoints?: Array<Record<string, unknown>>;
        };
        OMI_vehicle_wheel?: {
            wheels?: Array<Record<string, unknown>>;
            [k: string]: unknown;
        };
        OMI_vehicle_thruster?: {
            thrusters?: Array<Record<string, unknown>>;
            [k: string]: unknown;
        };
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
            KHR_physics_rigid_bodies?: Record<string, unknown>;
            OMI_vehicle_wheel?: { wheel?: number } | Record<string, unknown>;
            OMI_vehicle_thruster?: { thruster?: number } | Record<string, unknown>;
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
        extras?: Record<string, unknown>;
        extensions?: Record<string, unknown>;
    }>;
}

export interface KhrGlbValidationResult {
    valid: boolean;
    issues: string[];
    gltf: RawGltfJson;
}

export function validateGlbHeader(buffer: ArrayBuffer, byteOffset = 0, byteLength = buffer.byteLength - byteOffset): number {
    if (byteLength < 20)
        throw new KhrValidationError("GLB buffer shorter than 20-byte header");
    const view = new DataView(buffer, byteOffset, byteLength);
    if (view.getUint32(0, true) !== GLB_MAGIC)
        throw new KhrValidationError("Invalid GLB magic");
    if (view.getUint32(4, true) !== 2)
        throw new KhrValidationError("Unsupported glTF version");
    if (view.getUint32(8, true) !== byteLength)
        throw new KhrValidationError("GLB declared length does not match supplied byte length");
    if ((byteLength & 3) !== 0)
        throw new KhrValidationError("GLB total byte length is not 4-byte aligned");
    const jsonLen = view.getUint32(12, true);
    if (view.getUint32(16, true) !== GLB_JSON_CHUNK)
        throw new KhrValidationError("Missing GLB JSON chunk");
    if (jsonLen === 0 || (jsonLen & 3) !== 0)
        throw new KhrValidationError("GLB JSON chunk length is not 4-byte aligned");
    if (20 + jsonLen > byteLength)
        throw new KhrValidationError("Truncated GLB JSON chunk");
    return jsonLen;
}

export function parseGlbJson(buffer: ArrayBuffer): RawGltfJson {
    const jsonLen = validateGlbHeader(buffer);
    try {
        const parsed = JSON.parse(new TextDecoder().decode(new Uint8Array(buffer, 20, jsonLen)));
        if (!isObj(parsed))
            throw new KhrValidationError("GLB JSON root must be an object");
        return parsed as RawGltfJson;
    }
    catch (err) {
        if (err instanceof KhrValidationError)
            throw err;
        throw new KhrValidationError("Malformed GLB JSON chunk");
    }
}

export function decodeShape(raw: Record<string, unknown>, idx: number): KhrImplicitShape {
    if (!isObj(raw))
        throw new KhrValidationError(`KHR_implicit_shapes[${idx}] must be an object`);
    const type = raw.type;
    if (type === "box") {
        if (raw.box !== undefined && !isObj(raw.box))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid box`);
        const box = isObj(raw.box) ? raw.box : {};
        const size = box.size === undefined ? [1, 1, 1] : box.size;
        if (!Array.isArray(size) || size.length !== 3 || !size.every(isPosNum)) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid box.size`);
        }
        return { type: "box", size: [size[0], size[1], size[2]] };
    }
    if (type === "sphere") {
        if (raw.sphere !== undefined && !isObj(raw.sphere))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid sphere`);
        const sphere = isObj(raw.sphere) ? raw.sphere : {};
        const radius = sphere.radius === undefined ? 0.5 : sphere.radius;
        if (!isPosNum(radius))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid sphere.radius`);
        return { type: "sphere", radius };
    }
    if (type === "cylinder" || type === "capsule") {
        if (raw[type] !== undefined && !isObj(raw[type]))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}`);
        const g = isObj(raw[type]) ? (raw[type] as Record<string, unknown>) : {};
        const height = g.height === undefined ? (type === "cylinder" ? 2.0 : 1.0) : g.height;
        if (!isPosNum(height))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.height`);
        const radiusTop = g.radiusTop === undefined ? 0.5 : g.radiusTop;
        const radiusBottom = g.radiusBottom === undefined ? 0.5 : g.radiusBottom;
        if (!isPosNum(radiusTop))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.radiusTop`);
        if (!isPosNum(radiusBottom))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid ${type}.radiusBottom`);
        if (Math.abs(radiusTop - radiusBottom) > 1e-6) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] tapered ${type} (${radiusTop} !== ${radiusBottom}) is unsupported`);
        }
        return { type, height, radiusTop, radiusBottom };
    }
    if (type === "plane") {
        if (raw.plane !== undefined && !isObj(raw.plane))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane`);
        const plane = isObj(raw.plane) ? raw.plane : {};
        const sizeX = plane.sizeX === undefined ? 0 : plane.sizeX;
        const sizeZ = plane.sizeZ === undefined ? 0 : plane.sizeZ;
        const doubleSided = plane.doubleSided === undefined ? false : plane.doubleSided;
        if (!isNonNegNum(sizeX))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.sizeX`);
        if (!isNonNegNum(sizeZ))
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.sizeZ`);
        if ((sizeX === 0) !== (sizeZ === 0)) {
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] half-infinite plane (${sizeX}, ${sizeZ}) is invalid; both sizeX and sizeZ must be 0 or both > 0`);
        }
        if (typeof doubleSided !== "boolean")
            throw new KhrValidationError(`KHR_implicit_shapes[${idx}] invalid plane.doubleSided`);
        return { type: "plane", sizeX, sizeZ, doubleSided };
    }
    throw new KhrValidationError(`KHR_implicit_shapes[${idx}] unsupported shape type "${String(type)}"`);
}

function optCombineMode(v: unknown, label: string): KhrCombineMode | undefined {
    if (v === undefined)
        return undefined;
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
    if (idx === undefined)
        return {};
    if (typeof idx !== "number" || !Number.isInteger(idx) || idx < 0 || idx >= rawMaterials.length) {
        throw new KhrValidationError(`Node "${ownerName}" references out-of-bounds physicsMaterial ${String(idx)}`);
    }
    const mat = rawMaterials[idx];
    if (!isObj(mat))
        throw new KhrValidationError(`Invalid physicsMaterials[${idx}] on "${ownerName}"`);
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

export function decodeCollisionGroups(rawFilters: Array<Record<string, unknown>>): number[] {
    const collisionSystemIds = new Map<string, number>([["default", 0]]);
    let nextCollisionBit = 1;
    const bitFor = (sys: string): number => {
        const hit = collisionSystemIds.get(sys);
        if (hit !== undefined)
            return hit;
        if (nextCollisionBit > 15) {
            throw new KhrValidationError(`Exceeded Rapier 16-group limit for collisionSystem "${sys}"`);
        }
        const b = nextCollisionBit++;
        collisionSystemIds.set(sys, b);
        return b;
    };
    const maskFor = (arr: unknown, label: string): number => {
        if (arr === undefined)
            return 0;
        if (!Array.isArray(arr))
            throw new KhrValidationError(`collisionFilter.${label} must be an array`);
        let mask = 0;
        for (const s of arr) {
            if (typeof s !== "string" || s.length === 0) {
                throw new KhrValidationError(`collisionFilter.${label} has invalid system`);
            }
            mask |= 1 << bitFor(s);
        }
        return mask;
    };
    return rawFilters.map((f, idx) => {
        if (!isObj(f))
            throw new KhrValidationError(`collisionFilters[${idx}] must be an object`);
        if (f.collideWithSystems !== undefined && f.notCollideWithSystems !== undefined) {
            throw new KhrValidationError(`collisionFilters[${idx}] cannot specify both collideWithSystems and notCollideWithSystems`);
        }
        const membership = f.collisionSystems === undefined ? 1 : maskFor(f.collisionSystems, "collisionSystems");
        const filter = f.collideWithSystems === undefined
            ? 0xffff & ~maskFor(f.notCollideWithSystems, "notCollideWithSystems")
            : maskFor(f.collideWithSystems, "collideWithSystems");
        return ((membership & 0xffff) << 16) | (filter & 0xffff);
    });
}

const axisVector = (axis: 0 | 1 | 2): [number, number, number] => (axis === 0 ? [1, 0, 0] : axis === 1 ? [0, 1, 0] : [0, 0, 1]);

export function decodeJointDrives(rawDrives: unknown[], jointIdx: number, nodeName: string): KhrJointDriveSpec[] {
    return rawDrives.map((d, i) => {
        const label = `physicsJoints[${jointIdx}].drives[${i}] on "${nodeName}"`;
        if (!isObj(d))
            throw new KhrValidationError(`${label} must be an object`);
        if (d.mode !== "force" && d.mode !== "acceleration")
            throw new KhrValidationError(`${label} missing valid drive.mode`);
        if (d.axis !== 0 && d.axis !== 1 && d.axis !== 2)
            throw new KhrValidationError(`${label} missing valid drive.axis (0|1|2)`);
        if (d.type !== undefined && d.type !== "linear" && d.type !== "angular")
            throw new KhrValidationError(`${label} invalid drive.type`);
        const positionTarget = optFiniteNum(d.positionTarget, `${label} drive.positionTarget`);
        const velocityTarget = optFiniteNum(d.velocityTarget, `${label} drive.velocityTarget`);
        if (positionTarget === undefined && velocityTarget === undefined) {
            throw new KhrValidationError(`${label} requires finite drive.positionTarget or drive.velocityTarget`);
        }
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
    kind: KhrJointSpec["kind"];
    axis: [number, number, number];
    limits: [number, number] | null;
    limitStiffness?: number;
    limitDamping?: number;
    drives: KhrJointDriveSpec[];
}

export function decodeJointConstraints(
    raw: unknown,
    jointIdx: number,
    nodeName: string,
): DecodedJointConstraints {
    if (!isObj(raw))
        throw new KhrValidationError(`physicsJoints[${jointIdx}] out of bounds for "${nodeName}"`);
    if (raw.limits !== undefined && !Array.isArray(raw.limits))
        throw new KhrValidationError(`physicsJoints[${jointIdx}].limits on "${nodeName}" must be an array`);
    if (raw.drives !== undefined && !Array.isArray(raw.drives))
        throw new KhrValidationError(`physicsJoints[${jointIdx}].drives on "${nodeName}" must be an array`);

    const rawLimits = (raw.limits ?? []) as unknown[];
    const rawDrives = (raw.drives ?? []) as unknown[];
    const lin: [AxisState, AxisState, AxisState] = ["unlimited", "unlimited", "unlimited"];
    const ang: [AxisState, AxisState, AxisState] = ["unlimited", "unlimited", "unlimited"];
    const linGain: [LimitGain, LimitGain, LimitGain] = [undefined, undefined, undefined];
    const angGain: [LimitGain, LimitGain, LimitGain] = [undefined, undefined, undefined];

    const applyAxes = (axesRaw: unknown, lim: Record<string, unknown>, state: AxisState[], gains: LimitGain[]): void => {
        if (axesRaw === undefined)
            return;
        if (!Array.isArray(axesRaw))
            throw new KhrValidationError(`physicsJoints[${jointIdx}].limits axes on "${nodeName}" must be an array`);
        const axes = axesRaw.map((ax) => {
            if (ax !== 0 && ax !== 1 && ax !== 2)
                throw new KhrValidationError(`physicsJoints[${jointIdx}].limits invalid axis ${String(ax)} on "${nodeName}"`);
            return ax;
        });
        const min = optFiniteNum(lim.min, `physicsJoints[${jointIdx}] limit.min on "${nodeName}"`);
        const max = optFiniteNum(lim.max, `physicsJoints[${jointIdx}] limit.max on "${nodeName}"`);
        if ((lim.min !== undefined || lim.max !== undefined) && (min === undefined || max === undefined)) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}].limits on "${nodeName}" must specify both min and max`);
        }
        if (min !== undefined && max !== undefined && min > max) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}] limit.min > limit.max on "${nodeName}"`);
        }
        const stiffness = optFiniteNum(lim.stiffness, `physicsJoints[${jointIdx}] limit.stiffness on "${nodeName}"`, true);
        const damping = optFiniteNum(lim.damping, `physicsJoints[${jointIdx}] limit.damping on "${nodeName}"`, true);
        const locked = min !== undefined && max !== undefined && max - min <= 1e-6;
        if (!locked && axes.length > 1) {
            throw new KhrValidationError(`physicsJoints[${jointIdx}] coupled multi-axis limit on "${nodeName}" is unsupported`);
        }
        for (const ax of axes) {
            state[ax] = locked ? "locked" : (min !== undefined && max !== undefined ? [min, max] : "unlimited");
            if (!locked && (stiffness !== undefined || damping !== undefined)) {
                gains[ax] = {
                    ...(stiffness === undefined ? {} : { stiffness }),
                    ...(damping === undefined ? {} : { damping }),
                };
            }
        }
    };

    for (const lim of rawLimits) {
        if (!isObj(lim))
            throw new KhrValidationError(`physicsJoints[${jointIdx}].limits entry on "${nodeName}" must be an object`);
        applyAxes(lim.linearAxes, lim, lin, linGain);
        applyAxes(lim.angularAxes, lim, ang, angGain);
    }

    const freeLin = ([0, 1, 2] as const).filter((ax) => lin[ax] !== "locked");
    const freeAng = ([0, 1, 2] as const).filter((ax) => ang[ax] !== "locked");
    let kind: KhrJointSpec["kind"];
    let axis: [number, number, number] = [0, 1, 0];
    let limits: [number, number] | null = null;
    let gain: LimitGain;

    if (freeLin.length === 0 && freeAng.length === 0) {
        kind = "fixed";
    }
    else if (freeLin.length === 0 && freeAng.length === 1) {
        kind = "revolute";
        axis = axisVector(freeAng[0]);
        const s = ang[freeAng[0]];
        limits = Array.isArray(s) ? s : null;
        gain = angGain[freeAng[0]];
    }
    else if (freeAng.length === 0 && freeLin.length === 1) {
        kind = "prismatic";
        axis = axisVector(freeLin[0]);
        const s = lin[freeLin[0]];
        limits = Array.isArray(s) ? s : null;
        gain = linGain[freeLin[0]];
    }
    else {
        throw new KhrValidationError(`physicsJoints[${jointIdx}] unsupported DOF (${freeLin.length} lin, ${freeAng.length} ang) on "${nodeName}"`);
    }

    const drives = decodeJointDrives(rawDrives, jointIdx, nodeName);
    if (kind === "fixed" && drives.length > 0)
        throw new KhrValidationError(`physicsJoints[${jointIdx}] fixed joint on "${nodeName}" cannot define drives`);
    if (kind !== "fixed") {
        const expectedType = kind === "revolute" ? "angular" : "linear";
        const expectedAxis = kind === "revolute" ? freeAng[0] : freeLin[0];
        for (const drive of drives) {
            if (drive.type !== undefined && drive.type !== expectedType)
                throw new KhrValidationError(`physicsJoints[${jointIdx}] drive.type on "${nodeName}" must be "${expectedType}"`);
            if (drive.axis !== expectedAxis)
                throw new KhrValidationError(`physicsJoints[${jointIdx}] drive.axis on "${nodeName}" must match joint axis ${expectedAxis}`);
        }
    }
    if (
        isObj(raw.extras) &&
        Array.isArray(raw.extras.jointAxis) &&
        raw.extras.jointAxis.length === 3 &&
        raw.extras.jointAxis.every(isFiniteNum)
    ) {
        const [jx, jy, jz] = raw.extras.jointAxis as [number, number, number];
        const jLen = Math.hypot(jx, jy, jz);
        if (jLen > 1e-8)
            axis = [jx / jLen, jy / jLen, jz / jLen];
    }

    return {
        kind,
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
): { kind: "implicit"; shape: number } | { kind: "mesh"; node?: number; mesh?: number; convexHull: boolean } {
    if (!isObj(geo))
        throw new KhrValidationError(`Node "${ownerName}" is missing ${label}.geometry object`);
    const hasShape = geo.shape !== undefined;
    const hasMeshRef = geo.node !== undefined || geo.mesh !== undefined;
    if (hasShape && (hasMeshRef || geo.convexHull !== undefined)) {
        throw new KhrValidationError(`Node "${ownerName}" ${label}.geometry cannot mix implicit shape with mesh collider fields`);
    }
    if (hasShape) {
        if (typeof geo.shape !== "number" || !Number.isInteger(geo.shape) || geo.shape < 0 || geo.shape >= shapesCount) {
            throw new KhrValidationError(`Node "${ownerName}" references missing ${label}.geometry.shape ${String(geo.shape)}`);
        }
        return { kind: "implicit", shape: geo.shape };
    }
    if (hasMeshRef) {
        if (geo.convexHull !== undefined && typeof geo.convexHull !== "boolean") {
            throw new KhrValidationError(`Node "${ownerName}" has non-boolean ${label}.geometry.convexHull`);
        }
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
        return { kind: "mesh", node, mesh, convexHull: Boolean(geo.convexHull) };
    }
    throw new KhrValidationError(`Node "${ownerName}" ${label}.geometry must specify shape, node, or mesh`);
}

export type KhrTriggerDefRef =
    | { kind: "geometry"; geometry: ReturnType<typeof validateColliderGeometryRef>; collisionFilter?: number }
    | { kind: "compound"; nodes: number[] };

/**
 * Validates a node's `KHR_physics_rigid_bodies.trigger` against the spec schema: exactly one of `geometry`
 * or `nodes`; `nodes` is a non-empty set of descendant nodes that themselves carry a `trigger`;
 * a compound trigger may not carry `collisionFilter`.
 */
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
    if (!isObj(trig))
        throw new KhrValidationError(`Node "${ownerName}" has invalid trigger (expected object)`);
    const hasGeometry = trig.geometry !== undefined;
    const hasNodes = trig.nodes !== undefined;
    if (hasGeometry === hasNodes)
        throw new KhrValidationError(`Node "${ownerName}" trigger must specify exactly one of geometry or nodes`);
    if (hasNodes) {
        if (trig.collisionFilter !== undefined)
            throw new KhrValidationError(`Node "${ownerName}" compound trigger cannot specify collisionFilter`);
        if (!Array.isArray(trig.nodes) || trig.nodes.length === 0)
            throw new KhrValidationError(`Node "${ownerName}" trigger.nodes must be a non-empty array`);
        const seen = new Set<number>();
        for (const n of trig.nodes) {
            if (typeof n !== "number" || !Number.isInteger(n) || n < 0 || n >= rawNodes.length)
                throw new KhrValidationError(`Node "${ownerName}" has out-of-bounds trigger.nodes entry ${String(n)}`);
            if (seen.has(n))
                throw new KhrValidationError(`Node "${ownerName}" trigger.nodes repeats node ${n}`);
            seen.add(n);
            let p = parentIdx[n];
            while (p !== -1 && p !== nodeIdx)
                p = parentIdx[p];
            if (p !== nodeIdx)
                throw new KhrValidationError(`Node "${ownerName}" trigger.nodes entry ${n} is not a descendant`);
            const member = rawNodes[n];
            const memberPhys = isObj(member) && isObj(member.extensions) ? member.extensions.KHR_physics_rigid_bodies : undefined;
            if (!isObj(memberPhys) || memberPhys.trigger === undefined)
                throw new KhrValidationError(`Node "${ownerName}" trigger.nodes entry ${n} has no trigger property`);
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
        if (typeof f !== "number" || !Number.isInteger(f) || f < 0 || f >= filtersCount)
            throw new KhrValidationError(`Node "${ownerName}" trigger references out-of-bounds collisionFilter ${String(f)}`);
        return { kind: "geometry", geometry, collisionFilter: f };
    }
    return { kind: "geometry", geometry };
}

function validateOmiWheelEntry(raw: unknown, label: string): void {
    if (!isObj(raw))
        throw new KhrValidationError(`${label} must be an object`);
    if (!isPosNum(raw.radius))
        throw new KhrValidationError(`${label} is missing positive finite radius`);
    if (!isPosNum(raw.width))
        throw new KhrValidationError(`${label} is missing positive finite width`);
    for (const key of ["maxForce", "maxSteeringAngle", "suspensionStiffness", "suspensionDampingCompression", "suspensionDampingRebound", "suspensionTravel"] as const) {
        optFiniteNum(raw[key], `${label}.${key}`, true);
    }
    const csr = optFiniteNum(raw.currentSteeringRatio, `${label}.currentSteeringRatio`);
    if (csr !== undefined && (csr < -1 || csr > 1)) {
        throw new KhrValidationError(`${label}.currentSteeringRatio must be within [-1, 1]`);
    }
    for (const key of ["steering", "propulsion"] as const) {
        const v = raw[key];
        if (v !== undefined && typeof v !== "boolean" && !isNonNegNum(v)) {
            throw new KhrValidationError(`${label} has invalid ${key}`);
        }
    }
}

function validateOmiThrusterEntry(raw: unknown, label: string): void {
    if (!isObj(raw))
        throw new KhrValidationError(`${label} must be an object`);
    if (!isPosNum(raw.maxForce))
        throw new KhrValidationError(`${label} is missing positive finite maxForce`);
    optFiniteNum(raw.maxGimbalAngle, `${label}.maxGimbalAngle`, true);
}

function isVec3Num(v: unknown): boolean {
    return Array.isArray(v) && v.length === 3 && v.every(isFiniteNum);
}

function isUnitQuatNum(v: unknown): boolean {
    if (!Array.isArray(v) || v.length !== 4 || !v.every(isFiniteNum))
        return false;
    return Math.hypot(v[0], v[1], v[2], v[3]) > 1e-6;
}

function validateRawMotion(motion: unknown, label: string): void {
    if (!isObj(motion))
        throw new KhrValidationError(`Node "${label}" has invalid motion`);
    if (motion.isKinematic !== undefined && typeof motion.isKinematic !== "boolean")
        throw new KhrValidationError(`Node "${label}" has non-boolean motion.isKinematic`);
    const isKinematic = Boolean(motion.isKinematic);
    if (!isKinematic) {
        if (!isPosNum(motion.mass))
            throw new KhrValidationError(`Dynamic node "${label}" is missing positive finite motion.mass`);
    }
    else if (motion.mass !== undefined && !isNonNegNum(motion.mass)) {
        throw new KhrValidationError(`Kinematic node "${label}" has invalid motion.mass`);
    }
    if (motion.centerOfMass !== undefined && !isVec3Num(motion.centerOfMass))
        throw new KhrValidationError(`Node "${label}" has invalid motion.centerOfMass`);
    if (motion.inertiaOrientation !== undefined && !isUnitQuatNum(motion.inertiaOrientation))
        throw new KhrValidationError(`Node "${label}" has invalid motion.inertiaOrientation`);
    if (motion.inertiaDiagonal !== undefined) {
        if (!isVec3Num(motion.inertiaDiagonal) || (motion.inertiaDiagonal as number[]).some((n) => (isKinematic ? n < 0 : n <= 0))) {
            throw new KhrValidationError(`Node "${label}" has invalid motion.inertiaDiagonal`);
        }
    }
    if (motion.linearVelocity !== undefined && !isVec3Num(motion.linearVelocity))
        throw new KhrValidationError(`Node "${label}" has invalid motion.linearVelocity`);
    if (motion.angularVelocity !== undefined && !isVec3Num(motion.angularVelocity))
        throw new KhrValidationError(`Node "${label}" has invalid motion.angularVelocity`);
    optFiniteNum(motion.gravityFactor, `${label}.motion.gravityFactor`);
}

/** Validates GLB header, chunk alignment/framing, and KHR/OMI JSON payload structure. */
export function validateKhrGlb(source: ArrayBuffer | Uint8Array): KhrGlbValidationResult {
    const buf = source instanceof ArrayBuffer ? source : source.buffer;
    const byteOffset = source instanceof ArrayBuffer ? 0 : source.byteOffset;
    const byteLength = source.byteLength;
    const jsonLen = validateGlbHeader(buf as ArrayBuffer, byteOffset, byteLength);
    let gltf: RawGltfJson;
    try {
        const parsed = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, byteOffset + 20, jsonLen)));
        if (!isObj(parsed))
            throw new KhrValidationError("GLB JSON root must be an object");
        gltf = parsed as RawGltfJson;
    }
    catch (err) {
        if (err instanceof KhrValidationError)
            throw err;
        throw new KhrValidationError("Malformed GLB JSON chunk");
    }

    const dv = new DataView(buf, byteOffset, byteLength);
    const issues: string[] = [];
    let offset = 20 + jsonLen;
    let chunkIndex = 1;
    let binChunkLength: number | undefined;
    while (offset < byteLength) {
        if (offset + 8 > byteLength)
            throw new KhrValidationError("Truncated GLB chunk header");
        const chunkLength = dv.getUint32(offset, true);
        const chunkType = dv.getUint32(offset + 4, true);
        if ((chunkLength & 3) !== 0)
            throw new KhrValidationError(`GLB chunk[${chunkIndex}] length (${chunkLength}) is not 4-byte aligned`);
        if (offset + 8 + chunkLength > byteLength)
            throw new KhrValidationError("Truncated GLB chunk payload");
        if (chunkType === GLB_BIN_CHUNK) {
            if (binChunkLength !== undefined)
                issues.push("GLB contains duplicate BIN chunks");
            else if (chunkIndex !== 1)
                issues.push("GLB BIN chunk must immediately follow the JSON chunk");
            binChunkLength = chunkLength;
        }
        offset += 8 + chunkLength;
        chunkIndex++;
    }

    const capture = (fn: () => void): void => {
        try {
            fn();
        }
        catch (err) {
            issues.push(err instanceof Error ? err.message : String(err));
        }
    };

    const buffers = Array.isArray(gltf.buffers) ? gltf.buffers : [];
    if (gltf.buffers !== undefined && !Array.isArray(gltf.buffers)) {
        issues.push("gltf.buffers must be an array");
    }
    else if (buffers.length > 0 && isObj(buffers[0]) && buffers[0].uri === undefined) {
        if (binChunkLength === undefined) {
            issues.push("gltf.buffers[0] has no uri and GLB has no BIN chunk");
        }
        else if (typeof buffers[0].byteLength === "number" && buffers[0].byteLength > binChunkLength) {
            issues.push(`gltf.buffers[0].byteLength (${buffers[0].byteLength}) exceeds BIN chunk length (${binChunkLength})`);
        }
    }

    const bufferViews = Array.isArray(gltf.bufferViews) ? gltf.bufferViews : [];
    if (gltf.bufferViews !== undefined && !Array.isArray(gltf.bufferViews)) {
        issues.push("gltf.bufferViews must be an array");
    }
    else {
        bufferViews.forEach((bv, idx) => {
            if (!isObj(bv)) {
                issues.push(`gltf.bufferViews[${idx}] must be an object`);
                return;
            }
            if (typeof bv.buffer !== "number" || !Number.isInteger(bv.buffer) || bv.buffer < 0 || bv.buffer >= buffers.length) {
                issues.push(`gltf.bufferViews[${idx}] references out-of-bounds buffer ${String(bv.buffer)}`);
                return;
            }
            const bOffset = bv.byteOffset ?? 0;
            const bLen = bv.byteLength;
            if (!isNonNegNum(bOffset) || !isNonNegNum(bLen)) {
                issues.push(`gltf.bufferViews[${idx}] has invalid byteOffset/byteLength`);
                return;
            }
            if (bv.buffer === 0 && binChunkLength !== undefined && bOffset + bLen > binChunkLength) {
                issues.push(`gltf.bufferViews[${idx}] exceeds BIN chunk length`);
            }
        });
    }

    if (gltf.images !== undefined && !Array.isArray(gltf.images)) {
        issues.push("gltf.images must be an array");
    }
    else if (Array.isArray(gltf.images)) {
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
    if (gltf.meshes !== undefined && !Array.isArray(gltf.meshes)) {
        issues.push("gltf.meshes must be an array");
    }

    const rawNodes = Array.isArray(gltf.nodes) ? gltf.nodes : [];
    if (gltf.nodes !== undefined && !Array.isArray(gltf.nodes)) {
        issues.push("gltf.nodes must be an array");
    }

    const rawScenes = Array.isArray(gltf.scenes) ? gltf.scenes : [];
    if (gltf.scenes !== undefined && !Array.isArray(gltf.scenes)) {
        issues.push("gltf.scenes must be an array");
    }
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
                for (let anc = i; anc !== -1; anc = parentIdx[anc]) {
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

    if (gltf.extensions !== undefined && !isObj(gltf.extensions)) {
        issues.push("gltf.extensions must be an object");
        return { valid: false, issues, gltf };
    }

    const rootExt = gltf.extensions ?? {};

    let shapesCount = 0;
    if (rootExt.KHR_implicit_shapes !== undefined) {
        if (!isObj(rootExt.KHR_implicit_shapes)) {
            issues.push("KHR_implicit_shapes extension must be an object");
        }
        else if (rootExt.KHR_implicit_shapes.shapes !== undefined) {
            if (!Array.isArray(rootExt.KHR_implicit_shapes.shapes)) {
                issues.push("KHR_implicit_shapes.shapes must be an array");
            }
            else {
                shapesCount = rootExt.KHR_implicit_shapes.shapes.length;
                rootExt.KHR_implicit_shapes.shapes.forEach((s, idx) => capture(() => decodeShape(s, idx)));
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
        }
        else {
            if (khr.physicsMaterials !== undefined) {
                if (!Array.isArray(khr.physicsMaterials)) {
                    issues.push("KHR_physics_rigid_bodies.physicsMaterials must be an array");
                }
                else {
                    rawMaterials = khr.physicsMaterials;
                    rawMaterials.forEach((_, idx) => capture(() => decodePhysicsMaterial(rawMaterials, idx, "root")));
                }
            }
            if (khr.collisionFilters !== undefined) {
                if (!Array.isArray(khr.collisionFilters)) {
                    issues.push("KHR_physics_rigid_bodies.collisionFilters must be an array");
                }
                else {
                    rawFilters = khr.collisionFilters;
                    capture(() => decodeCollisionGroups(rawFilters));
                }
            }
            if (khr.physicsJoints !== undefined) {
                if (!Array.isArray(khr.physicsJoints)) {
                    issues.push("KHR_physics_rigid_bodies.physicsJoints must be an array");
                }
                else {
                    rawJoints = khr.physicsJoints;
                    rawJoints.forEach((j, idx) => capture(() => decodeJointConstraints(j, idx, "root")));
                }
            }
        }
    }

    let rawOmiWheels: unknown[] = [];
    if (rootExt.OMI_vehicle_wheel !== undefined) {
        const ext = rootExt.OMI_vehicle_wheel;
        if (!isObj(ext) || !Array.isArray(ext.wheels)) {
            issues.push("OMI_vehicle_wheel.wheels must be an array");
        }
        else {
            rawOmiWheels = ext.wheels;
            rawOmiWheels.forEach((w, idx) => capture(() => validateOmiWheelEntry(w, `OMI_vehicle_wheel.wheels[${idx}]`)));
        }
    }

    let rawOmiThrusters: unknown[] = [];
    if (rootExt.OMI_vehicle_thruster !== undefined) {
        const ext = rootExt.OMI_vehicle_thruster;
        if (!isObj(ext) || !Array.isArray(ext.thrusters)) {
            issues.push("OMI_vehicle_thruster.thrusters must be an array");
        }
        else {
            rawOmiThrusters = ext.thrusters;
            rawOmiThrusters.forEach((t, idx) => capture(() => validateOmiThrusterEntry(t, `OMI_vehicle_thruster.thrusters[${idx}]`)));
        }
    }

    const findOwnerBodyIdx = (idx: number): number => {
        for (let p = parentIdx[idx]; p !== -1; p = parentIdx[p]) {
            const pNode = rawNodes[p];
            if (isObj(pNode) && isObj(pNode.extensions) && isObj(pNode.extensions.KHR_physics_rigid_bodies) && pNode.extensions.KHR_physics_rigid_bodies.motion !== undefined) {
                return p;
            }
        }
        return -1;
    };

    const resolveConnectedBodyIdx = (cIdx: number): number => {
        const cNode = rawNodes[cIdx];
        const phys = isObj(cNode) && isObj(cNode.extensions) ? cNode.extensions.KHR_physics_rigid_bodies : undefined;
        const hasOwnBody = isObj(phys) && (
            phys.motion !== undefined ||
            ((phys.collider !== undefined || phys.joint !== undefined) && findOwnerBodyIdx(cIdx) === -1)
        );
        if (hasOwnBody)
            return cIdx;
        const owner = findOwnerBodyIdx(cIdx);
        return owner !== -1 ? owner : cIdx;
    };

    const jointEdges = new Map<number, number>();
    rawNodes.forEach((node, i) => {
        if (!isObj(node) || node.extensions === undefined)
            return;
        if (!isObj(node.extensions)) {
            issues.push(`Node "${nodeLabels[i]}" extensions must be an object`);
            return;
        }
        const ext = node.extensions;
        const hasWheel = ext.OMI_vehicle_wheel !== undefined;
        const hasThruster = ext.OMI_vehicle_thruster !== undefined;
        if (hasWheel && hasThruster) {
            issues.push(`Node "${nodeLabels[i]}" cannot specify both OMI_vehicle_wheel and OMI_vehicle_thruster`);
        }
        if (hasWheel) {
            const ref = ext.OMI_vehicle_wheel;
            if (!isObj(ref) || typeof ref.wheel !== "number" || !Number.isInteger(ref.wheel) || ref.wheel < 0 || ref.wheel >= rawOmiWheels.length) {
                issues.push(`Node "${nodeLabels[i]}" references out-of-bounds OMI_vehicle_wheel.wheel ${String(isObj(ref) ? ref.wheel : ref)}`);
            }
        }
        if (hasThruster) {
            const ref = ext.OMI_vehicle_thruster;
            if (!isObj(ref) || typeof ref.thruster !== "number" || !Number.isInteger(ref.thruster) || ref.thruster < 0 || ref.thruster >= rawOmiThrusters.length) {
                issues.push(`Node "${nodeLabels[i]}" references out-of-bounds OMI_vehicle_thruster.thruster ${String(isObj(ref) ? ref.thruster : ref)}`);
            }
        }

        const phys = ext.KHR_physics_rigid_bodies;
        if (phys === undefined)
            return;
        if (!isObj(phys)) {
            issues.push(`Node "${nodeLabels[i]}" has invalid KHR_physics_rigid_bodies`);
            return;
        }
        if (phys.motion !== undefined) {
            capture(() => validateRawMotion(phys.motion, nodeLabels[i]));
        }
        if (phys.collider !== undefined) {
            if (!isObj(phys.collider)) {
                issues.push(`Node "${nodeLabels[i]}" has invalid collider (expected object)`);
            }
            else {
                const col = phys.collider;
                capture(() => {
                    const ref = validateColliderGeometryRef(col.geometry, nodeLabels[i], shapesCount, rawNodes.length, rawMeshes.length);
                    if (ref.kind === "mesh" && ref.node !== undefined && ref.mesh !== undefined) {
                        const targetMesh = rawNodes[ref.node]?.mesh;
                        if (targetMesh !== undefined && targetMesh !== ref.mesh) {
                            throw new KhrValidationError(`Node "${nodeLabels[i]}" collider.geometry.node (${ref.node}) mesh (${String(targetMesh)}) does not match collider.geometry.mesh (${ref.mesh})`);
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
            capture(() => validateTriggerDef(phys.trigger, i, nodeLabels[i], rawNodes, parentIdx, shapesCount, rawMeshes.length, rawFilters.length));
        }
        if (phys.joint !== undefined) {
            if (!isObj(phys.joint)) {
                issues.push(`Node "${nodeLabels[i]}" has invalid joint`);
            }
            else {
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
                else {
                    const targetIdx = resolveConnectedBodyIdx(rawJ.connectedNode);
                    if (targetIdx === i) {
                        issues.push(`Joint on "${nodeLabels[i]}" cannot connect to itself`);
                    }
                    else {
                        jointEdges.set(i, targetIdx);
                    }
                }
            }
        }
    });

    // Joint graph DAG acyclicity check (0=unvisited, 1=visiting, 2=done)
    const visitState = new Uint8Array(rawNodes.length);
    for (const startIdx of jointEdges.keys()) {
        if (visitState[startIdx] === 2)
            continue;
        const path: number[] = [];
        let cur: number | undefined = startIdx;
        while (cur !== undefined) {
            if (visitState[cur] === 2)
                break;
            if (visitState[cur] === 1) {
                issues.push(`Joint graph cycle detected involving "${nodeLabels[cur]}"`);
                break;
            }
            visitState[cur] = 1;
            path.push(cur);
            cur = jointEdges.get(cur);
        }
        for (const n of path)
            visitState[n] = 2;
    }

    return {
        valid: issues.length === 0,
        issues,
        gltf,
    };
}

export function bytesToBase64(bytes: Uint8Array): string {
    if (typeof Buffer !== "undefined")
        return Buffer.from(bytes.buffer, bytes.byteOffset, bytes.byteLength).toString("base64");
    const CHUNK = 0x8000;
    const chunks: string[] = [];
    for (let i = 0; i < bytes.length; i += CHUNK) {
        chunks.push(String.fromCharCode(...bytes.subarray(i, i + CHUNK)));
    }
    return btoa(chunks.join(""));
}

export function ensureHeadlessFileReader(): void {
    if (globalThis.FileReader !== undefined)
        return;
    class HeadlessFileReader extends EventTarget {
        static readonly EMPTY = 0;
        static readonly LOADING = 1;
        static readonly DONE = 2;
        readonly EMPTY = 0;
        readonly LOADING = 1;
        readonly DONE = 2;
        readyState = 0;
        result: string | ArrayBuffer | null = null;
        error: unknown = null;
        onload: ((ev: { target: HeadlessFileReader }) => void) | null = null;
        onloadend: ((ev: { target: HeadlessFileReader }) => void) | null = null;
        onerror: ((err: unknown) => void) | null = null;

        abort(): void {
            this.readyState = 2;
        }

        readAsArrayBuffer(blob: Blob): void {
            this.readyState = 1;
            blob.arrayBuffer().then(
                (buf) => {
                    this.result = buf;
                    this.readyState = 2;
                    this.onload?.({ target: this });
                    this.dispatchEvent(new Event("load"));
                    this.onloadend?.({ target: this });
                    this.dispatchEvent(new Event("loadend"));
                },
                (err) => {
                    this.error = err;
                    this.readyState = 2;
                    this.onerror?.(err);
                    this.dispatchEvent(new Event("error"));
                    this.onloadend?.({ target: this });
                    this.dispatchEvent(new Event("loadend"));
                },
            );
        }

        readAsDataURL(blob: Blob): void {
            this.readyState = 1;
            blob.arrayBuffer().then(
                (buf) => {
                    const b64 = bytesToBase64(new Uint8Array(buf));
                    this.result = `data:${blob.type || "application/octet-stream"};base64,${b64}`;
                    this.readyState = 2;
                    this.onload?.({ target: this });
                    this.dispatchEvent(new Event("load"));
                    this.onloadend?.({ target: this });
                    this.dispatchEvent(new Event("loadend"));
                },
                (err) => {
                    this.error = err;
                    this.readyState = 2;
                    this.onerror?.(err);
                    this.dispatchEvent(new Event("error"));
                    this.onloadend?.({ target: this });
                    this.dispatchEvent(new Event("loadend"));
                },
            );
        }
    }
    (globalThis as unknown as { FileReader: unknown }).FileReader = HeadlessFileReader;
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

export function patchGlbJsonChunk(source: ArrayBuffer | Uint8Array, mutator: (gltf: MutableGltfJson) => void): ArrayBuffer {
    const buf = source instanceof ArrayBuffer ? source : source.buffer;
    const byteOffset = source instanceof ArrayBuffer ? 0 : source.byteOffset;
    const byteLength = source.byteLength;
    const jsonLen = validateGlbHeader(buf as ArrayBuffer, byteOffset, byteLength);
    const dv = new DataView(buf, byteOffset, byteLength);
    let gltf: MutableGltfJson;
    try {
        gltf = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, byteOffset + 20, jsonLen))) as MutableGltfJson;
    }
    catch {
        throw new KhrValidationError("Malformed GLB JSON chunk");
    }
    mutator(gltf);
    const nextJson = new TextEncoder().encode(JSON.stringify(gltf));
    const paddedJsonLen = (nextJson.byteLength + 3) & ~3;
    const trailingOffset = 20 + jsonLen;
    let chunkOffset = trailingOffset;
    while (chunkOffset < byteLength) {
        if (chunkOffset + 8 > byteLength)
            throw new KhrValidationError("Truncated GLB chunk header");
        const chunkLength = dv.getUint32(chunkOffset, true);
        if (chunkOffset + 8 + chunkLength > byteLength)
            throw new KhrValidationError("Truncated GLB chunk payload");
        chunkOffset += 8 + chunkLength;
    }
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
    if (trailingLength > 0)
        outU8.set(new Uint8Array(buf, byteOffset + trailingOffset, trailingLength), 20 + paddedJsonLen);
    return out;
}

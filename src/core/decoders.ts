import * as THREE from "three";
import {
    decodeCollisionGroups,
    decodeJointConstraints,
    decodePhysicsMaterial,
    decodeShape,
} from "./glb.js";
import {
    assertIdentityWorldScale,
    readFiniteVec3,
    readUnitQuat,
} from "./inertia.js";
import {
    type EcctrlPropellerTag,
    type EcctrlWheelTag,
    isFiniteNum,
    isNonNegNum,
    isObj,
    isPosNum,
    type KhrBodySpec,
    type KhrBreakawaySpec,
    type KhrCurveData,
    type KhrJointSpec,
    type KhrPluginOptions,
    type KhrSocketPose,
    KhrValidationError,
    optFiniteNum,
} from "./types.js";

export { decodeCollisionGroups, decodePhysicsMaterial, decodeShape };

export interface KhrNodeMeta {
    nodeName: string;
    extras: Record<string, unknown>;
    worldPosition: [number, number, number];
    worldQuaternion: [number, number, number, number];
    parentPartName: string | null;
    inferredSocket?: string;
    contactDots?: Array<[string, [number, number, number]]>;
}

export interface KhrTemplateMeta {
    nodes: KhrNodeMeta[];
    bodies: Array<{ nodeName: string; extras: Record<string, unknown> }>;
    ikSockets: Array<[string, [number, number, number]]>;
}

const _quat = new THREE.Quaternion();
const _invParentQuat = new THREE.Quaternion();
const _localOrigin = new THREE.Vector3(0, 0, 0);
const _wpA = new THREE.Vector3();
const _wpB = new THREE.Vector3();
const _wqInv = new THREE.Quaternion();
const _dotVec = new THREE.Vector3();
const _dotQuat = new THREE.Quaternion();

export function decodeMotion(
    motion: Record<string, unknown>,
    hasMotion: boolean,
    name: string,
): Omit<KhrBodySpec, "nodeName" | "localPosition" | "localQuaternion" | "colliders" | "joint" | "object" | "role"> {
    if (motion.isKinematic !== undefined && typeof motion.isKinematic !== "boolean") {
        throw new KhrValidationError(`Node "${name}" has non-boolean motion.isKinematic`);
    }
    const isKinematic = !hasMotion || Boolean(motion.isKinematic);
    let mass = 0;
    if (!isKinematic) {
        if (!isPosNum(motion.mass))
            throw new KhrValidationError(`Dynamic node "${name}" is missing positive finite motion.mass`);
        mass = motion.mass;
    }
    else if (motion.mass !== undefined) {
        if (!isNonNegNum(motion.mass))
            throw new KhrValidationError(`Kinematic node "${name}" has invalid motion.mass`);
        mass = motion.mass;
    }
    const hasExplicitCom = motion.centerOfMass !== undefined;
    const centerOfMass = !hasExplicitCom
        ? ([0, 0, 0] as [number, number, number])
        : readFiniteVec3(motion.centerOfMass, `${name}.motion.centerOfMass`);
    const hasExplicitInertiaOrientation = motion.inertiaOrientation !== undefined;
    const inertiaOrientation = !hasExplicitInertiaOrientation
        ? ([0, 0, 0, 1] as [number, number, number, number])
        : readUnitQuat(motion.inertiaOrientation, `${name}.motion.inertiaOrientation`);
    let inertiaDiagonal: [number, number, number] = [0, 0, 0];
    const hasExplicitInertia = motion.inertiaDiagonal !== undefined;
    if (hasExplicitInertia) {
        inertiaDiagonal = readFiniteVec3(motion.inertiaDiagonal, `${name}.motion.inertiaDiagonal`);
        if (inertiaDiagonal.some((n) => (isKinematic ? n < 0 : n <= 0))) {
            throw new KhrValidationError(`Node "${name}" has invalid motion.inertiaDiagonal`);
        }
    }
    const linearVelocity = motion.linearVelocity === undefined ? undefined : readFiniteVec3(motion.linearVelocity, `${name}.motion.linearVelocity`);
    const angularVelocity = motion.angularVelocity === undefined ? undefined : readFiniteVec3(motion.angularVelocity, `${name}.motion.angularVelocity`);
    const gravityFactor = optFiniteNum(motion.gravityFactor, `${name}.motion.gravityFactor`);
    return {
        isKinematic,
        hasExplicitMotion: hasMotion,
        hasExplicitCom,
        hasExplicitInertia,
        hasExplicitInertiaOrientation,
        mass,
        centerOfMass,
        inertiaDiagonal,
        inertiaOrientation,
        ...(linearVelocity ? { linearVelocity } : {}),
        ...(angularVelocity ? { angularVelocity } : {}),
        ...(gravityFactor === undefined ? {} : { gravityFactor }),
    };
}

export function decodeJoint(
    rawJoints: Array<Record<string, unknown>>,
    jointIdx: number,
    nodeName: string,
    connectedNode: THREE.Object3D,
    childNode: THREE.Object3D,
    enableCollision: boolean,
    role: string | null,
    connectedNodeName: string = connectedNode.name,
): KhrJointSpec {
    const decoded = decodeJointConstraints(rawJoints[jointIdx], jointIdx, nodeName);

    const anchor1Vec = childNode
        .getWorldPosition(_wpA)
        .sub(connectedNode.getWorldPosition(_wpB))
        .applyQuaternion(connectedNode.getWorldQuaternion(_wqInv).invert());

    return {
        index: jointIdx,
        nodeName,
        connectedNodeName,
        kind: decoded.kind,
        axis: decoded.axis,
        limits: decoded.limits,
        enableCollision,
        role,
        ...(decoded.limitStiffness === undefined ? {} : { limitStiffness: decoded.limitStiffness }),
        ...(decoded.limitDamping === undefined ? {} : { limitDamping: decoded.limitDamping }),
        drive: decoded.drives[0] ?? null,
        drives: decoded.drives,
        anchor1: [anchor1Vec.x, anchor1Vec.y, anchor1Vec.z],
        anchor2: [0, 0, 0],
    };
}

function getRelativeQuatArray(obj: THREE.Object3D, parent?: THREE.Object3D): [number, number, number, number] {
    obj.updateWorldMatrix(true, false);
    obj.getWorldQuaternion(_quat);
    if (parent) {
        parent.updateWorldMatrix(true, false);
        _quat.premultiply(parent.getWorldQuaternion(_invParentQuat).invert());
    }
    if (_quat.lengthSq() > 0)
        _quat.normalize();
    else
        _quat.identity();
    return [_quat.x, _quat.y, _quat.z, _quat.w];
}

/**
 * Resolves the physical hub shaft center of a wheel or propeller node:
 * uses the authored glTF node origin (`getWorldPosition`) whenever the node has a non-zero transform
 * or its local mesh bounds contain `(0, 0, 0)` (preventing 3-blade rotor / caliper AABB wobble),
 * falling back to mesh AABB center only when an uncentered mesh was exported with its node left at `(0, 0, 0)`.
 */
function resolveRotorHubPosition(obj: THREE.Object3D): [number, number, number] {
    obj.getWorldPosition(_wpA);
    if (_wpA.lengthSq() > 1e-8)
        return [_wpA.x, _wpA.y, _wpA.z];

    const invObj = obj.matrixWorld.clone().invert();
    const rel = new THREE.Matrix4();
    const v = new THREE.Vector3();
    const localBox = new THREE.Box3();
    obj.traverse((child) => {
        const mesh = child as THREE.Mesh;
        if (!mesh.isMesh || !mesh.geometry)
            return;
        const pos = mesh.geometry.getAttribute("position");
        if (!pos)
            return;
        rel.multiplyMatrices(invObj, mesh.matrixWorld);
        for (let i = 0; i < pos.count; i++)
            localBox.expandByPoint(v.fromBufferAttribute(pos, i).applyMatrix4(rel));
    });
    if (localBox.isEmpty() || localBox.containsPoint(_localOrigin))
        return [_wpA.x, _wpA.y, _wpA.z];

    const worldBox = new THREE.Box3().setFromObject(obj);
    const c = worldBox.getCenter(_wpB);
    return [c.x, c.y, c.z];
}

function optRotorNum(obj: Record<string, unknown>, key: string, tagKind: string, owner: string, strictlyPos = false): number | undefined {
    const val = obj[key];
    if (val === undefined)
        return undefined;
    if (!isFiniteNum(val) || (strictlyPos ? val <= 0 : val < 0)) {
        throw new KhrValidationError(`${tagKind} "${owner}" has invalid ${tagKind}.${key}`);
    }
    return val;
}

function reqRotorNum(obj: Record<string, unknown>, key: string, tagKind: string, owner: string, strictlyPos = false): number {
    const val = obj[key];
    if (!isFiniteNum(val) || (strictlyPos ? val <= 0 : val < 0)) {
        throw new KhrValidationError(`${tagKind} "${owner}" is missing valid ${tagKind}.${key}`);
    }
    return val;
}

function optRotorBool(obj: Record<string, unknown>, key: string, tagKind: string, owner: string): boolean | undefined {
    const val = obj[key];
    if (val === undefined)
        return undefined;
    if (typeof val !== "boolean")
        throw new KhrValidationError(`${tagKind} "${owner}" has non-boolean ${tagKind}.${key}`);
    return val;
}

function reqRotorBool(obj: Record<string, unknown>, key: string, tagKind: string, owner: string): boolean {
    const val = obj[key];
    if (typeof val !== "boolean")
        throw new KhrValidationError(`${tagKind} "${owner}" is missing boolean ${tagKind}.${key}`);
    return val;
}

function optBoolOrNumFlag(
    obj: Record<string, unknown>,
    key: string,
    tagKind: string,
    owner: string,
): { flag: boolean; numeric?: number } | undefined {
    const val = obj[key];
    if (val === undefined)
        return undefined;
    if (typeof val === "boolean")
        return { flag: val };
    if (isNonNegNum(val))
        return { flag: val !== 0, numeric: val };
    throw new KhrValidationError(`${tagKind} "${owner}" has invalid ${tagKind}.${key}`);
}

export function decodeWheelTag(
    obj: THREE.Object3D,
    name: string,
    rawOmiWheel: unknown,
    scene?: THREE.Object3D,
): EcctrlWheelTag {
    assertIdentityWorldScale(obj, name);
    if (!isObj(rawOmiWheel))
        throw new KhrValidationError(`OMI_vehicle_wheel "${name}" must be an object`);

    const radius = optRotorNum(rawOmiWheel, "radius", "OMI_vehicle_wheel", name, true);
    const width = optRotorNum(rawOmiWheel, "width", "OMI_vehicle_wheel", name, true);
    if (radius === undefined)
        throw new KhrValidationError(`Wheel "${name}" is missing positive finite radius`);
    if (width === undefined)
        throw new KhrValidationError(`Wheel "${name}" is missing positive finite width`);

    const omiTravel = optRotorNum(rawOmiWheel, "suspensionTravel", "OMI_vehicle_wheel", name);
    const omiMaxForce = optRotorNum(rawOmiWheel, "maxForce", "OMI_vehicle_wheel", name);
    const omiMaxSteerRaw = optRotorNum(rawOmiWheel, "maxSteeringAngle", "OMI_vehicle_wheel", name);
    const springK = optRotorNum(rawOmiWheel, "suspensionStiffness", "OMI_vehicle_wheel", name);
    const omiDampComp = optRotorNum(rawOmiWheel, "suspensionDampingCompression", "OMI_vehicle_wheel", name);
    const omiDampReb = optRotorNum(rawOmiWheel, "suspensionDampingRebound", "OMI_vehicle_wheel", name);
    const omiSteer = optBoolOrNumFlag(rawOmiWheel, "steering", "OMI_vehicle_wheel", name);
    const omiProp = optBoolOrNumFlag(rawOmiWheel, "propulsion", "OMI_vehicle_wheel", name);
    const rawSteerRatio = rawOmiWheel.currentSteeringRatio;
    if (
        rawSteerRatio !== undefined &&
        (!isFiniteNum(rawSteerRatio) || rawSteerRatio < -1 || rawSteerRatio > 1)
    ) {
        throw new KhrValidationError(`OMI_vehicle_wheel "${name}" has invalid OMI_vehicle_wheel.currentSteeringRatio`);
    }
    const maxSteeringAngle =
        omiMaxSteerRaw ?? (omiSteer?.numeric !== undefined && omiSteer.numeric > 0 ? omiSteer.numeric : undefined);

    const travel = omiTravel ?? 0.25;
    const steer =
        omiSteer?.flag ??
        (rawSteerRatio !== undefined && rawSteerRatio !== 0
            ? true
            : maxSteeringAngle !== undefined
              ? maxSteeringAngle > 0
              : false);
    const steerInvert = rawSteerRatio !== undefined && rawSteerRatio < 0 ? true : undefined;
    const drive = omiProp?.flag ?? false;
    const brake = omiMaxForce === undefined ? true : omiMaxForce > 0;
    const dampingC =
        omiDampComp !== undefined && omiDampReb !== undefined
            ? 0.5 * (omiDampComp + omiDampReb)
            : (omiDampComp ?? omiDampReb);
    const maxBrakeTorque = omiMaxForce !== undefined && omiMaxForce > 0 ? omiMaxForce * radius : undefined;

    return {
        nodeName: name,
        object: obj,
        position: resolveRotorHubPosition(obj),
        quaternion: getRelativeQuatArray(obj, scene),
        radius,
        width,
        steer,
        ...(steerInvert ? { steerInvert } : {}),
        drive,
        brake,
        travel,
        ...(springK === undefined ? {} : { springK }),
        ...(dampingC === undefined ? {} : { dampingC }),
        ...(maxBrakeTorque === undefined ? {} : { maxBrakeTorque }),
        ...(maxSteeringAngle === undefined ? {} : { maxSteeringAngle }),
    };
}

export function decodePropellerTag(
    obj: THREE.Object3D,
    name: string,
    rawOmiThruster: unknown,
    scene?: THREE.Object3D,
): EcctrlPropellerTag {
    assertIdentityWorldScale(obj, name);
    if (!isObj(rawOmiThruster))
        throw new KhrValidationError(`OMI_vehicle_thruster "${name}" must be an object`);

    const maxThrust = optRotorNum(rawOmiThruster, "maxForce", "OMI_vehicle_thruster", name, true);
    if (maxThrust === undefined) {
        throw new KhrValidationError(`Thruster "${name}" is missing positive finite maxForce`);
    }
    const maxGimbalAngle = optRotorNum(rawOmiThruster, "maxGimbalAngle", "OMI_vehicle_thruster", name);

    return {
        nodeName: name,
        object: obj,
        position: resolveRotorHubPosition(obj),
        quaternion: getRelativeQuatArray(obj, scene),
        maxThrust,
        spinVisual: false,
        torqueRatio: 0,
        ...(maxGimbalAngle === undefined ? {} : { maxGimbalAngle }),
    };
}

export function decodeBreakawaySpec(raw: unknown): KhrBreakawaySpec | undefined {
    if (!isObj(raw) || !isPosNum(raw.breakImpulseNs))
        return undefined;
    const latch = isPosNum(raw.latchImpulseNs) ? raw.latchImpulseNs : undefined;
    return { ...(latch === undefined ? {} : { latchImpulseNs: latch }), breakImpulseNs: raw.breakImpulseNs };
}

const SOCKET_PREFIX_RE = /^(?:socket|ik)_(.+)$/i;
const SOCKET_POSE_RE = /^(?:socket|ik)_/i;
const SEAT_NODE_RE = /^seat(?:_[lr])?$/i;
const _seatBox = new THREE.Box3();
const _seatCenter = new THREE.Vector3();

function resolveNodePivotOrMeshCenter(obj: THREE.Object3D): [number, number, number] {
    obj.getWorldPosition(_wpA);
    if (_wpA.lengthSq() > 1e-8)
        return [_wpA.x, _wpA.y, _wpA.z];
    _seatBox.makeEmpty();
    obj.traverse((child) => {
        const mesh = child as THREE.Mesh;
        if (mesh.isMesh && mesh.geometry)
            _seatBox.expandByObject(mesh);
    });
    if (!_seatBox.isEmpty()) {
        _seatBox.getCenter(_seatCenter);
        return [_seatCenter.x, _seatCenter.y, _seatCenter.z];
    }
    return [_wpA.x, _wpA.y, _wpA.z];
}

export function extractDefaultBodyRole(extras: Record<string, unknown>): string | null {
    for (const key of ["role", "vehicleRole", "buildingRole", "weaponRole"] as const) {
        const val = extras[key];
        if (typeof val === "string" && val.length > 0)
            return val;
    }
    return null;
}

export function collectNodeSockets(
    obj: THREE.Object3D,
    name: string,
    extras: Record<string, unknown>,
    sockets: Record<string, [number, number, number]>,
    isSocketNode?: KhrPluginOptions["isSocketNode"],
    socketPoses?: Record<string, KhrSocketPose>,
    parentPartName: string | null = null,
): KhrNodeMeta {
    if (extras.socketId !== undefined && (typeof extras.socketId !== "string" || extras.socketId.length === 0)) {
        throw new KhrValidationError(`Node "${name}" has invalid extras.socketId`);
    }
    obj.getWorldPosition(_wpA);
    obj.getWorldQuaternion(_quat);
    if (_quat.lengthSq() > 0)
        _quat.normalize();
    else
        _quat.identity();
    const worldPosition: [number, number, number] = [_wpA.x, _wpA.y, _wpA.z];
    const worldQuaternion: [number, number, number, number] = [_quat.x, _quat.y, _quat.z, _quat.w];

    if (socketPoses && SOCKET_POSE_RE.test(name)) {
        socketPoses[name] = {
            name,
            position: [...worldPosition],
            quaternion: [...worldQuaternion],
            parentPartName,
        };
    }

    let inferredSocket: string | undefined;
    const custom = isSocketNode?.(name, extras);
    if (custom || extras.isIkAnchor === true || typeof extras.socketId === "string") {
        const key = typeof custom === "string" && custom.length > 0
            ? custom
            : (typeof extras.socketId === "string" ? extras.socketId : name);
        sockets[key] = [...worldPosition];
    }
    else {
        const prefixMatch = SOCKET_PREFIX_RE.exec(name);
        if (prefixMatch) {
            inferredSocket = prefixMatch[1].toLowerCase();
            sockets[inferredSocket] ??= [...worldPosition];
            sockets[name] ??= [...worldPosition];
        }
        else if (SEAT_NODE_RE.test(name)) {
            const seatPos = resolveNodePivotOrMeshCenter(obj);
            sockets[name] = seatPos;
            if (/^seat(?:_l)?$/i.test(name))
                sockets.seat ??= [...seatPos];
            inferredSocket = name;
        }
    }

    let contactDots: Array<[string, [number, number, number]]> | undefined;
    if (extras.contactDots !== undefined) {
        if (!Array.isArray(extras.contactDots)) {
            throw new KhrValidationError(`Node "${name}" has invalid extras.contactDots (expected array)`);
        }
        obj.getWorldQuaternion(_dotQuat);
        contactDots = [];
        for (const dot of extras.contactDots) {
            if (
                !isObj(dot) ||
                typeof dot.role !== "string" ||
                dot.role.length === 0 ||
                !Array.isArray(dot.pos) ||
                dot.pos.length !== 3 ||
                !dot.pos.every(isFiniteNum)
            ) {
                throw new KhrValidationError(`Node "${name}" has invalid entry in extras.contactDots`);
            }
            _dotVec.set(dot.pos[0], dot.pos[1], dot.pos[2]).applyQuaternion(_dotQuat).add(_wpA);
            const dotPos: [number, number, number] = [_dotVec.x, _dotVec.y, _dotVec.z];
            sockets[dot.role] = dotPos;
            contactDots.push([dot.role, dotPos]);
        }
    }
    return {
        nodeName: name,
        extras,
        worldPosition,
        worldQuaternion,
        parentPartName,
        ...(inferredSocket ? { inferredSocket } : {}),
        ...(contactDots ? { contactDots } : {}),
    };
}

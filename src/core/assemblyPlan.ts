import * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";
import { bodyPoseMatrix, computeLumpedMassProps, type LumpedMassProps } from "./inertia.js";
import {
    type JointRuntime,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrBreakawaySpec,
    type KhrColliderSpec,
    type KhrTriggerSpec,
    type KhrJointDriveSpec,
    type KhrJointSpec,
    KhrValidationError,
} from "./types.js";

type Vec3 = [number, number, number];
type Quat = [number, number, number, number];

/** dt integrated by one manual Rapier step. Zero means this frame does not step. */
export function resolvePhysicsStep(paused: boolean, delta: number, timeScale: number, maxDelta: number): number {
    if (paused)
        return 0;
    if (!Number.isFinite(delta) || delta <= 0)
        return 0;
    if (!Number.isFinite(timeScale) || timeScale <= 0)
        return 0;
    if (!Number.isFinite(maxDelta) || maxDelta <= 0)
        return 0;
    return Math.min(delta, maxDelta) * timeScale;
}

/**
 * Rapier interaction group bitmask for attached vehicle articulated panels.
 * Each mounted vehicle allocates its own bit `k` in `1..14` via `attachedPanelInteractionGroupsForSlot(k)`:
 * membership `1 << k`, filter `0xffff & ~(1 << k)`. Same-vehicle sibling panels ignore each other,
 * while panels on different vehicles (`k1 !== k2`) collide solidly door-to-door and hood-to-hood.
 */
export const ATTACHED_PANEL_INTERACTION_GROUPS = 0x0002fffd;
export const DETACHED_PANEL_INTERACTION_GROUPS = 0xffffffff;
export const MAX_ATTACHED_PANEL_VEHICLE_SLOTS = 14;

export function attachedPanelInteractionGroupsForSlot(slotBit: number): number {
    if (!Number.isInteger(slotBit) || slotBit < 1 || slotBit > MAX_ATTACHED_PANEL_VEHICLE_SLOTS) {
        throw new KhrValidationError(
            `Vehicle panel collision group bit must be an integer in 1..${MAX_ATTACHED_PANEL_VEHICLE_SLOTS}, got ${slotBit}`,
        );
    }
    const member = 1 << slotBit;
    const filter = 0xffff & ~member;
    return ((member & 0xffff) << 16) | filter;
}

export function isAttachedPanelInteractionGroups(groups: number): boolean {
    const u = groups >>> 0;
    const member = (u >>> 16) & 0xffff;
    const filter = u & 0xffff;
    if (member === 0 || (member & (member - 1)) !== 0)
        return false;
    const bit = Math.clz32(member) ^ 31;
    return bit >= 1 && bit <= MAX_ATTACHED_PANEL_VEHICLE_SLOTS && filter === (0xffff & ~member);
}

const _worldVehiclePanelSlotMasks = new WeakMap<object, number>();

export function allocateVehiclePanelSlot(worldKey: object): number {
    const used = _worldVehiclePanelSlotMasks.get(worldKey) ?? 0;
    for (let k = 1; k <= MAX_ATTACHED_PANEL_VEHICLE_SLOTS; k++) {
        const bit = 1 << k;
        if ((used & bit) === 0) {
            _worldVehiclePanelSlotMasks.set(worldKey, used | bit);
            return k;
        }
    }
    throw new KhrValidationError(
        `Exceeded maximum concurrent vehicles with attached articulated panels (${MAX_ATTACHED_PANEL_VEHICLE_SLOTS}) in one Rapier world`,
    );
}

export function releaseVehiclePanelSlot(worldKey: object, slotBit: number): void {
    if (!Number.isInteger(slotBit) || slotBit < 1 || slotBit > MAX_ATTACHED_PANEL_VEHICLE_SLOTS)
        return;
    const used = _worldVehiclePanelSlotMasks.get(worldKey);
    if (used === undefined)
        return;
    const next = used & ~(1 << slotBit);
    if (next === 0)
        _worldVehiclePanelSlotMasks.delete(worldKey);
    else
        _worldVehiclePanelSlotMasks.set(worldKey, next);
}

const _q1 = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _qRel = new THREE.Quaternion();
const _deltaPos = new THREE.Vector3();
const _axWorld = new THREE.Vector3();
const _reattachPos = new THREE.Vector3();
const _reattachP = new THREE.Vector3();
const _reattachW = new THREE.Vector3();
const _reattachV = new THREE.Vector3();

export function createRapierImpulseJoint(
    rapier: typeof RAPIER,
    world: RAPIER.World,
    parentBody: RAPIER.RigidBody,
    childBody: RAPIER.RigidBody,
    joint: KhrJointSpec,
    anchorParent: readonly [number, number, number],
    anchorChild: readonly [number, number, number],
    axisParent: readonly [number, number, number],
    axisChild: readonly [number, number, number],
    restFrameRelQuat: readonly [number, number, number, number],
): RAPIER.ImpulseJoint {
    const a1 = { x: anchorParent[0], y: anchorParent[1], z: anchorParent[2] };
    const a2 = { x: anchorChild[0], y: anchorChild[1], z: anchorChild[2] };
    const qRel = _qRel.set(restFrameRelQuat[0], restFrameRelQuat[1], restFrameRelQuat[2], restFrameRelQuat[3]).normalize();
    const axFromChild = _axWorld.set(axisChild[0], axisChild[1], axisChild[2]).applyQuaternion(qRel);
    const ax = (axFromChild.lengthSq() > 1e-12 ? axFromChild : _axWorld.set(axisParent[0], axisParent[1], axisParent[2])).normalize();

    let data: RAPIER.JointData;
    if (joint.kind === "fixed") {
        const pr = parentBody.rotation();
        const cr = childBody.rotation();
        const bodyRel = _q1.set(pr.x, pr.y, pr.z, pr.w).invert().multiply(_q2.set(cr.x, cr.y, cr.z, cr.w)).normalize();
        data = rapier.JointData.fixed(
            a1,
            { x: bodyRel.x, y: bodyRel.y, z: bodyRel.z, w: bodyRel.w },
            a2,
            { x: 0, y: 0, z: 0, w: 1 },
        );
    }
    else if (joint.kind === "revolute") {
        data = rapier.JointData.revolute(a1, a2, { x: ax.x, y: ax.y, z: ax.z });
        if (joint.limits) {
            data.limitsEnabled = true;
            data.limits = [joint.limits[0], joint.limits[1]];
        }
    }
    else {
        data = rapier.JointData.prismatic(a1, a2, { x: ax.x, y: ax.y, z: ax.z });
        if (joint.limits) {
            data.limitsEnabled = true;
            data.limits = [joint.limits[0], joint.limits[1]];
        }
    }

    const imp = world.createImpulseJoint(data, parentBody, childBody, true);
    imp.setContactsEnabled(Boolean(joint.enableCollision));
    const activeDrive = selectMatchingDrive(joint);
    configureJointDrive(rapier, imp, joint.kind, activeDrive, activeDrive?.positionTarget ?? null);
    return imp;
}

function selectMatchingDrive(joint: KhrJointSpec): KhrJointDriveSpec | null {
    if (joint.kind === "fixed")
        return null;
    const expectedType = joint.kind === "revolute" ? "angular" : "linear";
    const absX = Math.abs(joint.axis[0]);
    const absY = Math.abs(joint.axis[1]);
    const absZ = Math.abs(joint.axis[2]);
    const expectedAxis = absX >= absY && absX >= absZ ? 0 : absY >= absZ ? 1 : 2;
    const candidates = joint.drives.length > 0 ? joint.drives : joint.drive ? [joint.drive] : [];
    for (const d of candidates) {
        if ((d.type === undefined || d.type === expectedType) && (d.axis === undefined || d.axis === expectedAxis))
            return d;
    }
    return null;
}

export function configureJointDrive(
    rapier: typeof RAPIER,
    imp: RAPIER.ImpulseJoint,
    kind: KhrJointSpec["kind"],
    drive: KhrJointDriveSpec | null,
    targetPos: number | null,
): void {
    if (kind === "fixed" || !drive)
        return;
    const unit = imp as RAPIER.UnitImpulseJoint & { setMotorMaxForce?: (maxForce: number) => void };
    unit.configureMotorModel(
        drive.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased,
    );
    const effTargetPos = targetPos ?? drive.positionTarget ?? (drive.stiffness !== undefined && drive.stiffness > 0 ? 0 : null);
    if (effTargetPos !== null && drive.stiffness !== undefined) {
        if (drive.velocityTarget !== undefined) {
            unit.configureMotor(effTargetPos, drive.velocityTarget, drive.stiffness, drive.damping ?? 0);
        }
        else {
            unit.configureMotorPosition(effTargetPos, drive.stiffness, drive.damping ?? 0);
        }
    }
    else if (drive.velocityTarget !== undefined) {
        unit.configureMotorVelocity(drive.velocityTarget, drive.damping ?? 0);
    }
    if (drive.maxForce !== undefined) {
        unit.setMotorMaxForce?.(drive.maxForce);
    }
}

export function measureJointCoordinate(
    parentBody: RAPIER.RigidBody | null,
    childBody: RAPIER.RigidBody | null,
    kind: KhrJointSpec["kind"],
    axisParent: readonly [number, number, number],
    anchorParent: readonly [number, number, number],
): number {
    if (!parentBody || !childBody || kind === "fixed")
        return 0;
    const pr = parentBody.rotation();
    const cr = childBody.rotation();
    _q1.set(pr.x, pr.y, pr.z, pr.w);
    _q2.set(cr.x, cr.y, cr.z, cr.w);
    if (kind === "prismatic") {
        const pt = parentBody.translation();
        const ct = childBody.translation();
        _deltaPos.set(anchorParent[0], anchorParent[1], anchorParent[2]).applyQuaternion(_q1);
        _deltaPos.set(ct.x - (pt.x + _deltaPos.x), ct.y - (pt.y + _deltaPos.y), ct.z - (pt.z + _deltaPos.z));
        _axWorld.set(axisParent[0], axisParent[1], axisParent[2]).applyQuaternion(_q1).normalize();
        return _deltaPos.dot(_axWorld);
    }
    _qRel.copy(_q1).invert().multiply(_q2).normalize();
    if (_qRel.w < 0)
        _qRel.set(-_qRel.x, -_qRel.y, -_qRel.z, -_qRel.w);
    const axLen = Math.hypot(axisParent[0], axisParent[1], axisParent[2]);
    if (!(axLen > 1e-12))
        return 0;
    const sinHalf = (_qRel.x * axisParent[0] + _qRel.y * axisParent[1] + _qRel.z * axisParent[2]) / axLen;
    return 2 * Math.atan2(sinHalf, _qRel.w);
}

export function buildJointRuntime(params: {
    rapier: typeof RAPIER;
    world?: RAPIER.World;
    nodeName: string;
    role: string | null;
    kind: KhrJointSpec["kind"];
    object: THREE.Object3D;
    axisParent: readonly [number, number, number];
    anchorParent: readonly [number, number, number];
    limits: [number, number] | null;
    drive: KhrJointDriveSpec | null;
    breakaway?: KhrBreakawaySpec;
    rapierJoint: RAPIER.ImpulseJoint;
    parentBody: RAPIER.RigidBody;
    childBody: RAPIER.RigidBody;
    /** Child body's rest rotation relative to the parent body; enables `reattach`. */
    restRelParentQuat?: readonly [number, number, number, number];
    /** Rebuilds the impulse joint from the same authored data; enables `reattach`. */
    rebuildJoint?: () => RAPIER.ImpulseJoint;
}): JointRuntime {
    const { rapier, world, nodeName, role, kind, object, axisParent, anchorParent, limits, drive, breakaway, rapierJoint, parentBody, childBody, restRelParentQuat, rebuildJoint } = params;
    /** Collision and solver groups per collider and the ecctrl ray flag, saved at detach so reattach restores them exactly. */
    let savedAttachedState: { groups: Array<[number, number]>; excludeVehicleRay: unknown } | null = null;
    const rt: JointRuntime = {
        nodeName,
        role,
        kind,
        object,
        axis: new THREE.Vector3(axisParent[0], axisParent[1], axisParent[2]).normalize(),
        limits,
        drive,
        positionTarget: drive?.positionTarget ?? null,
        velocityTarget: drive?.velocityTarget ?? 0,
        rapierJoint,
        parentBody,
        childBody,
        unlatched: false,
        detached: false,
        getCoordinate: () => measureJointCoordinate(rt.parentBody, rt.childBody, kind, axisParent, anchorParent),
        applyTarget: (target: number) => {
            if (!Number.isFinite(target)) {
                throw new KhrValidationError(`Joint "${nodeName}" target must be a finite number`);
            }
            if (rt.detached || !rt.rapierJoint)
                return;
            if (!drive || drive.stiffness === undefined) {
                throw new KhrValidationError(`Joint "${nodeName}" has no authored drive stiffness; cannot set a position target`);
            }
            rt.unlatched = false;
            rt.positionTarget = target;
            configureJointDrive(rapier, rt.rapierJoint, kind, drive, target);
            applyClosedLatch(rt);
            if (parentBody.isDynamic())
                parentBody.wakeUp();
            if (childBody.isDynamic())
                childBody.wakeUp();
        },
        applyImpactImpulse: (impulseNs: number) => {
            if (rt.detached || !breakaway || !(impulseNs > 0))
                return rt.detached ? "detached" : rt.unlatched ? "unlatched" : "intact";
            if (impulseNs >= breakaway.breakImpulseNs) {
                if (world && rt.rapierJoint && world.getImpulseJoint(rt.rapierJoint.handle)) {
                    world.removeImpulseJoint(rt.rapierJoint, true);
                }
                rt.rapierJoint = null;
                rt.detached = true;
                rt.unlatched = true;
                rt.positionTarget = null;
                const savedGroups: Array<[number, number]> = [];
                for (let i = 0; i < childBody.numColliders(); i++) {
                    const col = childBody.collider(i);
                    savedGroups.push([col.collisionGroups(), col.solverGroups()]);
                }
                savedAttachedState = {
                    groups: savedGroups,
                    excludeVehicleRay: (childBody.userData as { ecctrl?: Record<string, unknown> } | undefined)?.ecctrl?.excludeVehicleRay,
                };
                const ud = childBody.userData as { ecctrl?: Record<string, unknown> } | undefined;
                if (ud?.ecctrl) {
                    childBody.userData = { ...ud, ecctrl: { ...ud.ecctrl, excludeVehicleRay: false } };
                }
                for (let i = 0; i < childBody.numColliders(); i++) {
                    const col = childBody.collider(i);
                    if (isAttachedPanelInteractionGroups(col.collisionGroups())) {
                        col.setCollisionGroups(DETACHED_PANEL_INTERACTION_GROUPS);
                        col.setSolverGroups(DETACHED_PANEL_INTERACTION_GROUPS);
                    }
                }
                if (childBody.isDynamic())
                    childBody.wakeUp();
                return "detached";
            }
            if (breakaway.latchImpulseNs !== undefined && impulseNs >= breakaway.latchImpulseNs && !rt.unlatched) {
                rt.unlatched = true;
                rt.positionTarget = null;
                if (kind !== "fixed" && rt.rapierJoint) {
                    const unit = rt.rapierJoint as RAPIER.UnitImpulseJoint;
                    unit.configureMotorPosition(0, 0, Math.min(drive?.damping ?? 1, 1.5));
                    applyClosedLatch(rt);
                }
                if (childBody.isDynamic())
                    childBody.wakeUp();
                return "unlatched";
            }
            return rt.unlatched ? "unlatched" : "intact";
        },
        reattach: (options?: { maxDistanceM?: number }) => {
            if (!rt.detached)
                return "not_detached";
            if (!rebuildJoint || !restRelParentQuat || !world)
                return "unavailable";
            if (!world.getRigidBody(parentBody.handle) || !world.getRigidBody(childBody.handle))
                return "unavailable";

            // Socket pose: the child's rest pose in the parent body's frame (anchorChild is the child origin).
            const pt = parentBody.translation();
            const pr = parentBody.rotation();
            const parentQuat = _q1.set(pr.x, pr.y, pr.z, pr.w);
            const socketPos = _reattachPos.set(anchorParent[0], anchorParent[1], anchorParent[2]).applyQuaternion(parentQuat).add(_reattachP.set(pt.x, pt.y, pt.z));
            const socketQuat = _q2.set(restRelParentQuat[0], restRelParentQuat[1], restRelParentQuat[2], restRelParentQuat[3]).normalize().premultiply(parentQuat);

            const maxDistanceM = options?.maxDistanceM;
            if (maxDistanceM !== undefined) {
                const ct = childBody.translation();
                if (_reattachP.set(ct.x, ct.y, ct.z).distanceTo(socketPos) > maxDistanceM)
                    return "too_far";
            }

            // Move with the parent: linvel at the socket = v + w x (socket - parent COM).
            const v = parentBody.linvel();
            const w = parentBody.angvel();
            const com = parentBody.worldCom();
            const r = _reattachP.set(socketPos.x - com.x, socketPos.y - com.y, socketPos.z - com.z);
            const wv = _reattachW.set(w.x, w.y, w.z);
            const pointVel = r.crossVectors(wv, r).add(_reattachV.set(v.x, v.y, v.z));

            childBody.setTranslation({ x: socketPos.x, y: socketPos.y, z: socketPos.z }, true);
            childBody.setRotation({ x: socketQuat.x, y: socketQuat.y, z: socketQuat.z, w: socketQuat.w }, true);
            childBody.setLinvel({ x: pointVel.x, y: pointVel.y, z: pointVel.z }, true);
            childBody.setAngvel({ x: w.x, y: w.y, z: w.z }, true);

            const saved = savedAttachedState;
            if (saved) {
                const n = Math.min(saved.groups.length, childBody.numColliders());
                for (let i = 0; i < n; i++) {
                    const col = childBody.collider(i);
                    col.setCollisionGroups(saved.groups[i]![0]);
                    col.setSolverGroups(saved.groups[i]![1]);
                }
                const ud = childBody.userData as { ecctrl?: Record<string, unknown> } | undefined;
                if (ud?.ecctrl) {
                    childBody.userData = { ...ud, ecctrl: { ...ud.ecctrl, excludeVehicleRay: saved.excludeVehicleRay } };
                }
            }

            rt.rapierJoint = rebuildJoint();
            rt.detached = false;
            rt.unlatched = false;
            rt.positionTarget = drive?.positionTarget ?? null;
            savedAttachedState = null;
            applyClosedLatch(rt);
            if (parentBody.isDynamic())
                parentBody.wakeUp();
            if (childBody.isDynamic())
                childBody.wakeUp();
            return "reattached";
        },
    };
    applyClosedLatch(rt);
    return rt;
}

/**
 * Closed + latched panels are held by a rigid [closed, closed] limit, not by the soft position motor,
 * so they cannot sag or ring against the suspension. Open/unlatched restores limits.
 */
export function applyClosedLatch(rt: JointRuntime): void {
    if (rt.detached || !rt.rapierJoint || rt.kind === "fixed" || !rt.limits)
        return;
    const closed = closedTargetForLimits(rt.limits);
    const latched = !rt.unlatched && rt.positionTarget !== null && Math.abs(rt.positionTarget - closed) <= 1e-6;
    const unit = rt.rapierJoint as RAPIER.RevoluteImpulseJoint;
    if (latched)
        unit.setLimits(closed, closed);
    else
        unit.setLimits(rt.limits[0], rt.limits[1]);
}

export function openTargetForLimits(limits: readonly [number, number]): number {
    return Math.abs(limits[0]) > Math.abs(limits[1]) ? limits[0] : limits[1];
}

export function closedTargetForLimits(limits: readonly [number, number]): number {
    return Math.min(limits[1], Math.max(limits[0], 0));
}

export function isJointOpen(rt: JointRuntime): boolean {
    if (!rt.limits)
        return false;
    const openTgt = openTargetForLimits(rt.limits);
    const closedTgt = closedTargetForLimits(rt.limits);
    if (Math.abs(openTgt - closedTgt) <= 1e-6)
        return false;
    const cur = rt.positionTarget ?? rt.getCoordinate();
    return Math.abs(cur - openTgt) < Math.abs(cur - closedTgt);
}

/**
 * 3-stage automotive door detent latch state (`CLICK-CLACK`):
 * - `0` (`LATCHED`): `0.000 rad`, `(kp, kd) = (140, 22)` + rigid `[0, 0]` closed limit once `|\theta| < 0.03 rad`
 * - `1` (`AJAR_CLICK`): `0.14 rad` (`8°` safety catch), `(kp, kd) = (45, 10)`
 * - `2` (`OPEN_DETENT`): `1.05 rad` (`60°` check-strap stop, clamped to joint limits), `(kp, kd) = (65, 12)`
 */
export const DOOR_DETENT_STATE = {
    LATCHED: 0,
    AJAR_CLICK: 1,
    OPEN_DETENT: 2,
} as const;

export type DoorDetentState = (typeof DOOR_DETENT_STATE)[keyof typeof DOOR_DETENT_STATE];

export const DOOR_DETENT_AJAR_RAD = 0.14;
export const DOOR_DETENT_OPEN_RAD = 1.05;
export const DOOR_LATCH_CLOSE_TOL_RAD = 0.03;

export function resolveDoorDetentTarget(
    limits: readonly [number, number],
    detent: DoorDetentState,
): { readonly targetRad: number; readonly stiffness: number; readonly damping: number } {
    const closed = closedTargetForLimits(limits);
    const fullOpen = openTargetForLimits(limits);
    const sign = fullOpen < closed ? -1 : 1;
    const maxMag = Math.abs(fullOpen - closed);
    if (detent === DOOR_DETENT_STATE.LATCHED) {
        return { targetRad: closed, stiffness: 140, damping: 22 };
    }
    if (detent === DOOR_DETENT_STATE.AJAR_CLICK) {
        return {
            targetRad: closed + sign * Math.min(maxMag, DOOR_DETENT_AJAR_RAD),
            stiffness: 45,
            damping: 10,
        };
    }
    return {
        targetRad: closed + sign * Math.min(maxMag, DOOR_DETENT_OPEN_RAD),
        stiffness: 65,
        damping: 12,
    };
}

/**
 * Drives a revolute door `JointRuntime` into one of its 3 physical detent states (`LATCHED`, `AJAR_CLICK`, `OPEN_DETENT`).
 * When slamming toward `LATCHED` from an open angle (`|\theta - closed| > 0.03 rad`), keeps `[min, max]` limits unlocked
 * so the Rapier motor physically swings the door shut before engaging `applyClosedLatch` + chassis slam impulse on arrival.
 */
export function applyDoorDetentState(rt: JointRuntime, detent: DoorDetentState): number {
    if (rt.detached || !rt.rapierJoint || rt.kind !== "revolute" || !rt.limits)
        return 0;
    const { targetRad, stiffness, damping } = resolveDoorDetentTarget(rt.limits, detent);
    const closed = closedTargetForLimits(rt.limits);
    const curAngle = rt.getCoordinate();
    const unit = rt.rapierJoint as RAPIER.RevoluteImpulseJoint;

    rt.unlatched = detent !== DOOR_DETENT_STATE.LATCHED;
    rt.positionTarget = targetRad;
    unit.configureMotorPosition(targetRad, stiffness, damping);

    if (detent === DOOR_DETENT_STATE.LATCHED && Math.abs(curAngle - closed) <= DOOR_LATCH_CLOSE_TOL_RAD) {
        unit.setLimits(closed, closed);
    } else {
        unit.setLimits(rt.limits[0], rt.limits[1]);
    }
    if (rt.parentBody?.isDynamic())
        rt.parentBody.wakeUp();
    if (rt.childBody?.isDynamic())
        rt.childBody.wakeUp();
    return targetRad;
}

/**
 * Computes the body-roll door-slam torque impulse `\vec{\tau}_{slam} = s \cdot (0.045 M_{chassis}) \hat{e}_{z,body}`
 * in world space (rocks the sprung chassis ~1.5° on suspension springs when the latch clicks shut).
 */
export function computeDoorSlamTorqueImpulse(
    sideSign: 1 | -1,
    chassisMassKg: number,
    bodyZAxisWorld: readonly [number, number, number],
    out: [number, number, number] = [0, 0, 0],
): [number, number, number] {
    const mag = sideSign * 0.045 * Math.max(100, chassisMassKg);
    out[0] = bodyZAxisWorld[0] * mag;
    out[1] = bodyZAxisWorld[1] * mag;
    out[2] = bodyZAxisWorld[2] * mag;
    return out;
}

/** Walks ancestors of a raycast hit object to find the owning articulated joint runtime. */
export function resolveHitJoint(
    byObject: ReadonlyMap<THREE.Object3D, JointRuntime>,
    hit: THREE.Object3D | null,
): JointRuntime | null {
    for (let cur = hit; cur; cur = cur.parent) {
        const rt = byObject.get(cur);
        if (rt)
            return rt;
    }
    return null;
}

export interface PlannedCollider {
    spec: KhrColliderSpec;
    position: Vec3;
    quaternion: Quat;
}

export interface PlannedTrigger {
    spec: KhrTriggerSpec;
    position: Vec3;
    quaternion: Quat;
}

export interface PartPlan {
    spec: KhrBodySpec;
    joint: KhrJointSpec;
    parent: PartPlan | null;
    restRelParentPos: Vec3;
    restRelParentQuat: Quat;
    restRelRootPos: Vec3;
    restRelRootQuat: Quat;
    axisParent: Vec3;
    axisChild: Vec3;
    lumpedMass: LumpedMassProps | null;
    colliders: PlannedCollider[];
    triggers: PlannedTrigger[];
}

export interface RootPlan {
    spec: KhrBodySpec;
    sceneInRootPos: Vec3;
    sceneInRootQuat: Quat;
    mountNode: THREE.Object3D;
    mountPosition: Vec3;
    mountQuaternion: Quat;
    lumpedMass: LumpedMassProps | null;
    colliders: PlannedCollider[];
    triggers: PlannedTrigger[];
    parts: PartPlan[];
}

function matrixToRoot(node: THREE.Object3D, sceneRoot: THREE.Object3D): THREE.Matrix4 {
    const out = new THREE.Matrix4();
    for (let cur: THREE.Object3D | null = node; cur && cur !== sceneRoot; cur = cur.parent) {
        if (!cur.parent)
            throw new KhrValidationError(`Node "${node.name}" is detached from bundle.scene`);
        cur.updateMatrix();
        out.premultiply(cur.matrix);
    }
    return out;
}

function isSceneDescendant(node: THREE.Object3D, ancestor: THREE.Object3D): boolean {
    for (let cur: THREE.Object3D | null = node; cur; cur = cur.parent) {
        if (cur === ancestor)
            return true;
    }
    return false;
}

function lowestCommonAncestor(nodes: readonly THREE.Object3D[], sceneRoot: THREE.Object3D): THREE.Object3D {
    let candidate = nodes[0];
    while (candidate && candidate !== sceneRoot) {
        if (nodes.every((n) => isSceneDescendant(n, candidate)))
            return candidate;
        candidate = candidate.parent ?? sceneRoot;
    }
    return sceneRoot;
}

/** Body-owned triggers keyed by owner body node name. Static triggers (owner `null`) are excluded. */
export function groupTriggersByOwner(triggers: readonly KhrTriggerSpec[] | undefined): Map<string, KhrTriggerSpec[]> {
    const out = new Map<string, KhrTriggerSpec[]>();
    for (const t of triggers ?? []) {
        if (t.ownerBodyNodeName === null)
            continue;
        const list = out.get(t.ownerBodyNodeName);
        if (list)
            list.push(t);
        else
            out.set(t.ownerBodyNodeName, [t]);
    }
    return out;
}

/** Places body-local shapes (colliders or triggers) in the mounting body's frame. */
function planLocalPoses<T extends { localPosition: Vec3; localQuaternion: Quat }>(
    items: readonly T[],
    frameQuat?: THREE.Quaternion,
): Array<{ spec: T; position: Vec3; quaternion: Quat }> {
    const one = new THREE.Vector3(1, 1, 1);
    const frameMat = frameQuat ? new THREE.Matrix4().makeRotationFromQuaternion(frameQuat) : null;
    const pos = new THREE.Vector3(), quat = new THREE.Quaternion(), scl = new THREE.Vector3();
    return items.map((spec) => {
        const colQuat = new THREE.Quaternion().fromArray(spec.localQuaternion);
        const local = new THREE.Matrix4().compose(new THREE.Vector3().fromArray(spec.localPosition), colQuat, one);
        if (frameMat)
            local.premultiply(frameMat);
        local.decompose(pos, quat, scl);
        quat.normalize();
        return {
            spec,
            position: [pos.x, pos.y, pos.z],
            quaternion: [quat.x, quat.y, quat.z, quat.w],
        };
    });
}

export function planAssembly(bundle: KhrAssetBundle): RootPlan[] {
    const byName = new Map(bundle.bodies.map((b) => [b.nodeName, b]));
    const triggersByOwner = groupTriggersByOwner(bundle.triggers);
    const rootMemo = new Map<string, KhrBodySpec>();
    const depthMemo = new Map<string, number>();

    const resolveRootAndDepth = (b: KhrBodySpec, visiting = new Set<string>()): { root: KhrBodySpec; depth: number } => {
        const cachedRoot = rootMemo.get(b.nodeName);
        const cachedDepth = depthMemo.get(b.nodeName);
        if (cachedRoot && cachedDepth !== undefined)
            return { root: cachedRoot, depth: cachedDepth };
        if (!b.joint) {
            rootMemo.set(b.nodeName, b);
            depthMemo.set(b.nodeName, 0);
            return { root: b, depth: 0 };
        }
        if (visiting.has(b.nodeName))
            throw new KhrValidationError(`Joint cycle through "${b.nodeName}"`);
        visiting.add(b.nodeName);
        const parent = byName.get(b.joint.connectedNodeName);
        if (!parent) {
            throw new KhrValidationError(`Joint on "${b.nodeName}" targets "${b.joint.connectedNodeName}", which is not a KHR body`);
        }
        const up = resolveRootAndDepth(parent, visiting);
        rootMemo.set(b.nodeName, up.root);
        depthMemo.set(b.nodeName, up.depth + 1);
        return { root: up.root, depth: up.depth + 1 };
    };

    for (const b of bundle.bodies)
        resolveRootAndDepth(b);

    const plans = bundle.bodies
        .filter((b) => !b.joint)
        .map((root): RootPlan => {
            const rootMat = bodyPoseMatrix(root);
            const invRoot = rootMat.clone().invert();
            const descendants = bundle.bodies
                .filter((b) => b.joint && rootMemo.get(b.nodeName) === root)
                .sort((a, b) => (depthMemo.get(a.nodeName) ?? 0) - (depthMemo.get(b.nodeName) ?? 0));

            const partByName = new Map<string, PartPlan>();
            const parts: PartPlan[] = descendants.map((b) => {
                const joint = b.joint!;
                const parent = partByName.get(joint.connectedNodeName) ?? null;
                if (parent && !isSceneDescendant(b.object, parent.spec.object)) {
                    throw new KhrValidationError(`Jointed node "${b.nodeName}" must be a scene-graph descendant of its jointed parent "${joint.connectedNodeName}"`);
                }
                const parentSpec = parent ? parent.spec : root;
                const relParentMat = bodyPoseMatrix(parentSpec).clone().invert().multiply(bodyPoseMatrix(b));
                const relRootMat = invRoot.clone().multiply(bodyPoseMatrix(b));
                const rpPos = new THREE.Vector3(), tmpQ = new THREE.Quaternion(), rpScl = new THREE.Vector3();
                relParentMat.decompose(rpPos, tmpQ, rpScl);
                const rrPos = new THREE.Vector3(), rrQuat = new THREE.Quaternion();
                relRootMat.decompose(rrPos, rrQuat, rpScl);
                rrQuat.normalize();

                const axChildVec = new THREE.Vector3().fromArray(joint.axis).normalize();
                const axParentVec = axChildVec.clone().applyQuaternion(rrQuat).normalize();
                const anchorParent: Vec3 = parent
                    ? [rrPos.x - parent.restRelRootPos[0], rrPos.y - parent.restRelRootPos[1], rrPos.z - parent.restRelRootPos[2]]
                    : [rpPos.x, rpPos.y, rpPos.z];

                const rrQuatTuple: Quat = [rrQuat.x, rrQuat.y, rrQuat.z, rrQuat.w];
                const invPartFrame = new THREE.Matrix4()
                    .compose(new THREE.Vector3().fromArray(b.localPosition), new THREE.Quaternion().fromArray(root.localQuaternion), new THREE.Vector3(1, 1, 1))
                    .invert();
                const lumpedMass = computeLumpedMassProps([b], invPartFrame);
                const colliders = planLocalPoses(b.colliders, rrQuat);
                const triggers = planLocalPoses(triggersByOwner.get(b.nodeName) ?? [], rrQuat);

                const plan: PartPlan = {
                    spec: b,
                    joint,
                    parent,
                    restRelParentPos: anchorParent,
                    restRelParentQuat: rrQuatTuple,
                    restRelRootPos: [rrPos.x, rrPos.y, rrPos.z],
                    restRelRootQuat: rrQuatTuple,
                    axisParent: [axParentVec.x, axParentVec.y, axParentVec.z],
                    axisChild: [axChildVec.x, axChildVec.y, axChildVec.z],
                    lumpedMass,
                    colliders,
                    triggers,
                };
                partByName.set(b.nodeName, plan);
                return plan;
            });

            const lumpedMass = computeLumpedMassProps([root], invRoot);
            const colliders = planLocalPoses(root.colliders);
            const triggers = planLocalPoses(triggersByOwner.get(root.nodeName) ?? []);
            const mountNode = lowestCommonAncestor([root.object, ...descendants.map((d) => d.object)], bundle.scene);
            const mountInRoot = invRoot.clone().multiply(matrixToRoot(mountNode, bundle.scene));

            const scenePos = new THREE.Vector3(), sceneQuat = new THREE.Quaternion(), sceneScl = new THREE.Vector3();
            invRoot.decompose(scenePos, sceneQuat, sceneScl);
            sceneQuat.normalize();
            const mountPos = new THREE.Vector3(), mountQuat = new THREE.Quaternion();
            mountInRoot.decompose(mountPos, mountQuat, sceneScl);
            mountQuat.normalize();

            return {
                spec: root,
                sceneInRootPos: [scenePos.x, scenePos.y, scenePos.z],
                sceneInRootQuat: [sceneQuat.x, sceneQuat.y, sceneQuat.z, sceneQuat.w],
                mountNode,
                mountPosition: [mountPos.x, mountPos.y, mountPos.z],
                mountQuaternion: [mountQuat.x, mountQuat.y, mountQuat.z, mountQuat.w],
                lumpedMass,
                colliders,
                triggers,
                parts,
            };
        });

    for (const a of plans) {
        for (const b of plans) {
            if (a !== b && isSceneDescendant(b.mountNode, a.mountNode)) {
                throw new KhrValidationError(`Root bodies "${a.spec.nodeName}" and "${b.spec.nodeName}" share scene subtree "${a.mountNode.name}"; split them into separate glTF branches`);
            }
        }
    }
    return plans;
}

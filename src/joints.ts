import * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";
import { type JointRuntime, type KhrBreakawaySpec, type KhrJointDriveSpec, type KhrJointSpec, KhrValidationError } from "./types.js";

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
    for (const d of joint.drives) {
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
    const sinHalf = _qRel.x * axisParent[0] + _qRel.y * axisParent[1] + _qRel.z * axisParent[2];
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
}): JointRuntime {
    const { rapier, world, nodeName, role, kind, object, axisParent, anchorParent, limits, drive, breakaway, rapierJoint, parentBody, childBody } = params;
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
    };
    applyClosedLatch(rt);
    return rt;
}

/**
 * Closed + latched panels are held by a rigid [closed, closed] limit (like ecctrl's single-body vehicles),
 * not by the soft position motor, so they cannot sag or ring against the suspension. Open/unlatched restores limits.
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

export function toggleDrivenJoint(rt: JointRuntime): boolean {
    if (rt.detached || rt.drive?.stiffness === undefined)
        return false;
    const limits = rt.limits ?? [0, Math.PI / 2];
    const nextTarget = isJointOpen(rt) ? closedTargetForLimits(limits) : openTargetForLimits(limits);
    rt.applyTarget(nextTarget);
    return true;
}

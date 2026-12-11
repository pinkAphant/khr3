import React, { useCallback, useLayoutEffect, useImperativeHandle, useMemo, useRef, useState } from "react";
import * as THREE from "three";
import { useFrame } from "@react-three/fiber";
import { useRapier, type RapierRigidBody, type RigidBodyProps } from "@react-three/rapier";
import { useCustomGravity } from "@pinkaphant/ecctrl/gravity";
import type { EcctrlVehicleHandle } from "@pinkaphant/ecctrl/vehicle";
import { captureSubtreeOrigins } from "../core/clone.js";
import {
    bodyPoseMatrix,
    computeLumpedMassProps,
    isLiveRapierBody,
    type LumpedMassProps,
    type QuatTuple,
    type Vec3Tuple,
} from "../core/inertia.js";
import {
    ATTACHED_PANEL_INTERACTION_GROUPS,
    allocateVehiclePanelSlot,
    attachedPanelInteractionGroupsForSlot,
    isAttachedPanelInteractionGroups,
    releaseVehiclePanelSlot,
    resolveHitJoint,
} from "../core/assemblyPlan.js";
import { ArticulatedPartBody, type PartRigidBodyInheritedProps, type PlannedCollider } from "../react/KhrAssembly.js";
import {
    type JointRuntime,
    type KhrBodySpec,
    type KhrJointSpec,
    KhrValidationError,
} from "../core/types.js";

export interface KhrVehicleJointsHandle {
    readonly hasJoints: boolean;
    readonly jointNames: readonly string[];
    getBody: (nodeName: string) => RapierRigidBody | null;
    getJointRuntime: (nodeName: string) => JointRuntime | null;
    getJointCoordinate: (nodeName: string) => number | null;
    getJointAngle: (nodeName: string) => number | null;
    resolveHitJoint: (hit: THREE.Object3D | null) => JointRuntime | null;
    setJointTarget: (nodeName: string, target: number) => void;
    setRoleTarget: (role: string, target: number) => void;
    shiftBodies: (dx: number, dy: number, dz: number) => void;
    syncBodiesToParent: () => void;
}

export interface PlannedVehiclePart {
    spec: KhrBodySpec;
    joint: KhrJointSpec;
    parent: PlannedVehiclePart | null;
    restRelParentPos: Vec3Tuple;
    restRelParentQuat: QuatTuple;
    restRelRootPos: Vec3Tuple;
    restRelRootQuat: QuatTuple;
    restRelChassisPos: Vec3Tuple;
    restRelChassisQuat: QuatTuple;
    axisParent: Vec3Tuple;
    axisChild: Vec3Tuple;
    lumpedMass: LumpedMassProps | null;
    colliders: PlannedCollider[];
    userData: Record<string, unknown>;
}

export function mergeVehiclePanelUserData(userData?: RigidBodyProps["userData"]): Record<string, unknown> {
    const base = (userData && typeof userData === "object" ? userData : {}) as Record<string, unknown>;
    const ecctrl = (base.ecctrl && typeof base.ecctrl === "object" ? base.ecctrl : {}) as Record<string, unknown>;
    return {
        ...base,
        ecctrl: {
            ...ecctrl,
            excludeVehicleRay: true,
        },
    };
}

export function planVehicleJointParts(
    bodies: readonly KhrBodySpec[],
    chassisOffset: Vec3Tuple = [0, 0, 0],
    panelInteractionGroups: number = ATTACHED_PANEL_INTERACTION_GROUPS,
    userData?: RigidBodyProps["userData"],
): PlannedVehiclePart[] {
    if (!isAttachedPanelInteractionGroups(panelInteractionGroups)) {
        throw new KhrValidationError(
            `Vehicle panel interaction groups must correspond to slot 1..14, got 0x${(panelInteractionGroups >>> 0).toString(16)}`,
        );
    }
    const panelUserData = mergeVehiclePanelUserData(userData);
    const dyn = bodies.filter((b) => !b.isKinematic);
    const byName = new Map(dyn.map((b) => [b.nodeName, b]));
    const jointed = dyn.filter((b) => b.joint !== null);
    if (jointed.length === 0)
        return [];

    const depthMemo = new Map<string, number>();
    const depthOf = (b: KhrBodySpec, seen = new Set<string>()): number => {
        const hit = depthMemo.get(b.nodeName);
        if (hit !== undefined)
            return hit;
        if (!b.joint) {
            depthMemo.set(b.nodeName, 0);
            return 0;
        }
        if (seen.has(b.nodeName))
            throw new KhrValidationError(`Joint cycle through "${b.nodeName}"`);
        seen.add(b.nodeName);
        const parent = byName.get(b.joint.connectedNodeName);
        if (!parent) {
            throw new KhrValidationError(`Vehicle joint on "${b.nodeName}" targets "${b.joint.connectedNodeName}", which is not a dynamic KHR body`);
        }
        const d = 1 + depthOf(parent, seen);
        depthMemo.set(b.nodeName, d);
        return d;
    };

    jointed.sort((a, b) => depthOf(a) - depthOf(b));
    const one = new THREE.Vector3(1, 1, 1);
    const rpPos = new THREE.Vector3(), rpQuat = new THREE.Quaternion();
    const rcPos = new THREE.Vector3(), rcQuat = new THREE.Quaternion(), scl = new THREE.Vector3();
    const partByName = new Map<string, PlannedVehiclePart>();

    return jointed.map((b) => {
        const joint = b.joint!;
        const parent = partByName.get(joint.connectedNodeName) ?? null;
        const bodyMat = bodyPoseMatrix(b);
        const parentMat = parent ? bodyPoseMatrix(parent.spec) : new THREE.Matrix4();
        parentMat.clone().invert().multiply(bodyMat).decompose(rpPos, rpQuat, scl);
        bodyMat.decompose(rcPos, rcQuat, scl);
        rcQuat.normalize();

        const axChildVec = new THREE.Vector3().fromArray(joint.axis).normalize();
        const axParentVec = axChildVec.clone().applyQuaternion(rcQuat).normalize();
        const restRelPos: Vec3Tuple = [
            rcPos.x + chassisOffset[0], rcPos.y + chassisOffset[1], rcPos.z + chassisOffset[2],
        ];
        const anchorParent: Vec3Tuple = parent
            ? [
                restRelPos[0] - parent.restRelChassisPos[0],
                restRelPos[1] - parent.restRelChassisPos[1],
                restRelPos[2] - parent.restRelChassisPos[2],
            ]
            : [rpPos.x + chassisOffset[0], rpPos.y + chassisOffset[1], rpPos.z + chassisOffset[2]];
        const rcQuatTuple: QuatTuple = [rcQuat.x, rcQuat.y, rcQuat.z, rcQuat.w];
        const invPartFrame = new THREE.Matrix4()
            .compose(new THREE.Vector3().fromArray(b.localPosition), new THREE.Quaternion(), one)
            .invert();
        const lumpedMass = computeLumpedMassProps([b], invPartFrame);
        const frameMat = new THREE.Matrix4().makeRotationFromQuaternion(rcQuat);
        const cPos = new THREE.Vector3(), cQuat = new THREE.Quaternion();
        const colliders: PlannedCollider[] = b.colliders.map((spec) => {
            const colQuat = new THREE.Quaternion().fromArray(spec.localQuaternion);
            const local = new THREE.Matrix4().compose(new THREE.Vector3().fromArray(spec.localPosition), colQuat, one).premultiply(frameMat);
            local.decompose(cPos, cQuat, scl);
            cQuat.normalize();
            return {
                // Older compiled cars use the default attached group as a placeholder.
                spec: spec.collisionGroups === undefined || spec.collisionGroups === ATTACHED_PANEL_INTERACTION_GROUPS
                    ? { ...spec, collisionGroups: panelInteractionGroups } : spec,
                position: [cPos.x, cPos.y, cPos.z],
                quaternion: [cQuat.x, cQuat.y, cQuat.z, cQuat.w],
            };
        });

        const plan: PlannedVehiclePart = {
            spec: b,
            joint,
            parent,
            restRelParentPos: anchorParent,
            restRelParentQuat: rcQuatTuple,
            restRelRootPos: restRelPos,
            restRelRootQuat: rcQuatTuple,
            restRelChassisPos: restRelPos,
            restRelChassisQuat: rcQuatTuple,
            axisParent: [axParentVec.x, axParentVec.y, axParentVec.z],
            axisChild: [axChildVec.x, axChildVec.y, axChildVec.z],
            lumpedMass,
            colliders,
            userData: panelUserData,
        };
        partByName.set(b.nodeName, plan);
        return plan;
    });
}

const _pPos = new THREE.Vector3();
const _pQuat = new THREE.Quaternion();
const _anchor = new THREE.Vector3();

/** A slot belongs to one mount in one Rapier world. Never store it on a shared asset. */
export function useVehicleSlot(required: boolean): number | null {
    const { world } = useRapier();
    const [entry, setEntry] = useState<{ world: object; slot: number } | null>(null);
    useLayoutEffect(() => {
        if (!required) {
            setEntry(null);
            return;
        }
        const slot = allocateVehiclePanelSlot(world);
        setEntry({ world, slot });
        return () => releaseVehiclePanelSlot(world, slot);
    }, [world, required]);
    return required && entry?.world === world ? entry.slot : null;
}

export function KhrVehicleJoints({
    sharedSlot,
    bundleScene,
    bodies,
    vehicleRef,
    spawnPos,
    spawnQuat,
    chassisOffset = [0, 0, 0],
    enableCustomGravity = false,
    linearVelocity,
    angularVelocity,
    gravityScale,
    userData,
    partRigidBodyProps,
    jointsRef,
}: {
    sharedSlot?: number;
    bundleScene: THREE.Object3D;
    bodies: readonly KhrBodySpec[];
    vehicleRef: React.RefObject<EcctrlVehicleHandle | null>;
    spawnPos: readonly [number, number, number];
    spawnQuat: readonly [number, number, number, number];
    chassisOffset?: Vec3Tuple;
    enableCustomGravity?: boolean;
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityScale?: number;
    userData?: RigidBodyProps["userData"];
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    jointsRef?: React.Ref<KhrVehicleJointsHandle>;
}): React.JSX.Element | null {
    const { world } = useRapier();
    const applyGravityField = useCustomGravity((state) => state.applyGravityField);
    const hasJointedBodies = useMemo(() => bodies.some((b) => !b.isKinematic && b.joint !== null), [bodies]);
    const ownSlot = useVehicleSlot(hasJointedBodies && sharedSlot === undefined);
    const panelSlot = sharedSlot ?? ownSlot;
    const panelGroups = panelSlot === null ? ATTACHED_PANEL_INTERACTION_GROUPS : attachedPanelInteractionGroupsForSlot(panelSlot);
    const parts = useMemo(
        () => planVehicleJointParts(bodies, chassisOffset, panelGroups, userData),
        [bodies, chassisOffset, panelGroups, userData],
    );
    const origins = useMemo(
        () => (parts.length > 0 ? captureSubtreeOrigins(parts.map((p) => p.spec.object), bundleScene) : null),
        [parts, bundleScene],
    );
    const bodyMapRef = useRef(new Map<string, RapierRigidBody>());
    const [partBodies, setPartBodies] = useState<ReadonlyMap<string, RapierRigidBody>>(() => new Map());
    const runtimeMapRef = useRef(new Map<string, JointRuntime>());
    const byObjectRef = useRef(new Map<THREE.Object3D, JointRuntime>());

    useFrame(() => {
        if (!enableCustomGravity || parts.length === 0 || world.timestep <= 0)
            return;
        for (const rb of bodyMapRef.current.values()) {
            if (isLiveRapierBody(world, rb) && rb.isDynamic())
                applyGravityField(rb, world.timestep);
        }
    });

    const handleBody = useCallback((nodeName: string, rb: RapierRigidBody | null) => {
        if (rb)
            bodyMapRef.current.set(nodeName, rb);
        else
            bodyMapRef.current.delete(nodeName);
        setPartBodies((prev) => {
            if ((prev.get(nodeName) ?? null) === rb)
                return prev;
            const next = new Map(prev);
            if (rb)
                next.set(nodeName, rb);
            else
                next.delete(nodeName);
            return next;
        });
    }, []);

    const handleJointReady = useCallback((nodeName: string, obj: THREE.Object3D, rt: JointRuntime | null) => {
        if (rt) {
            runtimeMapRef.current.set(nodeName, rt);
            byObjectRef.current.set(obj, rt);
        }
        else {
            runtimeMapRef.current.delete(nodeName);
            byObjectRef.current.delete(obj);
        }
    }, []);

    useImperativeHandle(jointsRef, () => ({
        get hasJoints() {
            return parts.length > 0;
        },
        get jointNames() {
            return parts.map((p) => p.spec.nodeName);
        },
        getBody: (nodeName: string) => bodyMapRef.current.get(nodeName) ?? null,
        getJointRuntime: (nodeName: string) => runtimeMapRef.current.get(nodeName) ?? null,
        getJointCoordinate: (nodeName: string) => runtimeMapRef.current.get(nodeName)?.getCoordinate() ?? null,
        getJointAngle: (nodeName: string) => runtimeMapRef.current.get(nodeName)?.getCoordinate() ?? null,
        resolveHitJoint: (hit: THREE.Object3D | null) => resolveHitJoint(byObjectRef.current, hit),
        setJointTarget: (nodeName: string, target: number) => {
            runtimeMapRef.current.get(nodeName)?.applyTarget(target);
        },
        setRoleTarget: (role: string, target: number) => {
            for (const rt of runtimeMapRef.current.values())
                if (rt.role === role) rt.applyTarget(target);
        },
        shiftBodies: (dx: number, dy: number, dz: number) => {
            for (const part of parts) {
                const rb = bodyMapRef.current.get(part.spec.nodeName);
                const rt = runtimeMapRef.current.get(part.spec.nodeName);
                if (!rb || rt?.detached)
                    continue;
                const t = rb.translation();
                rb.setTranslation({ x: t.x + dx, y: t.y + dy, z: t.z + dz }, true);
            }
        },
        syncBodiesToParent: () => {
            const parent = vehicleRef.current?.body;
            if (!parent)
                return;
            const pt = parent.translation(), pr = parent.rotation(), lv = parent.linvel(), av = parent.angvel();
            _pPos.set(pt.x, pt.y, pt.z);
            _pQuat.set(pr.x, pr.y, pr.z, pr.w);
            for (const part of parts) {
                const rb = bodyMapRef.current.get(part.spec.nodeName);
                const rt = runtimeMapRef.current.get(part.spec.nodeName);
                if (!rb || rt?.detached)
                    continue;
                _anchor.fromArray(part.restRelChassisPos).applyQuaternion(_pQuat).add(_pPos);
                rb.setTranslation({ x: _anchor.x, y: _anchor.y, z: _anchor.z }, true);
                rb.setRotation(pr, true);
                rb.setLinvel(lv, true);
                rb.setAngvel(av, true);
            }
        },
    }), [parts, vehicleRef]);

    const resolveChassisBody = useCallback(() => vehicleRef.current?.body ?? null, [vehicleRef]);

    if (parts.length === 0 || panelSlot === null)
        return null;
    return (
        <>
            {parts.map((part) => (
                <ArticulatedPartBody
                    key={part.spec.nodeName}
                    part={part}
                    rootPos={spawnPos}
                    rootQuat={spawnQuat}
                    linearVelocity={linearVelocity}
                    angularVelocity={angularVelocity}
                    gravityScale={gravityScale}
                    userData={part.userData}
                    partRigidBodyProps={partRigidBodyProps}
                    parentBody={part.parent ? (partBodies.get(part.parent.spec.nodeName) ?? null) : null}
                    resolveParentBody={part.parent ? undefined : resolveChassisBody}
                    origin={origins?.get(part.spec.object)}
                    onBody={handleBody}
                    onJointReady={handleJointReady}
                />
            ))}
        </>
    );
}

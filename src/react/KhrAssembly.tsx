import type RAPIER from "@dimforge/rapier3d-compat";
import React, { useCallback, useEffect, useImperativeHandle, useMemo, useRef } from "react";
import * as THREE from "three";
import { type ThreeElements } from "@react-three/fiber";
import {
    RigidBody,
    useRapier,
    type IntersectionEnterPayload,
    type IntersectionExitPayload,
    type RapierRigidBody,
    type RigidBodyProps,
} from "@react-three/rapier";
import {
    motionProps,
    staticSensors,
    createRapierImpulseJoint,
    planAssembly,
    type PartPlan,
    type PlannedCollider,
    type PlannedTrigger,
    type RootPlan,
} from "../core/assemblyPlan.js";
import { captureSubtreeOrigins, type SubtreeOrigin } from "../core/clone.js";
import {
    assertUnitScale,
    isLiveRapierBody,
} from "../core/inertia.js";
import type { KhrAssetBundle, KhrBodySpec } from "../core/types.js";
import { KhrCollider } from "./KhrCollider.js";
import { BundleSceneHost, MountSubtreeSlot } from "./SceneSlots.js";


type Vec3 = [number, number, number];
type Quat = [number, number, number, number];

interface KhrTriggerHandlers {
    enter?: (triggerNodeName: string, payload: IntersectionEnterPayload) => void;
    exit?: (triggerNodeName: string, payload: IntersectionExitPayload) => void;
}

/** Mounts triggers as pmndrs sensor colliders (`sensor` + `onIntersectionEnter`/`onIntersectionExit`). */
function TriggerSensors({
    body,
    triggers,
    handlers,
}: {
    body: RapierRigidBody | null;
    triggers: readonly PlannedTrigger[];
    handlers?: KhrTriggerHandlers;
}): React.JSX.Element {
    const bound = useMemo(
        () =>
            triggers.map((t) => {
                const name = t.spec.nodeName;
                const enter = handlers?.enter;
                const exit = handlers?.exit;
                return {
                    t,
                    onIntersectionEnter: enter ? (p: IntersectionEnterPayload) => enter(name, p) : undefined,
                    onIntersectionExit: exit ? (p: IntersectionExitPayload) => exit(name, p) : undefined,
                };
            }),
        [triggers, handlers],
    );
    return (
        <>
            {bound.map(({ t, onIntersectionEnter, onIntersectionExit }) => (
                <KhrCollider
                    key={`trigger:${t.spec.nodeName}`}
                    parentBody={body}
                    c={t.spec}
                    position={t.position}
                    quaternion={t.quaternion}
                    sensor
                    onIntersectionEnter={onIntersectionEnter}
                    onIntersectionExit={onIntersectionExit}
                />
            ))}
        </>
    );
}

export type AssemblyRigidBodyProps = Omit<
    RigidBodyProps,
    "type" | "position" | "rotation" | "quaternion" | "colliders" | "children" | "ref" | "mass" | "massProperties"
>;

export type PartRigidBodyInheritedProps = Pick<
    RigidBodyProps,
    "density" | "ccd" | "softCcdPrediction" | "canSleep" | "dominanceGroup" | "linearDamping" | "angularDamping" | "additionalSolverIterations"
>;

function BodyColliders({ colliders, body, density }: {
    colliders: readonly PlannedCollider[];
    body: RapierRigidBody | null;
    density?: number;
}) {
    return <>{colliders.map((col, i) => (
        <KhrCollider key={i} parentBody={body} density={density} c={col.spec} position={col.position} quaternion={col.quaternion} />
    ))}</>;
}

// Rapier adds collider mass to additional mass. Measure the collider defaults
// first for omitted fields, then replace their contribution exactly once.
function useAuthoredMass(body: RapierRigidBody | null, spec: KhrBodySpec, density?: number, basis?: Quat) {
    React.useLayoutEffect(() => {
        if (!body?.isValid() || density !== undefined || spec.isKinematic || spec.hasExplicitMotion === false) return;
        const { mass, centerOfMass, inertiaDiagonal, inertiaOrientation } = spec;
        if (mass === undefined && !centerOfMass && !inertiaDiagonal && !inertiaOrientation) return;
        body.recomputeMassPropertiesFromColliders();
        const original = body.mass();
        const frame = new THREE.Quaternion(...(basis ?? [0, 0, 0, 1] as const));
        const center = centerOfMass ? new THREE.Vector3(...centerOfMass).applyQuaternion(frame) : body.localCom();
        const orientation = inertiaOrientation || inertiaDiagonal
            ? frame.multiply(new THREE.Quaternion(...(inertiaOrientation ?? [0, 0, 0, 1] as const)))
            : body.principalInertiaLocalFrame();
        const inertia = inertiaDiagonal ? new THREE.Vector3(...inertiaDiagonal)
            : new THREE.Vector3().copy(body.principalInertia()).multiplyScalar(original ? (mass ?? original) / original : 1);
        const colliders = Array.from({ length: body.numColliders() }, (_, i) => body.collider(i));
        const densities = colliders.map(c => c.density());
        for (const c of colliders) c.setDensity(0);
        body.setAdditionalMassProperties(mass ?? original, center, inertia, orientation, true);
        body.recomputeMassPropertiesFromColliders();
        return () => {
            if (!body.isValid()) return;
            body.setAdditionalMass(0, true);
            colliders.forEach((c, i) => { if (c.isValid()) c.setDensity(densities[i]); });
            body.recomputeMassPropertiesFromColliders();
        };
    }, [body, spec, density, basis]);
}

function ArticulatedPartBody({
    part,
    rootPos,
    rootQuat,
    parentBody,
    userData,
    partRigidBodyProps,
    origin,
    onBody,
    onJointReady,
    triggerHandlers,
}: {
    part: PartPlan;
    rootPos: readonly [number, number, number];
    rootQuat: readonly [number, number, number, number];
    parentBody: RapierRigidBody | null;
    userData?: RigidBodyProps["userData"];
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    origin?: SubtreeOrigin;
    onBody: (nodeName: string, rb: RapierRigidBody | null) => void;
    onJointReady: (nodeName: string, joint: RAPIER.ImpulseJoint | null) => void;
    triggerHandlers?: KhrTriggerHandlers;
}): React.JSX.Element {
    const { rapier, world } = useRapier();
    const [childBody, setChildBody] = React.useState<RapierRigidBody | null>(null);
    useAuthoredMass(childBody, part.spec, partRigidBodyProps?.density, part.nodeToBody);

    const worldPose = useMemo(() => {
        const rq = new THREE.Quaternion(rootQuat[0], rootQuat[1], rootQuat[2], rootQuat[3]).normalize();
        const pos = new THREE.Vector3().fromArray(part.restRelRootPos).applyQuaternion(rq).add(new THREE.Vector3(rootPos[0], rootPos[1], rootPos[2]));
        return {
            pos: [pos.x, pos.y, pos.z] as Vec3,
            quat: rq.multiply(new THREE.Quaternion(...part.restRelRootQuat)).toArray(),
        };
    }, [part, rootPos, rootQuat]);

    const assignChildRef = useCallback((rb: RapierRigidBody | null) => {
        setChildBody(rb);
        onBody(part.spec.nodeName, rb);
    }, [part.spec.nodeName, onBody]);

    useEffect(() => () => onBody(part.spec.nodeName, null), [part.spec.nodeName, onBody]);

    useEffect(() => {
        if (!parentBody || !childBody || !isLiveRapierBody(world, parentBody) || !isLiveRapierBody(world, childBody))
            return;
        const imp = createRapierImpulseJoint(
            rapier,
            world,
            parentBody,
            childBody,
            part,
        );
        onJointReady(part.spec.nodeName, imp);
        return () => {
            onJointReady(part.spec.nodeName, null);
            if (world.getImpulseJoint(imp.handle) === imp) world.removeImpulseJoint(imp, true);
        };
    }, [rapier, world, part, parentBody, childBody, onJointReady]);

    const rotation = new THREE.Quaternion(...worldPose.quat).multiply(new THREE.Quaternion(...part.nodeToBody));
    return (
        <RigidBody
            {...partRigidBodyProps}
            ref={assignChildRef}
            {...motionProps(part.spec, rotation)}
            position={worldPose.pos}
            quaternion={worldPose.quat}
            colliders={false}
            {...(userData === undefined ? {} : { userData })}
        >
            <MountSubtreeSlot object={part.spec.object} position={[0, 0, 0]} quaternion={part.nodeToBody} origin={origin} />
            <BodyColliders colliders={part.colliders} body={childBody} density={partRigidBodyProps?.density} />
            {part.triggers && part.triggers.length > 0 ? <TriggerSensors body={childBody} triggers={part.triggers} handlers={triggerHandlers} /> : null}
        </RigidBody>
    );
}

function AssemblyRootBody({
    plan,
    bundleScene,
    position,
    quaternion,
    fixedRoot,
    rigidBodyProps,
    partRigidBodyProps,
    onBody,
    onJointReady,
    triggerHandlers,
    children,
}: {
    plan: RootPlan;
    bundleScene: THREE.Object3D;
    position: Vec3;
    quaternion: Quat;
    fixedRoot: boolean;
    rigidBodyProps?: AssemblyRigidBodyProps;
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    onBody: (nodeName: string, rb: RapierRigidBody | null) => void;
    onJointReady: (nodeName: string, joint: RAPIER.ImpulseJoint | null) => void;
    triggerHandlers?: KhrTriggerHandlers;
    children?: React.ReactNode;
}): React.JSX.Element {
    const [rootBody, setRootBody] = React.useState<RapierRigidBody | null>(null);
    const [partBodies, setPartBodies] = React.useState<ReadonlyMap<string, RapierRigidBody>>(() => new Map());

    const partOrigins = useMemo(
        () => (plan.parts.length > 0 ? captureSubtreeOrigins(plan.parts.map((p) => p.spec.object), bundleScene) : null),
        [plan.parts, bundleScene],
    );

    const rootSpec = plan.spec;
    useAuthoredMass(fixedRoot ? null : rootBody, rootSpec, rigidBodyProps?.density);
    const assignRootRef = useCallback((rb: RapierRigidBody | null) => {
        setRootBody(rb);
        onBody(rootSpec.nodeName, rb);
    }, [rootSpec.nodeName, onBody]);

    useEffect(() => () => onBody(rootSpec.nodeName, null), [rootSpec.nodeName, onBody]);

    const handlePartBody = useCallback((nodeName: string, rb: RapierRigidBody | null) => {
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
        onBody(nodeName, rb);
    }, [onBody]);

    return (
        <>
            <RigidBody
                {...rigidBodyProps}
                ref={assignRootRef}
                {...motionProps(rootSpec, new THREE.Quaternion(...quaternion), fixedRoot)}
                position={position}
                quaternion={quaternion}
                colliders={false}
            >
                {children}
                <BodyColliders colliders={plan.colliders} body={rootBody} density={rigidBodyProps?.density} />
                {plan.triggers.length > 0 ? <TriggerSensors body={rootBody} triggers={plan.triggers} handlers={triggerHandlers} /> : null}
            </RigidBody>
            {plan.parts.map((part) => (
                <ArticulatedPartBody
                    key={part.spec.nodeName}
                    part={part}
                    rootPos={position}
                    rootQuat={quaternion}
                    parentBody={part.parent ? (partBodies.get(part.parent.spec.nodeName) ?? null) : rootBody}
                    userData={rigidBodyProps?.userData}
                    partRigidBodyProps={partRigidBodyProps}
                    origin={partOrigins?.get(part.spec.object)}
                    onBody={handlePartBody}
                    onJointReady={onJointReady}
                    triggerHandlers={triggerHandlers}
                />
            ))}
        </>
    );
}

export interface KhrAssemblyHandle {
    readonly jointNames: readonly string[];
    getBody: (nodeName: string) => RapierRigidBody | null;
    getJoint: (nodeName: string) => RAPIER.ImpulseJoint | null;
}

type GroupProps = Omit<ThreeElements["group"], "ref" | "position" | "rotation" | "quaternion" | "scale" | "children">;

export interface KhrAssemblyProps extends GroupProps {
    ref?: React.Ref<KhrAssemblyHandle>;
    bundle: KhrAssetBundle;
    position?: [number, number, number];
    rotation?: [number, number, number];
    quaternion?: [number, number, number, number];
    scale?: ThreeElements["group"]["scale"];
    fixedRoot?: boolean;
    rigidBodyProps?: AssemblyRigidBodyProps;
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    /** A body entered one of the asset's `KHR_physics_rigid_bodies` triggers. */
    onTriggerEnter?: (triggerNodeName: string, payload: IntersectionEnterPayload) => void;
    /** A body left one of the asset's triggers. */
    onTriggerExit?: (triggerNodeName: string, payload: IntersectionExitPayload) => void;
    children?: React.ReactNode;
}

export function KhrAssembly({
    ref,
    bundle,
    position = [0, 0, 0],
    rotation,
    quaternion,
    scale,
    fixedRoot = false,
    rigidBodyProps,
    partRigidBodyProps,
    onTriggerEnter,
    onTriggerExit,
    children,
    ...groupProps
}: KhrAssemblyProps): React.JSX.Element {
    assertUnitScale(scale, "KhrAssembly");

    const { world } = useRapier();
    const plans = useMemo(() => planAssembly(bundle, world), [bundle, world]);
    const origins = useMemo(
        () => (plans.length > 1 ? captureSubtreeOrigins(plans.map((p) => p.mountNode), bundle.scene) : null),
        [plans, bundle.scene],
    );

    const [px, py, pz] = position;
    const [rx, ry, rz] = rotation ?? [0, 0, 0];
    const hasQuat = quaternion !== undefined;
    const qx = quaternion?.[0] ?? 0;
    const qy = quaternion?.[1] ?? 0;
    const qz = quaternion?.[2] ?? 0;
    const qw = quaternion?.[3] ?? 1;
    const spawnQuat = useMemo(
        () => (hasQuat ? new THREE.Quaternion(qx, qy, qz, qw).normalize() : new THREE.Quaternion().setFromEuler(new THREE.Euler(rx, ry, rz))),
        [hasQuat, qx, qy, qz, qw, rx, ry, rz],
    );

    const rootPoses = useMemo(
        () =>
            plans.map((p) => {
                const pos = new THREE.Vector3().fromArray(p.spec.localPosition).applyQuaternion(spawnQuat).add(new THREE.Vector3(px, py, pz));
                const quat = spawnQuat.clone().multiply(new THREE.Quaternion().fromArray(p.spec.localQuaternion));
                return {
                    position: [pos.x, pos.y, pos.z] as Vec3,
                    quaternion: [quat.x, quat.y, quat.z, quat.w] as Quat,
                };
            }),
        [plans, spawnQuat, px, py, pz],
    );

    const bodiesRef = useRef(new Map<string, RapierRigidBody>());
    const triggerHandlers = useMemo(() => ({ enter: onTriggerEnter, exit: onTriggerExit }), [onTriggerEnter, onTriggerExit]);
    const staticTriggers = useMemo(() => staticSensors(bundle, world), [bundle, world]);
    const [staticBody, setStaticBody] = React.useState<RapierRigidBody | null>(null);
    const staticTriggerBody = staticTriggers.length > 0
        ? (
            <RigidBody ref={setStaticBody} type="fixed" colliders={false} position={position} quaternion={[spawnQuat.x, spawnQuat.y, spawnQuat.z, spawnQuat.w]}>
                <TriggerSensors body={staticBody} triggers={staticTriggers} handlers={triggerHandlers} />
            </RigidBody>
        )
        : null;
    const jointsRef = useRef(new Map<string, RAPIER.ImpulseJoint>());

    const handleBody = useCallback((nodeName: string, rb: RapierRigidBody | null) => {
        if (rb)
            bodiesRef.current.set(nodeName, rb);
        else
            bodiesRef.current.delete(nodeName);
    }, []);

    const handleJointReady = useCallback((nodeName: string, joint: RAPIER.ImpulseJoint | null) => {
        if (joint) jointsRef.current.set(nodeName, joint);
        else jointsRef.current.delete(nodeName);
    }, []);

    const handle = useMemo<KhrAssemblyHandle>(() => ({
        get jointNames() {
            return [...jointsRef.current.keys()];
        },
        getBody: (nodeName: string) => bodiesRef.current.get(nodeName) ?? null,
        getJoint: (nodeName: string) => jointsRef.current.get(nodeName) ?? null,
    }), []);

    useImperativeHandle(ref, () => handle, [handle]);

    if (plans.length === 1) {
        const plan = plans[0];
        return (
            <group {...groupProps}>
                <AssemblyRootBody
                    key={`${bundle.scene.uuid}:${plan.spec.nodeName}`}
                    plan={plan}
                    bundleScene={bundle.scene}
                    position={rootPoses[0].position}
                    quaternion={rootPoses[0].quaternion}
                    fixedRoot={fixedRoot}
                    rigidBodyProps={rigidBodyProps}
                    partRigidBodyProps={partRigidBodyProps}
                    onBody={handleBody}
                    onJointReady={handleJointReady}
                    triggerHandlers={triggerHandlers}
                >
                    <group position={plan.sceneInRootPos} quaternion={plan.sceneInRootQuat}>
                        <BundleSceneHost bundle={bundle} owner="KhrAssembly" />
                        {children}
                    </group>
                </AssemblyRootBody>
                {staticTriggerBody}
            </group>
        );
    }

    return (
        <group {...groupProps}>
            <group position={position} quaternion={[spawnQuat.x, spawnQuat.y, spawnQuat.z, spawnQuat.w]}>
                <BundleSceneHost bundle={bundle} owner="KhrAssembly" />
                {children}
            </group>
            {plans.map((plan, idx) => (
                <AssemblyRootBody
                    key={`${bundle.scene.uuid}:${plan.spec.nodeName}`}
                    plan={plan}
                    bundleScene={bundle.scene}
                    position={rootPoses[idx].position}
                    quaternion={rootPoses[idx].quaternion}
                    fixedRoot={fixedRoot}
                    rigidBodyProps={rigidBodyProps}
                    partRigidBodyProps={partRigidBodyProps}
                    onBody={handleBody}
                    onJointReady={handleJointReady}
                    triggerHandlers={triggerHandlers}
                >
                    <MountSubtreeSlot
                        object={plan.mountNode}
                        position={plan.mountPosition}
                        quaternion={plan.mountQuaternion}
                        origin={origins?.get(plan.mountNode)}
                    />
                </AssemblyRootBody>
            ))}
            {staticTriggerBody}
        </group>
    );
}

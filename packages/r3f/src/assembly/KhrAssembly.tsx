import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import React, { useCallback, useEffect, useImperativeHandle, useMemo, useRef } from "react";
import * as THREE from "three";
import { type ThreeElements } from "@react-three/fiber";
import {
    RigidBody,
    useRapier,
    useFixedJoint,
    useImpulseJoint,
    usePrismaticJoint,
    useRevoluteJoint,
    useSphericalJoint,
    type IntersectionEnterPayload,
    type IntersectionExitPayload,
    type RapierRigidBody,
    type RigidBodyProps,
} from "@pinkaphant/react-three-rapier";
import {
    motionProps,
    genericJointData,
    configureJoint,
    staticSensors,
    type JointPlan,
    planAssembly,
    type PartPlan,
    type PlannedCollider,
    type PlannedTrigger,
    type RootPlan,
} from "./assemblyPlan.js";
import { captureSubtreeOrigins, type SubtreeOrigin } from "@khr3/core/bundle";
import { assertUnitScale } from "@khr3/core/bundle";
import { isLiveRapierBody } from "./liveBody.js";
import { applyBodyMotion } from "../KhrGlb.js";
import type { KhrBodySpec, KhrAssetBundle } from "@khr3/core/bundle";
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

function BodyColliders({ spec, basis, colliders, body, density }: {
    spec: KhrBodySpec;
    basis?: Quat;
    colliders: readonly PlannedCollider[];
    body: RapierRigidBody | null;
    density?: number;
}) {
    const { rapier, world } = useRapier();
    useEffect(() => {
        if (!body || !isLiveRapierBody(world, body) || !body.isDynamic()) return;
        // Rapier integrates the compound when KHR omits mass properties. A
        // rotated child basis also rotates its local CoM and principal axes.
        const rotation = new THREE.Quaternion(...(basis ?? [0, 0, 0, 1]));
        const motion = {
            mass: spec.mass,
            centerOfMass: spec.centerOfMass && new THREE.Vector3(...spec.centerOfMass).applyQuaternion(rotation).toArray(),
            inertiaDiagonal: spec.inertiaDiagonal,
            inertiaOrientation: spec.inertiaDiagonal || spec.inertiaOrientation
                ? rotation.multiply(new THREE.Quaternion(...(spec.inertiaOrientation ?? [0,0,0,1]))).toArray()
                : undefined,
        };
        const hasMaterial = colliders.some(c => c.spec.density !== undefined);
        applyBodyMotion(rapier, body, motion, new THREE.Vector3(1,1,1), density !== undefined, false, false, hasMaterial);
    }, [rapier, world, body, spec, basis, colliders, density]);
    return <>{colliders.map((col, i) => (
        <KhrCollider key={i} parentBody={body} density={density} c={col.spec} position={col.position} quaternion={col.quaternion} />
    ))}</>;
}

function ArticulatedPartBody({
    part,
    rootPos,
    rootQuat,
    userData,
    partRigidBodyProps,
    origin,
    onBody,
    triggerHandlers,
}: {
    part: PartPlan;
    rootPos: readonly [number, number, number];
    rootQuat: readonly [number, number, number, number];
    userData?: RigidBodyProps["userData"];
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    origin?: SubtreeOrigin;
    onBody: (nodeName: string, rb: RapierRigidBody | null) => void;
    triggerHandlers?: KhrTriggerHandlers;
}): React.JSX.Element {
    const [childBody, setChildBody] = React.useState<RapierRigidBody | null>(null);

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
            <BodyColliders spec={part.spec} basis={part.nodeToBody} colliders={part.colliders} body={childBody} density={partRigidBodyProps?.density} />
            {part.triggers && part.triggers.length > 0 ? <TriggerSensors body={childBody} triggers={part.triggers} handlers={triggerHandlers} /> : null}
        </RigidBody>
    );
}

interface JointProps {
    plan: JointPlan;
    first: React.RefObject<RapierRigidBody>;
    second: React.RefObject<RapierRigidBody>;
    onJointReady: (name: string, joint: RAPIER.ImpulseJoint | null) => void;
}

// The PMNDRS hook owns creation and disposal. Only apply KHR-specific settings here.
function useJointSettings({ plan, onJointReady }: JointProps, ref: React.RefObject<RAPIER.ImpulseJoint | undefined>) {
    const { rapier, world } = useRapier();
    useEffect(() => {
        const joint = ref.current;
        if (!joint) return;
        configureJoint(rapier, world, plan, joint);
        onJointReady(plan.name, joint);
        return () => onJointReady(plan.name, null);
    }, [plan, onJointReady, rapier, world, ref]);
}

function GenericJoint(props: JointProps) {
    const { rapier } = useRapier();
    const params = useMemo(() => genericJointData(rapier, props.plan), [rapier, props.plan]);
    const joint = useImpulseJoint(props.first, props.second, params);
    useJointSettings(props, joint);
    return null;
}

function FixedJoint(props: JointProps) {
    const { a, b, frame, other } = props.plan;
    const joint = useFixedJoint(props.first, props.second, [a, frame, b, other]);
    useJointSettings(props, joint);
    return null;
}

function SphericalJoint(props: JointProps) {
    const { a, b } = props.plan;
    const joint = useSphericalJoint(props.first, props.second, [a, b]);
    useJointSettings(props, joint);
    return null;
}

function RevoluteJoint(props: JointProps) {
    const { a, b, axis } = props.plan;
    const joint = useRevoluteJoint(props.first, props.second, [a, b, axis]);
    useJointSettings(props, joint);
    return null;
}

function PrismaticJoint(props: JointProps) {
    const { a, b, axis } = props.plan;
    const joint = usePrismaticJoint(props.first, props.second, [a, b, axis]);
    useJointSettings(props, joint);
    return null;
}

const jointComponents = {
    fixed: FixedJoint,
    revolute: RevoluteJoint,
    prismatic: PrismaticJoint,
    spherical: SphericalJoint,
    generic: GenericJoint,
};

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
    const { world } = useRapier();
    const [rootBody, setRootBody] = React.useState<RapierRigidBody | null>(null);
    const [partBodies, setPartBodies] = React.useState<ReadonlyMap<string, RapierRigidBody>>(() => new Map());

    const partOrigins = useMemo(
        () => (plan.parts.length > 0 ? captureSubtreeOrigins(plan.parts.map((p) => p.spec.object), bundleScene) : null),
        [plan.parts, bundleScene],
    );

    const rootSpec = plan.spec;
    const bodyFor = (name: string) => name === rootSpec.nodeName ? rootBody : partBodies.get(name);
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
                <BodyColliders spec={rootSpec} colliders={plan.colliders} body={rootBody} density={rigidBodyProps?.density} />
                {plan.triggers.length > 0 ? <TriggerSensors body={rootBody} triggers={plan.triggers} handlers={triggerHandlers} /> : null}
            </RigidBody>
            {plan.parts.map((part) => (
                <ArticulatedPartBody
                    key={`part:${part.spec.nodeName}`}
                    part={part}
                    rootPos={position}
                    rootQuat={quaternion}
                    userData={rigidBodyProps?.userData}
                    partRigidBodyProps={partRigidBodyProps}
                    origin={partOrigins?.get(part.spec.object)}
                    onBody={handlePartBody}
                    triggerHandlers={triggerHandlers}
                />
            ))}
            {plan.links.map(link => {
                const first = bodyFor(link.joint.connectedNodeName);
                const second = bodyFor(link.joint.nodeName);
                if (!first || !second || !isLiveRapierBody(world, first) || !isLiveRapierBody(world, second))
                    return null;
                const Joint = jointComponents[link.joint.kind];
                // PMNDRS 2.2 captures anchors and refs at mount. Remount for new endpoints or frames.
                const key = `joint:${link.key}:${first.handle}:${second.handle}`;
                return <Joint key={key} plan={link} first={{ current: first }} second={{ current: second }}
                    onJointReady={onJointReady} />;
            })}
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
    onBody?: (name: string, body: RapierRigidBody | null) => void;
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
    onBody,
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
        onBody?.(nodeName, rb);
    }, [onBody]);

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

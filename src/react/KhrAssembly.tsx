import React, { useCallback, useContext, useEffect, useLayoutEffect, useMemo, useRef } from "react";
import * as THREE from "three";
import { useFrame, type ThreeElements } from "@react-three/fiber";
import {
    RigidBody,
    useRapier,
    type IntersectionEnterPayload,
    type IntersectionExitPayload,
    type RapierRigidBody,
    type RigidBodyProps,
} from "@react-three/rapier";
import {
    buildJointRuntime,
    createRapierImpulseJoint,
    planAssembly,
    resolveHitJoint,
    type PartPlan,
    type PlannedCollider,
    type PlannedTrigger,
    type RootPlan,
} from "../core/assemblyPlan.js";
import { captureSubtreeOrigins, type SubtreeOrigin } from "../core/clone.js";
import {
    applyRapierBodyMass,
    assertSceneIdentityWorldScale,
    assertUnitScale,
    bodyPoseMatrix,
    isLiveRapierBody,
    type LumpedMassProps,
} from "../core/inertia.js";
import type { JointRuntime, KhrAssetBundle, KhrBodySpec, KhrColliderSpec, KhrJointSpec } from "../core/types.js";
import { JointRegistryContext, assignRef } from "./context.js";
import { KhrCollider } from "./KhrCollider.js";
import { BundleSceneHost, MountSubtreeSlot } from "./SceneSlots.js";

export { planAssembly, type PartPlan, type PlannedCollider, type PlannedTrigger, type RootPlan };

type Vec3 = [number, number, number];
type Quat = [number, number, number, number];

/** Trigger callbacks, already filtered so a trigger never reports bodies of its own assembly. */
export interface KhrTriggerHandlers {
    enter?: (triggerNodeName: string, payload: IntersectionEnterPayload) => void;
    exit?: (triggerNodeName: string, payload: IntersectionExitPayload) => void;
}

/** Mounts triggers as pmndrs sensor colliders (`sensor` + `onIntersectionEnter`/`onIntersectionExit`). */
export function TriggerSensors({
    triggers,
    handlers,
}: {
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

/** Wraps user trigger callbacks so events from the assembly's own bodies are dropped. */
export function useSelfFilteredTriggerHandlers(
    ownBodies: { readonly current: ReadonlyMap<string, RapierRigidBody> },
    onTriggerEnter?: (triggerNodeName: string, payload: IntersectionEnterPayload) => void,
    onTriggerExit?: (triggerNodeName: string, payload: IntersectionExitPayload) => void,
): KhrTriggerHandlers | undefined {
    return useMemo(() => {
        if (!onTriggerEnter && !onTriggerExit)
            return undefined;
        const isOwn = (other: { rigidBody?: RapierRigidBody }): boolean => {
            const rb = other.rigidBody;
            if (!rb)
                return false;
            for (const own of ownBodies.current.values()) {
                if (own.handle === rb.handle)
                    return true;
            }
            return false;
        };
        return {
            ...(onTriggerEnter ? { enter: (n: string, p: IntersectionEnterPayload) => { if (!isOwn(p.other)) onTriggerEnter(n, p); } } : {}),
            ...(onTriggerExit ? { exit: (n: string, p: IntersectionExitPayload) => { if (!isOwn(p.other)) onTriggerExit(n, p); } } : {}),
        };
    }, [ownBodies, onTriggerEnter, onTriggerExit]);
}

export type AssemblyRigidBodyProps = Omit<
    RigidBodyProps,
    "type" | "position" | "rotation" | "quaternion" | "colliders" | "children" | "ref"
>;

export type PartRigidBodyInheritedProps = Pick<
    RigidBodyProps,
    "ccd" | "softCcdPrediction" | "canSleep" | "dominanceGroup" | "linearDamping" | "angularDamping" | "additionalSolverIterations"
>;

function pickPartRigidBodyProps(
    base?: AssemblyRigidBodyProps,
    override?: PartRigidBodyInheritedProps,
): PartRigidBodyInheritedProps {
    const out: PartRigidBodyInheritedProps = {};
    const ccd = override?.ccd ?? base?.ccd;
    const softCcdPrediction = override?.softCcdPrediction ?? base?.softCcdPrediction;
    const canSleep = override?.canSleep ?? base?.canSleep;
    const dominanceGroup = override?.dominanceGroup ?? base?.dominanceGroup;
    const linearDamping = override?.linearDamping ?? base?.linearDamping;
    const angularDamping = override?.angularDamping ?? base?.angularDamping;
    const additionalSolverIterations = override?.additionalSolverIterations ?? base?.additionalSolverIterations;
    if (ccd !== undefined) out.ccd = ccd;
    if (softCcdPrediction !== undefined) out.softCcdPrediction = softCcdPrediction;
    if (canSleep !== undefined) out.canSleep = canSleep;
    if (dominanceGroup !== undefined) out.dominanceGroup = dominanceGroup;
    if (linearDamping !== undefined) out.linearDamping = linearDamping;
    if (angularDamping !== undefined) out.angularDamping = angularDamping;
    if (additionalSolverIterations !== undefined) out.additionalSolverIterations = additionalSolverIterations;
    return out;
}

type RAPIER_RigidBodyLike = { readonly handle: number };

export function ArticulatedPartBody({
    part,
    rootPos,
    rootQuat,
    linearVelocity,
    angularVelocity,
    gravityScale,
    parentBody,
    resolveParentBody,
    userData,
    partRigidBodyProps,
    origin,
    onBody,
    onJointReady,
    triggerHandlers,
}: {
    part: {
        readonly spec: KhrBodySpec;
        readonly joint: KhrJointSpec;
        readonly restRelParentPos: Vec3;
        readonly restRelParentQuat: Quat;
        readonly restRelRootPos: Vec3;
        readonly restRelRootQuat: Quat;
        readonly axisParent: Vec3;
        readonly axisChild: Vec3;
        readonly lumpedMass: LumpedMassProps | null;
        readonly colliders: readonly PlannedCollider[];
        readonly triggers?: readonly PlannedTrigger[];
    };
    rootPos: readonly [number, number, number];
    rootQuat: readonly [number, number, number, number];
    linearVelocity?: [number, number, number];
    angularVelocity?: [number, number, number];
    gravityScale?: number;
    parentBody: RAPIER_RigidBodyLike | null;
    resolveParentBody?: () => RAPIER_RigidBodyLike | null;
    userData?: RigidBodyProps["userData"];
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    origin?: SubtreeOrigin;
    onBody: (nodeName: string, rb: RapierRigidBody | null) => void;
    onJointReady: (nodeName: string, obj: THREE.Object3D, rt: JointRuntime | null) => void;
    triggerHandlers?: KhrTriggerHandlers;
}): React.JSX.Element {
    const { rapier, world } = useRapier();
    const registry = useContext(JointRegistryContext);
    const rtRef = useRef<JointRuntime | null>(null);
    const [childBody, setChildBody] = React.useState<RapierRigidBody | null>(null);

    const worldPose = useMemo(() => {
        const rq = new THREE.Quaternion(rootQuat[0], rootQuat[1], rootQuat[2], rootQuat[3]).normalize();
        const pos = new THREE.Vector3().fromArray(part.restRelRootPos).applyQuaternion(rq).add(new THREE.Vector3(rootPos[0], rootPos[1], rootPos[2]));
        return {
            pos: [pos.x, pos.y, pos.z] as Vec3,
            quat: [rq.x, rq.y, rq.z, rq.w] as Quat,
        };
    }, [part.restRelRootPos, rootPos, rootQuat]);

    const assignChildRef = useCallback((rb: RapierRigidBody | null) => {
        setChildBody(rb);
        onBody(part.spec.nodeName, rb);
    }, [part.spec.nodeName, onBody]);

    useEffect(() => () => onBody(part.spec.nodeName, null), [part.spec.nodeName, onBody]);

    useEffect(() => {
        if (childBody && part.lumpedMass && isLiveRapierBody(world, childBody))
            applyRapierBodyMass(childBody, part.lumpedMass, world);
    }, [world, childBody, part.lumpedMass]);

    useEffect(() => {
        const effParent = parentBody ?? resolveParentBody?.() ?? null;
        if (!effParent || !childBody || !isLiveRapierBody(world, effParent) || !isLiveRapierBody(world, childBody))
            return;
        const imp = createRapierImpulseJoint(
            rapier,
            world,
            effParent as RapierRigidBody,
            childBody,
            part.joint,
            part.restRelParentPos,
            [0, 0, 0],
            part.axisParent,
            part.axisChild,
            part.restRelParentQuat,
        );
        const rt = buildJointRuntime({
            rapier,
            world,
            nodeName: part.spec.nodeName,
            role: part.joint.role,
            kind: part.joint.kind,
            object: part.spec.object,
            axisParent: part.axisParent,
            anchorParent: part.restRelParentPos,
            limits: part.joint.limits,
            drive: part.joint.drive,
            breakaway: part.spec.breakaway,
            rapierJoint: imp,
            parentBody: effParent as RapierRigidBody,
            childBody,
            restRelParentQuat: part.restRelParentQuat,
            rebuildJoint: () =>
                createRapierImpulseJoint(
                    rapier,
                    world,
                    effParent as RapierRigidBody,
                    childBody,
                    part.joint,
                    part.restRelParentPos,
                    [0, 0, 0],
                    part.axisParent,
                    part.axisChild,
                    part.restRelParentQuat,
                ),
        });
        rtRef.current = rt;
        registry?.add(rt);
        onJointReady(rt.nodeName, part.spec.object, rt);
        return () => {
            rtRef.current = null;
            registry?.delete(rt);
            onJointReady(rt.nodeName, part.spec.object, null);
            if (rt.rapierJoint && world.getImpulseJoint(rt.rapierJoint.handle) === rt.rapierJoint)
                world.removeImpulseJoint(rt.rapierJoint, true);
        };
    }, [rapier, world, part, parentBody, resolveParentBody, childBody, registry, onJointReady]);

    const onForce = useMemo(
        () =>
            part.spec.breakaway
                ? (p: { totalForceMagnitude: number }) => {
                    if (world.timestep > 0)
                        rtRef.current?.applyImpactImpulse(p.totalForceMagnitude * world.timestep);
                }
                : undefined,
        [part.spec.breakaway, world],
    );

    const linVel = part.spec.linearVelocity ?? linearVelocity;
    const angVel = part.spec.angularVelocity ?? angularVelocity;
    const gravScale = part.spec.gravityFactor ?? gravityScale;

    return (
        <RigidBody
            {...partRigidBodyProps}
            ref={assignChildRef}
            type={part.spec.isKinematic ? "kinematicPosition" : "dynamic"}
            position={worldPose.pos}
            quaternion={worldPose.quat}
            colliders={false}
            onContactForce={onForce}
            {...(userData === undefined ? {} : { userData })}
            {...(linVel ? { linearVelocity: linVel } : {})}
            {...(angVel ? { angularVelocity: angVel } : {})}
            {...(gravScale === undefined ? {} : { gravityScale: gravScale })}
        >
            <MountSubtreeSlot object={part.spec.object} position={[0, 0, 0]} quaternion={part.restRelRootQuat} origin={origin} />
            {part.colliders.map((col, cIdx) => (
                <KhrCollider
                    key={`${part.spec.nodeName}:${cIdx}`}
                    c={col.spec}
                    position={col.position}
                    quaternion={col.quaternion}
                />
            ))}
            {part.triggers && part.triggers.length > 0 ? <TriggerSensors triggers={part.triggers} handlers={triggerHandlers} /> : null}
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
    onJointReady: (nodeName: string, obj: THREE.Object3D, rt: JointRuntime | null) => void;
    triggerHandlers?: KhrTriggerHandlers;
    children?: React.ReactNode;
}): React.JSX.Element {
    const { world } = useRapier();
    const [rootBody, setRootBody] = React.useState<RapierRigidBody | null>(null);
    const [partBodies, setPartBodies] = React.useState<ReadonlyMap<string, RapierRigidBody>>(() => new Map());

    const inheritedPartProps = useMemo(
        () => pickPartRigidBodyProps(rigidBodyProps, partRigidBodyProps),
        [rigidBodyProps, partRigidBodyProps],
    );

    const partOrigins = useMemo(
        () => (plan.parts.length > 0 ? captureSubtreeOrigins(plan.parts.map((p) => p.spec.object), bundleScene) : null),
        [plan.parts, bundleScene],
    );

    const rootSpec = plan.spec;
    const assignRootRef = useCallback((rb: RapierRigidBody | null) => {
        setRootBody(rb);
        onBody(rootSpec.nodeName, rb);
    }, [rootSpec.nodeName, onBody]);

    useEffect(() => () => onBody(rootSpec.nodeName, null), [rootSpec.nodeName, onBody]);

    useEffect(() => {
        if (rootBody && plan.lumpedMass && isLiveRapierBody(world, rootBody))
            applyRapierBodyMass(rootBody, plan.lumpedMass, world);
    }, [world, rootBody, plan.lumpedMass]);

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

    const bodyType = rootSpec.isKinematic ? (fixedRoot ? "fixed" : "kinematicPosition") : "dynamic";

    return (
        <>
            <RigidBody
                {...rigidBodyProps}
                ref={assignRootRef}
                type={bodyType}
                position={position}
                quaternion={quaternion}
                colliders={false}
                {...(rootSpec.linearVelocity ? { linearVelocity: rootSpec.linearVelocity } : {})}
                {...(rootSpec.angularVelocity ? { angularVelocity: rootSpec.angularVelocity } : {})}
                {...(rootSpec.gravityFactor === undefined ? {} : { gravityScale: rootSpec.gravityFactor })}
            >
                {children}
                {plan.colliders.map((col, idx) => (
                    <KhrCollider key={`r${idx}`} c={col.spec} position={col.position} quaternion={col.quaternion} />
                ))}
                {plan.triggers.length > 0 ? <TriggerSensors triggers={plan.triggers} handlers={triggerHandlers} /> : null}
            </RigidBody>
            {plan.parts.map((part) => (
                <ArticulatedPartBody
                    key={part.spec.nodeName}
                    part={part}
                    rootPos={position}
                    rootQuat={quaternion}
                    linearVelocity={rootSpec.linearVelocity}
                    angularVelocity={rootSpec.angularVelocity}
                    gravityScale={rootSpec.gravityFactor}
                    parentBody={part.parent ? (partBodies.get(part.parent.spec.nodeName) ?? null) : rootBody}
                    userData={rigidBodyProps?.userData}
                    partRigidBodyProps={inheritedPartProps}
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
    getJointRuntime: (nodeName: string) => JointRuntime | null;
    getJointCoordinate: (nodeName: string) => number | null;
    resolveHitJoint: (hit: THREE.Object3D | null) => JointRuntime | null;
    setJointTarget: (nodeName: string, target: number) => void;
    setRoleTarget: (role: string, target: number) => void;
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
    enableCustomGravity?: boolean;
    applyGravityField?: (body: RapierRigidBody, dt: number) => void;
    rigidBodyProps?: AssemblyRigidBodyProps;
    partRigidBodyProps?: PartRigidBodyInheritedProps;
    /** A body entered one of the asset's `KHR_physics_rigid_bodies` triggers. Never fires for this assembly's own bodies. */
    onTriggerEnter?: (triggerNodeName: string, payload: IntersectionEnterPayload) => void;
    /** A body left one of the asset's triggers. Never fires for this assembly's own bodies. */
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
    enableCustomGravity,
    applyGravityField,
    rigidBodyProps,
    partRigidBodyProps,
    onTriggerEnter,
    onTriggerExit,
    children,
    ...groupProps
}: KhrAssemblyProps): React.JSX.Element {
    assertUnitScale(scale, "KhrAssembly");
    useMemo(() => assertSceneIdentityWorldScale(bundle.scene), [bundle]);

    const customGravityEnabled = (enableCustomGravity ?? Boolean(applyGravityField)) && Boolean(applyGravityField);
    const plans = useMemo(() => planAssembly(bundle), [bundle]);
    const isStaticMultiRootCompound = useMemo(
        () => fixedRoot && plans.length > 1 && plans.every((p) => p.spec.isKinematic && p.parts.length === 0),
        [fixedRoot, plans],
    );

    const compoundColliders = useMemo(() => {
        if (!isStaticMultiRootCompound)
            return null;
        const one = new THREE.Vector3(1, 1, 1);
        const pos = new THREE.Vector3(), quat = new THREE.Quaternion(), scl = new THREE.Vector3();
        const out: Array<{ key: string; spec: KhrColliderSpec; position: Vec3; quaternion: Quat }> = [];
        for (const p of plans) {
            const bMat = bodyPoseMatrix(p.spec);
            for (let idx = 0; idx < p.spec.colliders.length; idx++) {
                const c = p.spec.colliders[idx];
                const cMat = new THREE.Matrix4().compose(
                    new THREE.Vector3().fromArray(c.localPosition),
                    new THREE.Quaternion().fromArray(c.localQuaternion),
                    one,
                );
                bMat.clone().multiply(cMat).decompose(pos, quat, scl);
                quat.normalize();
                out.push({
                    key: `${p.spec.nodeName}:${idx}`,
                    spec: c,
                    position: [pos.x, pos.y, pos.z],
                    quaternion: [quat.x, quat.y, quat.z, quat.w],
                });
            }
        }
        return out;
    }, [isStaticMultiRootCompound, plans]);

    const compoundTriggers = useMemo<PlannedTrigger[] | null>(() => {
        if (!isStaticMultiRootCompound)
            return null;
        const one = new THREE.Vector3(1, 1, 1);
        const pos = new THREE.Vector3(), quat = new THREE.Quaternion(), scl = new THREE.Vector3();
        const out: PlannedTrigger[] = [];
        for (const p of plans) {
            const bMat = bodyPoseMatrix(p.spec);
            for (const t of p.triggers) {
                const tMat = new THREE.Matrix4().compose(
                    new THREE.Vector3().fromArray(t.spec.localPosition),
                    new THREE.Quaternion().fromArray(t.spec.localQuaternion),
                    one,
                );
                bMat.clone().multiply(tMat).decompose(pos, quat, scl);
                quat.normalize();
                out.push({ spec: t.spec, position: [pos.x, pos.y, pos.z], quaternion: [quat.x, quat.y, quat.z, quat.w] });
            }
        }
        return out;
    }, [isStaticMultiRootCompound, plans]);

    const origins = useMemo(
        () => (!isStaticMultiRootCompound && plans.length > 1 ? captureSubtreeOrigins(plans.map((p) => p.mountNode), bundle.scene) : null),
        [isStaticMultiRootCompound, plans, bundle.scene],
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
    const triggerHandlers = useSelfFilteredTriggerHandlers(bodiesRef, onTriggerEnter, onTriggerExit);
    const staticTriggers = useMemo<PlannedTrigger[]>(
        () =>
            (bundle.triggers ?? [])
                .filter((t) => t.ownerBodyNodeName === null)
                .map((t) => ({ spec: t, position: t.localPosition, quaternion: t.localQuaternion })),
        [bundle.triggers],
    );
    const staticTriggerBody = staticTriggers.length > 0
        ? (
            <RigidBody type="fixed" colliders={false} position={position} quaternion={[spawnQuat.x, spawnQuat.y, spawnQuat.z, spawnQuat.w]}>
                <TriggerSensors triggers={staticTriggers} handlers={triggerHandlers} />
            </RigidBody>
        )
        : null;
    const jointsRef = useRef(new Map<string, JointRuntime>());
    const byObjectRef = useRef(new Map<THREE.Object3D, JointRuntime>());

    const handleBody = useCallback((nodeName: string, rb: RapierRigidBody | null) => {
        if (rb)
            bodiesRef.current.set(nodeName, rb);
        else
            bodiesRef.current.delete(nodeName);
    }, []);

    const handleJointReady = useCallback((nodeName: string, obj: THREE.Object3D, rt: JointRuntime | null) => {
        if (rt) {
            jointsRef.current.set(nodeName, rt);
            byObjectRef.current.set(obj, rt);
        }
        else {
            jointsRef.current.delete(nodeName);
            byObjectRef.current.delete(obj);
        }
    }, []);

    const { world } = useRapier();
    useFrame(() => {
        if (!customGravityEnabled || !applyGravityField || world.timestep <= 0)
            return;
        for (const rb of bodiesRef.current.values()) {
            if (isLiveRapierBody(world, rb) && rb.isDynamic())
                applyGravityField(rb, world.timestep);
        }
    });

    const handle = useMemo<KhrAssemblyHandle>(() => ({
        get jointNames() {
            return [...jointsRef.current.keys()];
        },
        getBody: (nodeName: string) => bodiesRef.current.get(nodeName) ?? null,
        getJointRuntime: (nodeName: string) => jointsRef.current.get(nodeName) ?? null,
        getJointCoordinate: (nodeName: string) => jointsRef.current.get(nodeName)?.getCoordinate() ?? null,
        resolveHitJoint: (hit: THREE.Object3D | null) => resolveHitJoint(byObjectRef.current, hit),
        setJointTarget: (nodeName: string, target: number) => {
            jointsRef.current.get(nodeName)?.applyTarget(target);
        },
        setRoleTarget: (role: string, target: number) => {
            for (const rt of jointsRef.current.values()) {
                if (rt.role === role)
                    rt.applyTarget(target);
            }
        },
    }), []);

    useLayoutEffect(() => {
        if (!ref)
            return;
        const cleanup = assignRef(ref, handle);
        return () => {
            if (cleanup)
                cleanup();
            else
                assignRef(ref, null);
        };
    }, [ref, handle]);

    const assignCompoundRef = useCallback((rb: RapierRigidBody | null) => {
        for (const p of plans) {
            if (rb)
                bodiesRef.current.set(p.spec.nodeName, rb);
            else
                bodiesRef.current.delete(p.spec.nodeName);
        }
    }, [plans]);

    useEffect(() => {
        if (!isStaticMultiRootCompound)
            return;
        return () => {
            for (const p of plans)
                bodiesRef.current.delete(p.spec.nodeName);
        };
    }, [isStaticMultiRootCompound, plans]);

    if (isStaticMultiRootCompound && compoundColliders) {
        return (
            <group {...groupProps}>
                <RigidBody
                    {...rigidBodyProps}
                    ref={assignCompoundRef}
                    type="fixed"
                    position={position}
                    quaternion={[spawnQuat.x, spawnQuat.y, spawnQuat.z, spawnQuat.w]}
                    colliders={false}
                >
                    <BundleSceneHost bundle={bundle} owner="KhrAssembly" />
                    {children}
                    {compoundColliders.map((col) => (
                        <KhrCollider key={col.key} c={col.spec} position={col.position} quaternion={col.quaternion} />
                    ))}
                    {compoundTriggers && compoundTriggers.length > 0 ? <TriggerSensors triggers={compoundTriggers} handlers={triggerHandlers} /> : null}
                </RigidBody>
                {staticTriggerBody}
            </group>
        );
    }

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

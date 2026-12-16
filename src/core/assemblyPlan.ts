import * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";
import { bodyPoseMatrix } from "./inertia.js";
import {
    type KhrCollisionFilter,
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrColliderSpec,
    type KhrTriggerSpec,
    type KhrJointDriveSpec,
    type KhrJointSpec,
    KhrValidationError,
} from "./types.js";

type Vec3 = [number, number, number];
type Quat = [number, number, number, number];

/** Map KHR's node-local initial velocities to Rapier's world frame. */
export function motionProps(spec: KhrBodySpec, rotation: THREE.Quaternion, fixedRoot = false) {
    if (fixedRoot || spec.hasExplicitMotion === false)
        return { type: "fixed" as const };
    const world = (v: Vec3): Vec3 => new THREE.Vector3(...v).applyQuaternion(rotation).toArray();
    return {
        type: spec.isKinematic ? "kinematicVelocity" as const : "dynamic" as const,
        ...(spec.linearVelocity && { linearVelocity: world(spec.linearVelocity) }),
        ...(spec.angularVelocity && { angularVelocity: world(spec.angularVelocity) }),
        ...(spec.gravityFactor !== undefined && { gravityScale: spec.gravityFactor }),
    };
}

export function createRapierImpulseJoint(
    rapier: typeof RAPIER,
    world: RAPIER.World,
    parentBody: RAPIER.RigidBody,
    childBody: RAPIER.RigidBody,
    part: PartPlan,
): RAPIER.ImpulseJoint {
    const { joint } = part;
    const a = new THREE.Vector3(...part.anchorParent);
    const b = new THREE.Vector3(...part.anchorChild);
    const axis = new THREE.Vector3(...part.axis);
    // Both simulation-local frames coincide by construction (see planAssembly).
    const frame = new THREE.Quaternion(...part.frame);
    const data = joint.kind === "fixed" ? rapier.JointData.fixed(a, frame, b, frame)
        : joint.kind === "revolute" ? rapier.JointData.revolute(a, b, axis)
        : rapier.JointData.prismatic(a, b, axis);

    const imp = world.createImpulseJoint(data, parentBody, childBody, true);
    // Rapier 0.19 ignores JointData.limits when constructing a revolute joint.
    if (joint.kind !== "fixed" && joint.limits) {
        (imp as RAPIER.UnitImpulseJoint).setLimits(...joint.limits);
    }
    imp.setContactsEnabled(Boolean(joint.enableCollision));
    if (joint.kind !== "fixed" && joint.drives.length === 1)
        configureJointDrive(rapier, imp as RAPIER.UnitImpulseJoint, joint.drives[0]);
    return imp;
}

function configureJointDrive(
    rapier: typeof RAPIER,
    unit: RAPIER.UnitImpulseJoint,
    drive: KhrJointDriveSpec,
): void {
    unit.configureMotorModel(
        drive.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased,
    );
    unit.configureMotor(drive.positionTarget ?? 0, drive.velocityTarget ?? 0,
        drive.stiffness ?? 0, drive.damping ?? 0);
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
    anchorParent: Vec3;
    anchorChild: Vec3;
    frame: Quat;
    axis: Vec3;
    /** Maps the visual node's axes into the simulation body's coordinates. */
    nodeToBody: Quat;
    restRelRootPos: Vec3;
    restRelRootQuat: Quat;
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
    colliders: PlannedCollider[];
    triggers: PlannedTrigger[];
    parts: PartPlan[];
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
function planLocalPoses<T extends KhrColliderSpec | KhrTriggerSpec>(
    items: readonly T[], groups: number[], frame = new THREE.Quaternion(),
) {
    return items.map(item => ({
        spec: item.collisionFilter === undefined ? item : { ...item, collisionGroups: groups[item.collisionFilter] },
        position: new THREE.Vector3(...item.localPosition).applyQuaternion(frame).toArray(),
        quaternion: frame.clone().multiply(new THREE.Quaternion(...item.localQuaternion)).normalize().toArray(),
    }));
}

export function planAssembly(bundle: KhrAssetBundle, world: RAPIER.World): RootPlan[] {
    const groups = decodeCollisionGroups(bundle.collisionFilters ?? [], world);
    if (bundle.joints && bundle.joints.length !== bundle.bodies.filter(b => b.joint).length)
        throw new KhrValidationError("Rapier assembly requires a joint tree. " + bundle.diagnostics?.join(", "));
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
                // connectedNode defines the joint tree independently of Three.js parenting.
                const parent = partByName.get(joint.connectedNodeName) ?? null;
                if (joint.unsupported || joint.kind === "generic" || joint.drives.length > 1)
                    throw new KhrValidationError(`Rapier 0.19 cannot simulate "${b.nodeName}": ${joint.unsupported ?? joint.kind}`);
                const rest = invRoot.clone().multiply(bodyPoseMatrix(b));
                const pos = new THREE.Vector3(), rot = new THREE.Quaternion();
                rest.decompose(pos, rot, new THREE.Vector3());

                // JS Rapier 0.19 takes one shared axis. Choose body bases once
                // so both local joint rotations match, even in a rotated chain.
                const parentBasis = new THREE.Quaternion().fromArray(parent?.nodeToBody ?? [0, 0, 0, 1]);
                const frame = parentBasis.clone().multiply(new THREE.Quaternion(...joint.frame1)).normalize();
                const basis = frame.clone().multiply(new THREE.Quaternion(...joint.frame2).invert()).normalize();
                const plan: PartPlan = {
                    spec: b, joint, parent,
                    anchorParent: new THREE.Vector3(...joint.anchor1).applyQuaternion(parentBasis).toArray(),
                    anchorChild: new THREE.Vector3(...joint.anchor2).applyQuaternion(basis).toArray(),
                    axis: new THREE.Vector3(...joint.axis).applyQuaternion(frame).normalize().toArray(),
                    frame: frame.toArray(),
                    nodeToBody: basis.toArray(),
                    restRelRootPos: pos.toArray(),
                    restRelRootQuat: rot.multiply(basis.clone().invert()).normalize().toArray(),
                    colliders: planLocalPoses(b.colliders, groups, basis),
                    triggers: planLocalPoses(triggersByOwner.get(b.nodeName) ?? [], groups, basis),
                };
                partByName.set(b.nodeName, plan);
                return plan;
            });

            const colliders = planLocalPoses(root.colliders, groups);
            const triggers = planLocalPoses(triggersByOwner.get(root.nodeName) ?? [], groups);
            const scenePos = new THREE.Vector3(), sceneQuat = new THREE.Quaternion(), sceneScl = new THREE.Vector3();
            invRoot.decompose(scenePos, sceneQuat, sceneScl);
            sceneQuat.normalize();
            return {
                spec: root,
                sceneInRootPos: [scenePos.x, scenePos.y, scenePos.z],
                sceneInRootQuat: [sceneQuat.x, sceneQuat.y, sceneQuat.z, sceneQuat.w],
                mountNode: root.object,
                mountPosition: [0, 0, 0],
                mountQuaternion: [0, 0, 0, 1],
                colliders,
                triggers,
                parts,
            };
        });

    return plans;
}

export function staticSensors(bundle: KhrAssetBundle, world: RAPIER.World) {
    return planLocalPoses((bundle.triggers ?? []).filter(t => t.ownerBodyNodeName === null),
        decodeCollisionGroups(bundle.collisionFilters ?? [], world));
}

const systemsByWorld = new WeakMap<RAPIER.World, Map<string, number>>();

function decodeCollisionGroups(rawFilters: KhrCollisionFilter[], world: RAPIER.World): number[] {
    const collisionSystemIds = new Map(systemsByWorld.get(world) ?? [["default", 0]]);
    let nextCollisionBit = collisionSystemIds.size;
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
    const maskFor = (arr: string[] | undefined): number => {
        if (arr === undefined)
            return 0;
        let mask = 0;
        for (const s of arr) mask |= 1 << bitFor(s);
        return mask;
    };
    const masks = rawFilters.map((f) => {
        const membership = f.collisionSystems === undefined ? 1 : maskFor(f.collisionSystems);
        const filter = f.collideWithSystems === undefined
            ? 0xffff & ~maskFor(f.notCollideWithSystems)
            : maskFor(f.collideWithSystems);
        return ((membership & 0xffff) << 16) | (filter & 0xffff);
    });
    systemsByWorld.set(world, collisionSystemIds);
    return masks;
}

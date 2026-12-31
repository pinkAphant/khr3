import * as THREE from "three";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { bodyPoseMatrix } from "@khr3/core/bundle";
import { type KhrCollisionFilter, type KhrJointDriveSpec, KhrValidationError } from "@khr3/core";
import {
    type KhrAssetBundle,
    type KhrBodySpec,
    type KhrColliderSpec,
    type KhrTriggerSpec,
    type KhrJointSpec,
} from "@khr3/core/bundle";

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

export interface JointPlan {
    key: string;
    axis: THREE.Vector3;
    name: string;
    joint: KhrJointSpec;
    a: THREE.Vector3;
    b: THREE.Vector3;
    frame: THREE.Quaternion;
    other: THREE.Quaternion;
}

/** PMNDRS has no dedicated hook for generic constraints. Its impulse hook
 * accepts a native descriptor for this case. */
export function genericJointData(rapier: typeof RAPIER, { joint, a, b, frame }: JointPlan) {
    const axes = joint.axes;
    if (!axes) throw new KhrValidationError("Missing generic joint axes");
    const locked = (i: number) => axes[i] === "locked" && !joint.softAxes?.includes(i);
    // Rapier chooses its own transverse axes. Full triplets are rotation invariant.
    const mask = ([0, 1, 2].every(locked) ? 7 : 0) | ([3, 4, 5].every(locked) ? 56 : 0);
    return rapier.JointData.generic(a, b, new THREE.Vector3(1, 0, 0).applyQuaternion(frame), mask);
}

export function configureJoint(
    rapier: typeof RAPIER, world: RAPIER.World, plan: JointPlan, imp: RAPIER.ImpulseJoint,
) {
    const { joint, frame } = plan;
    imp.setContactsEnabled(joint.enableCollision);
    if (joint.kind === "generic") {
        const native = new THREE.Quaternion().copy(imp.frameX1()).invert().multiply(frame);
        for (const [i, state] of joint.axes!.entries()) {
            if (state === "unlimited" || joint.softAxes?.includes(i)) continue;
            const offset = i < 3 ? 0 : 3;
            if ([0, 1, 2].every(k => joint.axes![offset + k] === "locked" &&
                !joint.softAxes?.includes(offset + k))) continue;
            const direction = new THREE.Vector3().setComponent(i % 3, 1).applyQuaternion(native).toArray();
            const axis = direction.findIndex(n => Math.abs(n) > 1 - 1e-5);
            if (axis < 0)
                throw new KhrValidationError(`Rapier cannot align joint "${plan.name}" axis ${i}`);
            const [min, max] = state === "locked" ? [0, 0] : state;
            const reverse = direction[axis] < 0;
            // Rapier 0.19 exposes per-axis generic limits on the impulse joint set only.
            world.impulseJoints.raw.jointSetLimits(imp.handle, offset + axis, reverse ? -max : min, reverse ? -min : max);
        }
    } else if (joint.kind === "prismatic" || joint.kind === "revolute") {
        const unit = imp as RAPIER.UnitImpulseJoint;
        const active = joint.axes?.findIndex(a => Array.isArray(a));
        const soft = active === undefined || active < 0 ? joint.softAxes?.length : joint.softAxes?.includes(active);
        if (joint.limits && !soft) unit.setLimits(...joint.limits);
        if (!joint.unsupported && joint.drives.length === 1)
            configureJointDrive(rapier, unit, joint.drives[0]);
    }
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
    links: JointPlan[];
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

    // The spanning tree only positions the visuals. Mount every authored connection,
    // including links which close a loop, in its original attachment order.
    const links = bundle.joints ?? bundle.bodies.flatMap(b => b.joint ?? []);
    const reservedNames = new Set(bundle.bodies.filter(b => b.joint).map(b => b.nodeName));
    const linksByRoot = new Map<KhrBodySpec, KhrJointSpec[]>();
    const attachmentName = (j: KhrJointSpec) => j.attachmentNodeNames?.[0] ?? j.nodeName;
    const frameOrIdentity = (q: [number, number, number, number] | undefined): [number, number, number, number] => q ?? [0, 0, 0, 1];
    for (const j of links) {
        const root = rootMemo.get(j.connectedNodeName);
        if (!root || rootMemo.get(j.nodeName) !== root || j.connectedNodeName === j.nodeName)
            throw new KhrValidationError(`Invalid joint endpoints on "${attachmentName(j)}"`);
        if (j.unsupported && j.unsupported !== "motor maxForce")
            throw new KhrValidationError(`Rapier cannot simulate "${attachmentName(j)}": ${j.unsupported}`);
        const list = linksByRoot.get(root) ?? [];
        list.push(j);
        linksByRoot.set(root, list);
    }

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
                const rest = invRoot.clone().multiply(bodyPoseMatrix(b));
                const pos = new THREE.Vector3(), rot = new THREE.Quaternion();
                rest.decompose(pos, rot, new THREE.Vector3());

                // JS Rapier 0.19 takes one shared axis. Choose body bases once
                // so both local joint rotations match, even in a rotated chain.
                const parentBasis = new THREE.Quaternion().fromArray(parent?.nodeToBody ?? [0, 0, 0, 1]);
                const frame = parentBasis.clone().multiply(new THREE.Quaternion(...frameOrIdentity(joint.frame1))).normalize();
                const basis = frame.clone().multiply(new THREE.Quaternion(...frameOrIdentity(joint.frame2)).invert()).normalize();
                const plan: PartPlan = {
                    spec: b,
                    nodeToBody: basis.toArray(),
                    restRelRootPos: pos.toArray(),
                    restRelRootQuat: rot.multiply(basis.clone().invert()).normalize().toArray(),
                    colliders: planLocalPoses(b.colliders, groups, basis),
                    triggers: planLocalPoses(triggersByOwner.get(b.nodeName) ?? [], groups, basis),
                };
                partByName.set(b.nodeName, plan);
                return plan;
            });

            const childNames = new Map(descendants.map(b => [attachmentName(b.joint!), b.nodeName]));
            const bodyBasis = (name: string) =>
                new THREE.Quaternion().fromArray(partByName.get(name)?.nodeToBody ?? [0, 0, 0, 1]);
            const connections = (linksByRoot.get(root) ?? []).map(joint => {
                const first = bodyBasis(joint.connectedNodeName);
                const second = bodyBasis(joint.nodeName);
                const frame = first.clone().multiply(new THREE.Quaternion(...frameOrIdentity(joint.frame1))).normalize();
                const other = second.clone().multiply(new THREE.Quaternion(...frameOrIdentity(joint.frame2))).normalize();
                const key = attachmentName(joint);
                let name = childNames.get(key);
                if (name === undefined) {
                    name = key;
                    for (let n = 2; reservedNames.has(name); n++) name = key + "#" + n;
                    reservedNames.add(name);
                } else {
                    childNames.delete(key);
                }
                const needsAxis = joint.kind === "revolute" || joint.kind === "prismatic" ||
                    (joint.kind === "generic" && joint.axes?.some((a, i) => a !== "unlimited" && !joint.softAxes?.includes(i)));
                if (needsAxis && frame.angleTo(other) > 1e-3)
                    throw new KhrValidationError(`Incompatible Rapier attachment frames on "${name}"`);
                const a = new THREE.Vector3(...joint.anchor1).applyQuaternion(first);
                const b = new THREE.Vector3(...joint.anchor2).applyQuaternion(second);
                const axis = new THREE.Vector3(...joint.axis).applyQuaternion(frame).normalize();
                // React Three Rapier reads joint descriptors once at mount. Include immutable
                // parameters so replacing a bundle on the same scene updates the constraint.
                const identity = JSON.stringify([name, a, b, frame.toArray(), other.toArray(), axis,
                    joint.axes, joint.softAxes, joint.limits, joint.drives]);
                return { key: identity, joint, name, frame, other, a, b, axis };
            });
            if (childNames.size)
                throw new KhrValidationError(`Missing joint for "${childNames.values().next().value}"`);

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
                parts, links: connections,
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

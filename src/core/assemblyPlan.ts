import * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";
import { bodyPoseMatrix } from "./inertia.js";
import {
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

const _q1 = new THREE.Quaternion();
const _q2 = new THREE.Quaternion();
const _qRel = new THREE.Quaternion();
const _axWorld = new THREE.Vector3();

/** Map KHR's node-local initial velocities to Rapier's world frame. */
export function motionProps(spec: KhrBodySpec, rotation: THREE.Quaternion, fixedRoot = false) {
    if (spec.hasExplicitMotion === false || (fixedRoot && spec.isKinematic))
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
    }
    else {
        data = rapier.JointData.prismatic(a1, a2, { x: ax.x, y: ax.y, z: ax.z });
    }

    const imp = world.createImpulseJoint(data, parentBody, childBody, true);
    // Rapier 0.19 ignores JointData.limits when constructing a revolute joint.
    if (joint.kind !== "fixed" && joint.limits) {
        (imp as RAPIER.UnitImpulseJoint).setLimits(...joint.limits);
    }
    imp.setContactsEnabled(Boolean(joint.enableCollision));
    if (joint.kind !== "fixed" && joint.drive)
        configureJointDrive(rapier, imp as RAPIER.UnitImpulseJoint, joint.drive);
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
    const effTargetPos = drive.positionTarget ?? (drive.stiffness !== undefined && drive.stiffness > 0 ? 0 : null);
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
                    colliders,
                    triggers,
                };
                partByName.set(b.nodeName, plan);
                return plan;
            });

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

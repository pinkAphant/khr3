import * as THREE from "three";
import {
    decodeCollisionGroups,
    decodeJointConstraints,
    decodePhysicsMaterial,
    decodeShape,
} from "./glb.js";
import type { KhrJointSpec } from "./types.js";
export { decodeMotion } from "./glb.js";
export { decodeCollisionGroups, decodePhysicsMaterial, decodeShape };

const _wpA = new THREE.Vector3();
const _wpB = new THREE.Vector3();
const _wqInv = new THREE.Quaternion();

export function decodeJoint(
    rawJoints: Array<Record<string, unknown>>,
    jointIdx: number,
    nodeName: string,
    connectedNode: THREE.Object3D,
    childNode: THREE.Object3D,
    enableCollision: boolean,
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
        ...(decoded.limitStiffness === undefined ? {} : { limitStiffness: decoded.limitStiffness }),
        ...(decoded.limitDamping === undefined ? {} : { limitDamping: decoded.limitDamping }),
        drive: decoded.drives[0] ?? null,
        drives: decoded.drives,
        anchor1: [anchor1Vec.x, anchor1Vec.y, anchor1Vec.z],
        anchor2: [0, 0, 0],
    };
}

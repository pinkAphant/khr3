import * as THREE from "three";

export interface WheelContactVelocityState {
    readonly rayOriginVel: THREE.Vector3;
    readonly rayHitPointVel: THREE.Vector3;
}

export interface ChassisVelocityState {
    readonly position: THREE.Vector3;
    readonly quaternion: THREE.Quaternion;
    readonly centerOfMass: THREE.Vector3;
    readonly linearVelocity: THREE.Vector3;
    readonly angularVelocity: THREE.Vector3;
}

const supportVelocity = new THREE.Vector3();
const worldMount = new THREE.Vector3();
const worldCom = new THREE.Vector3();
const mountOffset = new THREE.Vector3();
const rotationalVelocity = new THREE.Vector3();

/**
 * ecctrl consumes the previous contact velocity before refreshing it later in
 * its wheel callback. Refresh the public wheel state at the KHR frame boundary.
 */
export function refreshWheelContactVelocity(
    wheel: WheelContactVelocityState,
    mountLocal: THREE.Vector3,
    body: ChassisVelocityState,
): void {
    supportVelocity.copy(wheel.rayOriginVel).sub(wheel.rayHitPointVel);
    worldMount.copy(mountLocal).applyQuaternion(body.quaternion).add(body.position);
    worldCom.copy(body.centerOfMass).applyQuaternion(body.quaternion).add(body.position);
    mountOffset.copy(worldMount).sub(worldCom);
    rotationalVelocity.crossVectors(body.angularVelocity, mountOffset);
    wheel.rayOriginVel.copy(body.linearVelocity).add(rotationalVelocity);
    wheel.rayHitPointVel.copy(wheel.rayOriginVel).sub(supportVelocity);
}

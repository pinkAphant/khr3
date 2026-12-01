import * as THREE from "three";
import type { LumpedMassProps, QuatTuple, Vec3Tuple } from "./inertia.js";

export interface ComChassisFrame {
    /** Translation applied to every asset-space child of the COM-centered rigid body. */
    readonly assetOffset: Vec3Tuple;
    /** Mass properties expressed in the rigid-body frame expected by ecctrl. */
    readonly mass: LumpedMassProps;
    readonly position: Vec3Tuple;
    readonly quaternion: QuatTuple;
}

/**
 * Converts an authored asset origin into the COM-centered rigid-body frame used by ecctrl.
 * Asset-space geometry is shifted by `assetOffset`; the world-space asset pose is unchanged.
 */
export function createComChassisFrame(
    mass: LumpedMassProps,
    assetPosition: readonly [number, number, number],
    assetQuaternion: readonly [number, number, number, number],
): ComChassisFrame {
    const centered = mass.com.every((value) => value === 0);
    const quaternion = new THREE.Quaternion().fromArray(assetQuaternion).normalize();
    const com = new THREE.Vector3().fromArray(mass.com);
    const position = com.clone().applyQuaternion(quaternion).add(new THREE.Vector3().fromArray(assetPosition));
    return {
        assetOffset: centered ? [mass.com[0], mass.com[1], mass.com[2]] : [-mass.com[0], -mass.com[1], -mass.com[2]],
        mass: centered ? mass : { ...mass, com: [0, 0, 0] },
        position: position.toArray(),
        quaternion: [quaternion.x, quaternion.y, quaternion.z, quaternion.w],
    };
}

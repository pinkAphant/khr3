import type RAPIER from "@pinkaphant/rapier3d-simd-compat";

const ORIGIN = { x: 0, y: 0, z: 0 };
const UP = { x: 0, y: 1, z: 0 };
const NO_LOCKED_AXES = 0 as RAPIER.JointAxesMask;

/**
 * Lets the parts of one machine overlap, using Rapier's own `contactsEnabled` switch. Each pair without a joint
 * gets one that locks no axis, so it applies no force. Contacts with everything else are untouched.
 */
export function letPartsOverlap(
    world: RAPIER.World, rapier: typeof RAPIER, bodies: readonly RAPIER.RigidBody[],
): () => void {
    const joints: RAPIER.ImpulseJoint[] = [];
    bodies.forEach((a, i) => {
        const jointed = new Set<number>();
        world.impulseJoints.forEachJointHandleAttachedToRigidBody(a.handle, handle => {
            const joint = world.getImpulseJoint(handle);
            jointed.add(joint.body1().handle).add(joint.body2().handle);
        });
        for (const b of bodies.slice(i + 1)) {
            if (jointed.has(b.handle)) continue;
            const joint = world.createImpulseJoint(rapier.JointData.generic(ORIGIN, ORIGIN, UP, NO_LOCKED_AXES), a, b, false);
            joint.setContactsEnabled(false);
            joints.push(joint);
        }
    });
    return () => {
        for (const joint of joints) {
            if (world.impulseJoints.contains(joint.handle)) world.removeImpulseJoint(joint, false);
        }
    };
}

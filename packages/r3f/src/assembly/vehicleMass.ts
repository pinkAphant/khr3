import type { KhrParsedBody } from "../types.js";
import type { RapierCollider, RapierRigidBody } from "@pinkaphant/react-three-rapier";
import { Quaternion, Vector3 } from "three";

/** Motion is initial state. Editing a compound must never replay it. */
export function initializeMotion(body: RapierRigidBody, part: KhrParsedBody) {
    const motion = part.motion;
    if (!motion) return;
    if (motion.mass === 0) body.lockTranslations(true, true);
    if (motion.linearVelocity) body.setLinvel(new Vector3(...motion.linearVelocity).applyQuaternion(body.rotation()), true);
    if (motion.angularVelocity) body.setAngvel(new Vector3(...motion.angularVelocity).applyQuaternion(body.rotation()), true);
}

/** KHR motion describes one source body, even when several share a Rapier body.
 * A mass alone sets the uniform density of that part's solids. Rapier integrates
 * their local transforms, centers and tensors into the compound. */
export function updateVehicleMass(
    body: RapierRigidBody,
    root: KhrParsedBody,
    owners: WeakMap<RapierCollider, KhrParsedBody>,
    density?: number,
) {
    const groups = new Map<KhrParsedBody, RapierCollider[]>();
    const densities = new Map<RapierCollider, number>();
    for (let i = 0; i < body.numColliders(); i++) {
        const collider = body.collider(i);
        const part = owners.get(collider);
        if (!part) {
            // Noncontact tire mass at the authored hub.
            densities.set(collider, collider.density());
            continue;
        }
        if (collider.isSensor()) continue;
        const group = groups.get(part);
        if (group) group.push(collider);
        else groups.set(part, [collider]);
    }

    const overrides: KhrParsedBody[] = [];
    for (const [part, solids] of groups) {
        const motion = part.motion;
        const volume = solids.reduce((sum, c) => sum + c.volume(), 0);
        const authored = part.object.userData.cadDensityKgM3;
        const fallback = typeof authored === "number" && authored >= 0 ? authored : 1;
        const value = density ?? (motion?.mass !== undefined && volume > 0 ? motion.mass / volume : fallback);
        for (const c of solids) densities.set(c, value);
        if (motion?.centerOfMass || motion?.inertiaDiagonal || motion?.inertiaOrientation ||
            (!volume && motion?.mass)) overrides.push(part);
    }

    // Only imported overrides need an isolated sample. Ask Rapier for any
    // omitted fields in the root frame, then store the override on one of
    // the part's own colliders so removal also removes its mass.
    const applyOverrides: (() => void)[] = [];
    if (overrides.length) {
        for (const c of densities.keys()) c.setDensity(0);
        for (const part of overrides) {
            const solids = groups.get(part)!;
            const motion = part.motion!;
            for (const c of solids) c.setDensity(densities.get(c)!);
            body.recomputeMassPropertiesFromColliders();
            const inverse = root.rotation.clone().invert();
            const rotation = inverse.clone().multiply(part.rotation);
            const origin = part.position.clone().sub(root.position).applyQuaternion(inverse);
            const mass = motion.mass ?? body.mass();
            const center = motion.centerOfMass
                ? new Vector3(...motion.centerOfMass).multiply(part.scale).applyQuaternion(rotation).add(origin)
                : body.mass() ? new Vector3().copy(body.localCom()) : origin;
            const inertia = motion.inertiaDiagonal
                ? new Vector3(...motion.inertiaDiagonal) : new Vector3().copy(body.principalInertia());
            const frame = motion.inertiaOrientation
                ? rotation.multiply(new Quaternion(...motion.inertiaOrientation).normalize())
                : motion.inertiaDiagonal ? rotation : new Quaternion().copy(body.principalInertiaLocalFrame());
            const carrier = solids[0]!;
            const local = new Quaternion().copy(carrier.rotationWrtParent()!).invert();
            center.sub(carrier.translationWrtParent()!).applyQuaternion(local);
            frame.premultiply(local);
            for (const c of solids) {
                c.setDensity(0);
                densities.delete(c);
            }
            applyOverrides.push(() => carrier.setMassProperties(mass, center, inertia, frame));
        }
    }
    for (const [c, value] of densities) c.setDensity(value);
    for (const apply of applyOverrides) apply();
    body.recomputeMassPropertiesFromColliders();
    body.wakeUp();
}

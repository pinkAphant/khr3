import type { RigidBody } from "@dimforge/rapier3d-compat";
import { Quaternion, Vector3 } from "three";
import type { KhrBodySpec } from "./types.js";

type MassSpec = Pick<KhrBodySpec, "mass" | "centerOfMass" | "inertiaDiagonal" | "inertiaOrientation">;

export function hasBodyInertia(spec: MassSpec) {
    return spec.mass !== undefined && spec.inertiaDiagonal !== undefined;
}

/** Use zero-density colliders when this returns true. The frame maps node space to body space. */
export function applyBodyInertia(body: RigidBody, spec: MassSpec, frame = new Quaternion()): boolean {
    const { mass, centerOfMass, inertiaDiagonal, inertiaOrientation } = spec;
    if (mass === undefined || !inertiaDiagonal) return false;
    body.setAdditionalMassProperties(
        mass, new Vector3(...(centerOfMass ?? [0, 0, 0])).applyQuaternion(frame),
        new Vector3(...inertiaDiagonal),
        frame.clone().multiply(new Quaternion(...(inertiaOrientation ?? [0, 0, 0, 1]))), true,
    );
    body.recomputeMassPropertiesFromColliders();
    return true;
}

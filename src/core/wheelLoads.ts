import * as THREE from "three";
import { type EcctrlWheelTag, KhrValidationError } from "./types.js";

export const STANDARD_GRAVITY = 9.81;

export interface SolvedWheel {
    tag: EcctrlWheelTag;
    cornerMassKg: number;
    springK: number;
    dampingC: number;
    mountPos: [number, number, number];
}

/**
 * Splits `totalMassKg` evenly across `N >= 1` wheels (`M / N` per slinky), resolves `springK` / `dampingC`
 * under reference surface gravity `refGravity` (defaulting to `9.81 m/s^2`, falling back to
 * `springK = (cornerMassKg * effG) / (0.35 * travel)` when `OMI_vehicle_wheel.suspensionStiffness` is omitted),
 * solves Hooke 1g compression `Δy_1g = min(travel, (cornerMassKg * effG) / springK)`, and mounts
 * `ShapeCastWheel` at `mountPos = p_wheel + up * (travel - Δy_1g)`.
 */
export function solveWheelLoads(
    wheels: readonly EcctrlWheelTag[],
    totalMassKg: number,
    _com?: readonly [number, number, number],
    dampingRatio = 0.7,
    refGravity = STANDARD_GRAVITY,
): SolvedWheel[] {
    if (wheels.length === 0)
        return [];
    if (!Number.isFinite(totalMassKg) || totalMassKg <= 0) {
        throw new KhrValidationError(`solveWheelLoads: totalMassKg must be a positive finite number, got ${totalMassKg}`);
    }
    if (!Number.isFinite(dampingRatio) || dampingRatio < 0) {
        throw new KhrValidationError(`solveWheelLoads: dampingRatio must be a non-negative finite number, got ${dampingRatio}`);
    }
    const effG = refGravity > 1e-4 ? refGravity : STANDARD_GRAVITY;
    const cornerMassKg = totalMassKg / wheels.length;
    return wheels.map((tag) => {
        const restDeflection = Math.max(1e-4, 0.35 * tag.travel);
        const springK = tag.springK && tag.springK > 0 ? tag.springK : (cornerMassKg * effG) / restDeflection;
        const dampingC = tag.dampingC ?? 2 * dampingRatio * Math.sqrt(springK * cornerMassKg);
        const staticDeflection = Math.min(tag.travel, (cornerMassKg * effG) / springK);
        const bump = Math.max(0, tag.travel - staticDeflection);
        const upVec = new THREE.Vector3(0, bump, 0);
        if (tag.quaternion) {
            upVec.applyQuaternion(
                new THREE.Quaternion(tag.quaternion[0], tag.quaternion[1], tag.quaternion[2], tag.quaternion[3]).normalize(),
            );
        }
        return {
            tag,
            cornerMassKg,
            springK,
            dampingC,
            mountPos: [
                tag.position[0] + upVec.x,
                tag.position[1] + upVec.y,
                tag.position[2] + upVec.z,
            ],
        };
    });
}

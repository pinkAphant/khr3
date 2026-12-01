import * as THREE from "three";
import type RAPIER from "@dimforge/rapier3d-compat";

export interface FlapAerodynamicSurface {
    /** Joint coordinate in radians. Negative rotation lowers the trailing edge. */
    angle: number;
    /** Flap center relative to the chassis, in chassis coordinates. */
    offset: THREE.Vector3;
    attached: boolean;
}

export interface FlapAerodynamicsInput {
    /** Chassis-center air velocity in chassis coordinates; forward is local +Z. */
    velocity: THREE.Vector3;
    airDensity: number;
    wingArea: number;
    aspectRatio: number;
    stallAngle: number;
    left: FlapAerodynamicSurface;
    right: FlapAerodynamicSurface;
}

export interface FlapAerodynamicsOutput {
    force: THREE.Vector3;
    torque: THREE.Vector3;
}

const FLAP_AREA_FRACTION = 0.25;
const FLAP_LIFT_SLOPE = 2.8;
const FLAP_DRAG_COEFFICIENT = 0.64;
const MIN_POST_STALL_EFFECTIVENESS = 0.15;
const MAX_FLAP_DEFLECTION = 1.2;
const _surfaceForce = new THREE.Vector3();
const _worldImpulse = new THREE.Vector3();
const _worldTorqueImpulse = new THREE.Vector3();

function clamp(value: number, min: number, max: number): number {
    return Math.max(min, Math.min(max, value));
}

/** Evaluate one attached control surface in chassis coordinates. */
export function evaluateFlapSurfaceAerodynamics(
    input: FlapAerodynamicsInput,
    surface: FlapAerodynamicSurface,
    force: THREE.Vector3,
): THREE.Vector3 {
    force.set(0, 0, 0);
    const { x: vx, y: vy, z: vz } = input.velocity;
    const speedSq = vx * vx + vy * vy + vz * vz;
    if (
        speedSq <= 0.05 * 0.05 ||
        !Number.isFinite(speedSq) ||
        !Number.isFinite(input.airDensity) || input.airDensity <= 0 ||
        !Number.isFinite(input.wingArea) || input.wingArea <= 0 ||
        !surface.attached || !Number.isFinite(surface.angle)
    ) {
        return force;
    }
    const deflection = clamp(-surface.angle, -MAX_FLAP_DEFLECTION, MAX_FLAP_DEFLECTION);
    if (Math.abs(deflection) < 1e-8)
        return force;

    const speed = Math.sqrt(speedSq);
    const q = 0.5 * input.airDensity * speedSq;
    const alpha = Math.atan2(-vy, Math.max(Math.abs(vz), 0.1)) * (vz >= -0.5 ? 1 : -1);
    const stall = Math.max(0.05, input.stallAngle);
    const excess = Math.max(0, Math.abs(alpha) - stall);
    const effectiveness = clamp(1 - excess / stall, MIN_POST_STALL_EFFECTIVENESS, 1);
    const invSpeed = 1 / speed;
    const ux = vx * invSpeed, uy = vy * invSpeed, uz = vz * invSpeed;
    const yzLength = Math.hypot(uy, uz);
    const liftY = yzLength > 1e-4 ? uz / yzLength : 1;
    const liftZ = yzLength > 1e-4 ? -uy / yzLength : 0;
    const surfaceArea = input.wingArea * FLAP_AREA_FRACTION * 0.5;
    const aspectRatio = Math.max(1, input.aspectRatio);
    const cl = FLAP_LIFT_SLOPE * deflection * effectiveness;
    const inducedDrag = (cl * cl) / (Math.PI * aspectRatio * 0.8);
    const profileDrag = FLAP_DRAG_COEFFICIENT * deflection * deflection * (1 + 2.5 * (1 - effectiveness));
    const drag = q * surfaceArea * (profileDrag + inducedDrag);
    const lift = q * surfaceArea * cl;
    return force.set(
        -ux * drag,
        -uy * drag + liftY * lift,
        -uz * drag + liftZ * lift,
    );
}

/** Incremental aerodynamics over the main-wing model, in chassis coordinates. */
export function evaluateFlapAerodynamics(input: FlapAerodynamicsInput, output: FlapAerodynamicsOutput): FlapAerodynamicsOutput {
    output.force.set(0, 0, 0);
    output.torque.set(0, 0, 0);
    for (let side = 0; side < 2; side++) {
        const surface = side === 0 ? input.left : input.right;
        evaluateFlapSurfaceAerodynamics(input, surface, _surfaceForce);
        output.force.add(_surfaceForce);
        output.torque.x += surface.offset.y * _surfaceForce.z - surface.offset.z * _surfaceForce.y;
        output.torque.y += surface.offset.z * _surfaceForce.x - surface.offset.x * _surfaceForce.z;
        output.torque.z += surface.offset.x * _surfaceForce.y - surface.offset.y * _surfaceForce.x;
    }
    return output;
}

function applyForceImpulse(body: RAPIER.RigidBody, orientation: THREE.Quaternion, force: THREE.Vector3, speed: number, dt: number): void {
    if (force.lengthSq() === 0)
        return;
    _worldImpulse.copy(force).applyQuaternion(orientation).multiplyScalar(dt);
    const maxPassivityImpulse = body.mass() * Math.max(speed, 20) * 0.85;
    if (_worldImpulse.length() > maxPassivityImpulse)
        _worldImpulse.setLength(maxPassivityImpulse);
    body.applyImpulse(_worldImpulse, false);
}

/** Apply a surface pressure-center load directly to its articulated rigid body. */
export function applyFlapSurfaceAerodynamics(
    body: RAPIER.RigidBody,
    orientation: THREE.Quaternion,
    input: FlapAerodynamicsInput,
    surface: FlapAerodynamicSurface,
    force: THREE.Vector3,
    dt: number,
): void {
    evaluateFlapSurfaceAerodynamics(input, surface, force);
    applyForceImpulse(body, orientation, force, input.velocity.length(), dt);
}

/** Evaluate and apply the rigid-body-equivalent load for a non-articulated assembly. */
export function applyFlapAerodynamics(
    body: RAPIER.RigidBody,
    orientation: THREE.Quaternion,
    input: FlapAerodynamicsInput,
    output: FlapAerodynamicsOutput,
    dt: number,
): void {
    evaluateFlapAerodynamics(input, output);
    applyForceImpulse(body, orientation, output.force, input.velocity.length(), dt);
    if (output.torque.lengthSq() > 0) {
        _worldTorqueImpulse.copy(output.torque).applyQuaternion(orientation).multiplyScalar(dt);
        body.applyTorqueImpulse(_worldTorqueImpulse, false);
    }
}

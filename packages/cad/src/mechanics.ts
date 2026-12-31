import * as THREE from "three";
import { BufferAttribute, BufferGeometry, Vector3 } from "three";
import { ConvexGeometry } from "three/addons/geometries/ConvexGeometry.js";
import { KhrValidationError, type Vec3Tuple, type QuatTuple } from "@khr3/core";
import type { KhrBodySpec } from "@khr3/core/bundle";
import { computeSignedGeometryVolume, roundHullMassProperties } from "./mass.js";

export interface WheelMass {
    object: THREE.Object3D;
    position: Vec3Tuple;
    radius: number;
    width: number;
    wheelDensity?: number;
}

export interface SuspensionMount {
    nodeName: string;
    position: Vec3Tuple;
    quaternion?: QuatTuple;
    travel: number;
    springK?: number;
    dampingC?: number;
    wheelDensity?: number;
}

/** Authoring budget only. Never supply these estimates as Rapier mass properties. */
export function computeAssemblyMassAndCom(bodies: readonly KhrBodySpec[], wheels: readonly WheelMass[] = []) {
    let totalDynamicMass = 0;
    const weighted = new THREE.Vector3();
    const center = new THREE.Vector3();
    const rotation = new THREE.Quaternion();
    for (const body of bodies) {
        if (body.isKinematic || body.mass === undefined) continue;
        center.fromArray(body.centerOfMass ?? [0, 0, 0]).applyQuaternion(rotation.fromArray(body.localQuaternion));
        center.add(new THREE.Vector3(...body.localPosition));
        weighted.addScaledVector(center, body.mass);
        totalDynamicMass += body.mass;
    }
    for (const wheel of wheels) {
        if (bodies.some(body => body.object === wheel.object)) continue;
        const mass = wheelMassKg(wheel);
        weighted.addScaledVector(center.fromArray(wheel.position), mass);
        totalDynamicMass += mass;
    }
    if (totalDynamicMass > 0) weighted.divideScalar(totalDynamicMass);
    return { totalDynamicMass, centerOfMass: weighted.toArray() };
}

export const STANDARD_GRAVITY = 9.81;
/** Effective density of the wheel and tyre envelope in kg/m³. */
export const DEFAULT_SI_WHEEL_DENSITY = 150;

export function wheelMassKg({ radius, width, wheelDensity = DEFAULT_SI_WHEEL_DENSITY }: Pick<WheelMass, "radius" | "width" | "wheelDensity">) {
    return Math.PI * radius ** 2 * width * wheelDensity;
}

/** Static sag as a fraction of travel. `solveWheelLoads` sizes the spring so rest compression is this. */
export const WHEEL_STATIC_SAG = 0.35;

/** How far above the authored hub the ShapeCastWheel origin sits, so rest sag puts the tire back on that hub. */
export function wheelJounceLift(travel: number, sag = travel * WHEEL_STATIC_SAG): number {
    return Math.max(0, travel - sag);
}

/** SI quarter-car solution. Bound compression travel by actual ground clearance. */
export function roadSuspension(massKg:number,count:number,travel:number,clearance:number) {
    if (!(Number.isFinite(massKg) && massKg > 0 && Number.isInteger(count) && count > 0 &&
        Number.isFinite(travel) && travel > 0 && Number.isFinite(clearance))) {
        throw new KhrValidationError("Invalid suspension geometry or corner load");
    }
    const omega=2*Math.PI*2.2, corner=massKg/count;
    const staticSag=STANDARD_GRAVITY/(omega*omega);
    return { springK:corner*omega*omega,dampingC:2*0.45*corner*omega,staticSag,
        travel:Math.min(travel,Math.max(0,clearance-0.025)+staticSag) };
}

/** Size the suspension for 35% static compression at the authored hub pose. */
export function solveWheelLoads<T extends SuspensionMount>(wheels: readonly T[], massKg: number, gravity = STANDARD_GRAVITY) {
    if (wheels.length && !(Number.isFinite(massKg) && massKg > 0)) {
        throw new KhrValidationError("Wheel sizing requires a positive mass budget");
    }
    if (!(gravity > 0 && Number.isFinite(gravity))) throw new KhrValidationError("Expected positive gravity");
    const cornerMassKg = massKg / wheels.length;
    const load = cornerMassKg * gravity;
    return wheels.map(tag => {
        const springK = tag.springK ?? load / (WHEEL_STATIC_SAG * tag.travel);
        const dampingC = tag.dampingC ?? Math.sqrt(springK * cornerMassKg);
        const wheelDensity = tag.wheelDensity ?? DEFAULT_SI_WHEEL_DENSITY;
        if (!(springK > 0 && dampingC >= 0 && tag.travel > 0 && Number.isFinite(springK + dampingC + tag.travel))) {
            throw new KhrValidationError(`Invalid suspension on "${tag.nodeName}"`);
        }
        const offset = new THREE.Vector3(0, Math.max(0, tag.travel - load / springK), 0);
        if (tag.quaternion) offset.applyQuaternion(new THREE.Quaternion(...tag.quaternion).normalize());
        const mountPos = offset.add(new THREE.Vector3(...tag.position)).toArray();
        return { tag, cornerMassKg, springK, dampingC, wheelDensity, mountPos };
    });
}

/** Sum non-overlapping solids in m³. Returns zero for open surfaces or shapes requiring native integration. */
export function solidVolume(body: Pick<KhrBodySpec, "colliders">) {
    let total = 0;
    for (const { shape: s } of body.colliders) {
        if (s.type === "plane" || s.type === "trimesh" || s.type === "convexDecomposition") return 0;
        if ("borderRadius" in s && s.borderRadius) return 0;
        if (s.type === "box") total += s.size[0] * s.size[1] * s.size[2];
        else if (s.type === "convexHull" || s.type === "convexMesh") {
            let hull: BufferGeometry;
            if (s.type === "convexMesh") {
                hull = new BufferGeometry();
                hull.setAttribute("position", new BufferAttribute(s.vertices, 3));
                hull.setIndex(new BufferAttribute(s.indices, 1));
            } else {
                const points = [];
                for (let i = 0; i < s.vertices.length; i += 3)
                    points.push(new Vector3().fromArray(s.vertices, i));
                hull = new ConvexGeometry(points);
            }
            try {
                const volume = Math.abs(computeSignedGeometryVolume(hull));
                if (!volume) return 0;
                total += volume;
            } finally {
                hull.dispose();
            }
        } else total += roundHullMassProperties(s).volume;
    }
    return Number.isFinite(total) ? total : 0;
}

export interface PartMassItem {
    massKg: number;
    center: [number, number, number];
    articulated?: boolean;
    name?: string;
}

export interface MassSummary {
    totalMassKg: number;
    chassisMassKg: number;
    centerOfMass: [number, number, number];
    clampWarnings?: string[];
}

export interface ChassisColliderBox {
    name: string;
    size: [number, number, number];
    center: [number, number, number];
    rotation?: [number, number, number];
}

export function computeCompositeMass(parts: readonly PartMassItem[]): MassSummary {
    if (parts.length === 0) throw new Error("computeCompositeMass: vehicle has no mass parts");
    const clampWarnings: string[] = [];
    const resolved = parts.map((part, index) => {
        const label = part.name ?? `part ${index + 1}`;
        if (!Number.isFinite(part.massKg)) throw new Error(`computeCompositeMass: ${label} has non-finite mass`);
        if (!part.center.every(Number.isFinite)) throw new Error(`computeCompositeMass: ${label} has a non-finite center`);
        const massKg = Math.max(0.05, part.massKg);
        if (massKg !== part.massKg) clampWarnings.push(`${label}: mass clamped from ${part.massKg} kg to ${massKg} kg`);
        return { ...part, massKg };
    });
    const totalMass = resolved.reduce((sum, part) => sum + part.massKg, 0);
    const nonArticulated = resolved.filter((part) => !part.articulated);
    const bodyParts = nonArticulated.length > 0 ? nonArticulated : resolved;
    const bodyMass = bodyParts.reduce((sum, part) => sum + part.massKg, 0);
    const chassisMass = Math.max(50, nonArticulated.length > 0 ? bodyMass : totalMass);
    if (nonArticulated.length > 0 && chassisMass !== bodyMass) {
        clampWarnings.push(`Chassis: mass clamped from ${bodyMass} kg to ${chassisMass} kg`);
    }
    const center: [number, number, number] = [0, 0, 0];
    for (const part of bodyParts) {
        for (let axis = 0; axis < 3; axis++) center[axis]! += part.massKg * part.center[axis]!;
    }
    for (let axis = 0; axis < 3; axis++) center[axis]! /= bodyMass;
    return {
        totalMassKg: totalMass,
        chassisMassKg: chassisMass,
        centerOfMass: center,
        ...(clampWarnings.length > 0 ? { clampWarnings } : {}),
    };
}

import { drivenAxis } from "./authoring.js";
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

export interface AssemblyEdits {
    materials?: Record<string, { density?: number; friction?: number; restitution?: number }>;
    joints?: Record<string, {
        fraction?: number; stiffness?: number; damping?: number; velocity?: number; travel?: number;
    }>;
}

/** Apply independent author edits to a newly constructed assembly. Validate
 * every target before mutating the shared body, collider and joint records. */
export function applyAssemblyEdits(bodies: readonly KhrBodySpec[], edits: AssemblyEdits) {
    const byName = new Map(bodies.map(body => [body.nodeName,body]));
    const changes: Array<() => void> = [];
    for (const [name, { density, friction, restitution }] of Object.entries(edits.materials ?? {})) {
        const body = byName.get(name);
        if (!body?.colliders.length) throw new RangeError("Missing material body " + name);
        if (friction !== undefined && !(Number.isFinite(friction) && friction >= 0) ||
            restitution !== undefined && !(restitution >= 0 && restitution <= 1))
            throw new RangeError("Invalid surface on " + name);
        if (density !== undefined) {
            const volume = solidVolume(body);
            const mass = volume * density;
            const previous = body.mass;
            if (!previous || body.isKinematic || !Number.isFinite(mass) || mass <= 0)
                throw new RangeError("Density needs a dynamic solid: " + name);
            changes.push(() => {
                if (body.inertiaDiagonal)
                    body.inertiaDiagonal = body.inertiaDiagonal.map(n => n * mass / previous) as Vec3Tuple;
                body.mass = mass;
            });
        }
        changes.push(() => {
            for (const c of body.colliders) {
                if (density !== undefined) c.density = density;
                if (friction !== undefined) c.friction = c.staticFriction = c.dynamicFriction = friction;
                if (restitution !== undefined) c.restitution = restitution;
            }
        });
    }
    for (const [name, edit] of Object.entries(edits.joints ?? {})) {
        const j = byName.get(name)?.joint;
        if (!j?.limits || (j.kind !== "prismatic" && j.kind !== "revolute"))
            throw new RangeError("Missing driven joint " + name);
        const [lo, hi] = j.limits;
        const travel = edit.travel ?? 1;
        if (!(travel > 0) || (edit.fraction !== undefined && !(edit.fraction >= 0 && edit.fraction <= 1)))
            throw new RangeError("Invalid joint travel on " + name);
        const end = Math.abs(lo) > Math.abs(hi) ? lo : hi;
        const drive = j.drive ?? j.drives[0];
        const axis = drivenAxis({
            kind:j.kind, axis:j.axis, limits:[lo * travel, hi * travel],
            mode:drive?.mode, maxForce:drive?.maxForce,
            stiffness:edit.stiffness ?? drive?.stiffness ?? 120,
            damping:edit.damping ?? drive?.damping ?? 22,
            positionTarget:edit.fraction === undefined ? drive?.positionTarget : end * travel * edit.fraction,
            velocityTarget:edit.velocity ?? drive?.velocityTarget,
        });
        changes.push(() => {
            Object.assign(j,axis);
            // Raw definitions carry the pre-edit stops. Re-encode the edited axis on export.
            delete j.definition;
            j.axes = j.axes?.map(value => Array.isArray(value) ? axis.limits! : value);
        });
    }
    for (const change of changes) change();
}

/** Store socket edits in the assembly frame and update the owning node in its
 * parent frame. Never overwrite a real node with another socket's short name. */
export function placeAssemblySockets(
    assembly: {
        scene: THREE.Object3D;
        sockets: Record<string, Vec3Tuple>;
        socketPoses: Record<string, import("@khr3/core/bundle").KhrSocketPose>;
    },
    edits: Readonly<Record<string, Vec3Tuple>>,
) {
    const {scene, socketPoses, sockets} = assembly;
    const updates = Object.entries(edits).map(([id,position]) => {
        const pose = socketPoses[id], node = scene.getObjectByName(id);
        if (!pose || !node?.parent) throw new RangeError("Missing socket " + id);
        if (position.length !== 3 || !position.every(Number.isFinite)) throw new RangeError("Invalid position " + id);
        let depth = 0;
        for (let p: THREE.Object3D | null = node; p; p = p.parent) depth++;
        return {id, position, node, pose, depth};
    });
    for (const {id,position,node,pose} of updates.sort((a,b)=>a.depth-b.depth)) {
        node.position.copy(node.parent!.worldToLocal(scene.localToWorld(new Vector3(...position))));
        const short = id.replace(/^(Socket|IK)_/i, "");
        for (const alias of new Set([short, short[0]?.toLowerCase() + short.slice(1), id])) {
            const target = socketPoses[alias];
            if (!target || (alias !== id && scene.getObjectByName(alias))) continue;
            target.position.splice(0, 3, ...position);
            sockets[alias] = target.position;
        }
        node.userData.ikSocketPose = { ...node.userData.ikSocketPose, ...pose };
    }
}

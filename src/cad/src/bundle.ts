import * as THREE from "three";
import {
    cloneKhrBundle, KhrValidationError,
    type KhrAssetBundle, type KhrBodySpec, type KhrJointSpec, type QuatTuple, type Vec3Tuple,
} from "./khr/index.js";

/** Throws when a node's world scale is not approximately unit scale. */
export function assertUnitScale(scale: unknown, owner: string): void {
    const s = scale as { x: number; y: number; z: number };
    const tol = 1e-4;
    if (!(Math.abs(s.x - 1) < tol && Math.abs(s.y - 1) < tol && Math.abs(s.z - 1) < tol)) {
        throw new KhrValidationError(`Non-unit scale on "${owner}": [${s.x}, ${s.y}, ${s.z}]`);
    }
}
import type { CarConfigType, DroneConfigType, ShapeCastWheelProps, ThrustPropellerProps } from "./ecctrlTypes.js";

export interface KolmoSocketPose {
    name: string;
    position: Vec3Tuple;
    quaternion: QuatTuple;
    parentPartName: string | null;
}

interface Rotor {
    nodeName: string;
    object: THREE.Object3D;
    position: Vec3Tuple;
    quaternion?: QuatTuple;
}

export interface EcctrlWheelTag extends Rotor, Pick<ShapeCastWheelProps,
    "springK" | "dampingC" | "maxBrakeTorque" | "steerInvert" | "driveInvert" | "driveTorqueWeight" |
    "rollingResistanceCoef" | "tireGripFactor" | "latFrictionEllipseScale" | "relaxLngRate" |
    "relaxLatRate" | "lngSlipRatioCurveData" | "latSlipRatioCurveData"> {
    radius: number;
    width: number;
    steer: boolean;
    drive: boolean;
    brake: boolean;
    travel: number;
    maxSteeringAngle?: number;
    wheelDensity?: number;
}

export interface EcctrlPropellerTag extends Rotor, Pick<ThrustPropellerProps,
    "torqueRatio" | "invertThrust" | "invertTorque"> {
    maxThrust: number;
    spinVisual?: boolean;
    idleSpin?: number;
    boostMultiplier?: number;
    maxGimbalAngle?: number;
}

/** Authoring metadata for aircraft, separate from ecctrl's drone settings. */
export interface FlightConfig {
    controlMode?: "FLIGHT" | "6DOF" | "VELOCITY" | "POSITION";
    wingArea?: number;
    aspectRatio?: number;
    liftSlope?: number;
    zeroLiftDrag?: number;
    inducedDragFactor?: number;
    sideForceSlope?: number;
    stallAngle?: number;
    airDensity?: number;
    aeroCenterOffset?: Vec3Tuple;
    maxPitchRate?: number;
    maxRollRate?: number;
    maxYawRate?: number;
    rateP?: number;
    turnCoordGain?: number;
    controlAuthorityTorque?: number;
    baseControlTorque?: number;
    throttleRate?: number;
    autoThrottleDecay?: boolean;
    linearDamping6DOF?: number;
}

export interface KolmoJointSpec extends KhrJointSpec {
    role?: string | null;
}

export interface KolmoBodySpec extends KhrBodySpec {
    role?: string | null;
    breakaway?: { breakImpulseNs: number; latchImpulseNs?: number };
    joint: KolmoJointSpec | null;
}

/** Core owns the scene, rigid bodies and triggers. Kolmo owns the asset metadata. */
export interface KolmoAssetBundle extends KhrAssetBundle {
    bodies: KolmoBodySpec[];
    wheels: EcctrlWheelTag[];
    propellers: EcctrlPropellerTag[];
    sockets: Record<string, Vec3Tuple>;
    socketPoses: Record<string, KolmoSocketPose>;
    totalDynamicMass: number;
    centerOfMass: Vec3Tuple;
    tune?: CarConfigType;
    droneTune?: DroneConfigType;
    flightTune?: FlightConfig;
}

export function assertSceneIdentityWorldScale(root: THREE.Object3D): void {
    root.updateWorldMatrix(true, true);
    const scale = new THREE.Vector3();
    root.traverse(node => {
        scale.setFromMatrixScale(node.matrixWorld);
        if (node.matrixWorld.determinant() < 0) scale.x *= -1;
        assertUnitScale(scale, node.name || node.uuid);
    });
}

/** Authoring budget only. Never supply these estimates as Rapier mass properties. */
export function computeAssemblyMassAndCom(bodies: readonly KhrBodySpec[]) {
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
    if (totalDynamicMass > 0) weighted.divideScalar(totalDynamicMass);
    return { totalDynamicMass, centerOfMass: weighted.toArray() };
}

export const STANDARD_GRAVITY = 9.81;
/** Static sag as a fraction of travel. `solveWheelLoads` sizes the spring so rest compression is this. */
export const WHEEL_STATIC_SAG = 0.35;

/** How far above the authored hub the ShapeCastWheel origin sits, so rest sag puts the tire back on that hub. */
export function wheelJounceLift(travel: number): number {
    return Math.max(0, travel * (1 - WHEEL_STATIC_SAG));
}

/** Size the stock ecctrl suspension for 35% static compression at the authored hub pose. */
export function solveWheelLoads(wheels: readonly EcctrlWheelTag[], massKg: number, gravity = STANDARD_GRAVITY) {
    if (wheels.length && !(Number.isFinite(massKg) && massKg > 0)) {
        throw new KhrValidationError("Wheel sizing requires a positive mass budget");
    }
    const cornerMassKg = massKg / wheels.length;
    const load = cornerMassKg * gravity;
    return wheels.map(tag => {
        const springK = tag.springK ?? load / (0.35 * tag.travel);
        const dampingC = tag.dampingC ?? 1.4 * Math.sqrt(springK * cornerMassKg);
        if (!(springK > 0 && dampingC >= 0 && tag.travel > 0 && Number.isFinite(springK + dampingC + tag.travel))) {
            throw new KhrValidationError(`Invalid suspension on "${tag.nodeName}"`);
        }
        const offset = new THREE.Vector3(0, Math.max(0, tag.travel - load / springK), 0);
        if (tag.quaternion) offset.applyQuaternion(new THREE.Quaternion(...tag.quaternion).normalize());
        const mountPos = offset.add(new THREE.Vector3(...tag.position)).toArray();
        return { tag, cornerMassKg, springK, dampingC, mountPos };
    });
}

/** Core restores mounted subtrees while cloning. Rebind the asset tags to that new graph. */
export function cloneKolmoBundle(source: KolmoAssetBundle): KolmoAssetBundle {
    const cloned = cloneKhrBundle(source);
    const nodes = new Map<string, THREE.Object3D>();
    cloned.scene.traverse(node => nodes.set(node.name, node));
    function cloneRotor<T extends Rotor>({ object, ...data }: T) {
        const target = nodes.get(object.name);
        if (!target) throw new KhrValidationError(`Missing cloned rotor "${object.name}"`);
        return { ...structuredClone(data), object: target };
    }
    const { scene, bodies, triggers, wheels, propellers, ...metadata } = source;
    return {
        ...cloned,
        ...structuredClone(metadata),
        wheels: wheels.map(tag => cloneRotor(tag)),
        propellers: propellers.map(tag => cloneRotor(tag)),
    };
}

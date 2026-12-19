import type { CurveData } from "./ecctrlTypes.js";
import type { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { z } from "zod";
import {
    computeAssemblyMassAndCom,
    type EcctrlPropellerTag,
    type EcctrlWheelTag,
    type KolmoAssetBundle,
    type KolmoSocketPose,
} from "./bundle.js";
import {
    exportKhrGlb,
    type KhrAssetBundle,
    type KhrExportNodeSpec,
    type LoadKhrGlbOptions,
} from "./khr/index.js";

const vec3 = z.tuple([z.number(), z.number(), z.number()]);
const quat = z.tuple([z.number(), z.number(), z.number(), z.number()]);

/** Serializable wheel tuning stored on the wheel node as `extras.ecctrl`. */
export const wheelExtras = z.object({
    radius: z.number().positive(),
    width: z.number().positive(),
    steer: z.boolean().default(false),
    drive: z.boolean().default(false),
    brake: z.boolean().default(true),
    travel: z.number().positive(),
    position: vec3.optional(),
    quaternion: quat.optional(),
    maxSteeringAngle: z.number().optional(),
    springK: z.number().optional(),
    dampingC: z.number().optional(),
    driveTorqueWeight: z.number().optional(),
    tireGripFactor: z.number().optional(),
    rollingResistanceCoef: z.number().optional(),
    steerInvert: z.boolean().optional(),
    driveInvert: z.boolean().optional(),
    maxBrakeTorque: z.number().optional(),
    wheelDensity: z.number().optional(),
    latFrictionEllipseScale: z.number().optional(),
    relaxLngRate: z.number().optional(),
    relaxLatRate: z.number().optional(),
    lngSlipRatioCurveData: z.custom<CurveData>().optional(),
    latSlipRatioCurveData: z.custom<CurveData>().optional(),
});

const propellerExtras = z.object({
    maxThrust: z.number().positive(),
    maxGimbalAngle: z.number().optional(),
    torqueRatio: z.number().optional(),
    invertThrust: z.boolean().optional(),
    invertTorque: z.boolean().optional(),
    spinVisual: z.boolean().optional(),
    boostMultiplier: z.number().optional(),
    idleSpin: z.number().optional(),
});

export interface VehicleWheelExport {
    radius: number;
    width: number;
    steering?: boolean;
    propulsion?: boolean;
    currentSteeringRatio?: number;
    maxSteeringAngle?: number;
    suspensionStiffness?: number;
    suspensionDampingCompression?: number;
    suspensionDampingRebound?: number;
    suspensionTravel?: number;
    maxForce?: number;
}

export interface VehicleThrusterExport {
    maxForce: number;
    maxGimbalAngle?: number;
}

/** Authoring node passed to `exportVehicleGlb`. Wheel and thruster fields land in `extras.ecctrl`. */
export interface VehicleExportNode extends KhrExportNodeSpec {
    wheel?: VehicleWheelExport;
    thruster?: VehicleThrusterExport;
}

export function assetMetadataOptions(): LoadKhrGlbOptions {
    return {};
}

/** KHR physics and `extras.ecctrl` are the asset contract. No OMI loader plugin. */
export function registerVehicleExtensions(loader: GLTFLoader): void {
    void loader;
}

function asRecord(value: unknown): Record<string, unknown> | null {
    if (!value || typeof value !== "object" || Array.isArray(value)) return null;
    return value as Record<string, unknown>;
}

function ecctrlOf(object: { userData: Record<string, unknown> }): Record<string, unknown> | null {
    return asRecord(object.userData.ecctrl);
}

/**
 * Reads a parsed KHR bundle plus root and node `extras.ecctrl` into a `KolmoAssetBundle`.
 * Wheel and propeller tables are taken from `userData.ecctrl` on the scene graph.
 */
export function readKolmoBundle(asset: KhrAssetBundle): KolmoAssetBundle {
    const wheels: EcctrlWheelTag[] = [];
    const propellers: EcctrlPropellerTag[] = [];
    const sockets: Record<string, [number, number, number]> = {};
    const socketPoses: Record<string, KolmoSocketPose> = {};
    asset.scene.traverse((object) => {
        const ecctrl = ecctrlOf(object);
        if (!ecctrl || !object.name) return;
        const wheel = wheelExtras.safeParse(ecctrl);
        if (wheel.success && object !== asset.scene) {
            wheels.push({
                nodeName: object.name,
                object,
                position: wheel.data.position ?? [object.position.x, object.position.y, object.position.z],
                quaternion: wheel.data.quaternion,
                radius: wheel.data.radius,
                width: wheel.data.width,
                steer: wheel.data.steer,
                drive: wheel.data.drive,
                brake: wheel.data.brake,
                travel: wheel.data.travel,
                maxSteeringAngle: wheel.data.maxSteeringAngle,
                springK: wheel.data.springK,
                dampingC: wheel.data.dampingC,
                driveTorqueWeight: wheel.data.driveTorqueWeight,
                tireGripFactor: wheel.data.tireGripFactor,
                rollingResistanceCoef: wheel.data.rollingResistanceCoef,
                steerInvert: wheel.data.steerInvert,
                driveInvert: wheel.data.driveInvert,
                maxBrakeTorque: wheel.data.maxBrakeTorque,
                wheelDensity: wheel.data.wheelDensity,
                latFrictionEllipseScale: wheel.data.latFrictionEllipseScale,
                relaxLngRate: wheel.data.relaxLngRate,
                relaxLatRate: wheel.data.relaxLatRate,
                lngSlipRatioCurveData: wheel.data.lngSlipRatioCurveData,
                latSlipRatioCurveData: wheel.data.latSlipRatioCurveData,
            });
            return;
        }
        const propeller = propellerExtras.safeParse(ecctrl);
        if (propeller.success && object !== asset.scene) {
            propellers.push({
                nodeName: object.name,
                object,
                position: [object.position.x, object.position.y, object.position.z],
                maxThrust: propeller.data.maxThrust,
                maxGimbalAngle: propeller.data.maxGimbalAngle,
                torqueRatio: propeller.data.torqueRatio,
                invertThrust: propeller.data.invertThrust,
                invertTorque: propeller.data.invertTorque,
                spinVisual: propeller.data.spinVisual,
                boostMultiplier: propeller.data.boostMultiplier,
                idleSpin: propeller.data.idleSpin,
            });
        }
    });
    const root = ecctrlOf(asset.scene) ?? {};
    const rootSockets = asRecord(root.sockets);
    if (rootSockets) {
        for (const [name, value] of Object.entries(rootSockets)) {
            const parsed = vec3.safeParse(value);
            if (parsed.success) sockets[name] = parsed.data;
        }
    }
    const rootPoses = asRecord(root.socketPoses);
    if (rootPoses) {
        for (const [name, value] of Object.entries(rootPoses)) {
            const rec = asRecord(value);
            const position = vec3.safeParse(rec?.position);
            const quaternion = quat.safeParse(rec?.quaternion);
            if (position.success && quaternion.success) {
                socketPoses[name] = {
                    name,
                    position: position.data,
                    quaternion: quaternion.data,
                    parentPartName: typeof rec?.parentPartName === "string" ? rec.parentPartName : null,
                };
            }
        }
    }
    const mass = computeAssemblyMassAndCom(asset.bodies);
    return {
        ...asset,
        wheels,
        propellers,
        sockets,
        socketPoses,
        totalDynamicMass: mass.totalDynamicMass,
        centerOfMass: mass.centerOfMass,
        tune: asRecord(root.tune) as KolmoAssetBundle["tune"],
        droneTune: asRecord(root.droneTune) as KolmoAssetBundle["droneTune"],
        flightTune: asRecord(root.flightTune) as KolmoAssetBundle["flightTune"],
    };
}

function withControllerExtras(spec: VehicleExportNode): KhrExportNodeSpec {
    const { wheel, thruster, extras, ...rest } = spec;
    const ecctrl: Record<string, unknown> = { ...asRecord(extras?.ecctrl) };
    if (wheel) {
        Object.assign(ecctrl, {
            radius: wheel.radius,
            width: wheel.width,
            steer: Boolean(wheel.steering),
            drive: Boolean(wheel.propulsion),
            brake: wheel.maxForce === undefined ? true : wheel.maxForce > 0,
            travel: wheel.suspensionTravel ?? 0.12,
            ...(wheel.maxSteeringAngle !== undefined ? { maxSteeringAngle: wheel.maxSteeringAngle } : {}),
            ...(wheel.suspensionStiffness !== undefined ? { springK: wheel.suspensionStiffness } : {}),
            ...(wheel.suspensionDampingCompression !== undefined ? { dampingC: wheel.suspensionDampingCompression } : {}),
            ...(wheel.currentSteeringRatio !== undefined && wheel.currentSteeringRatio < 0 ? { steerInvert: true } : {}),
            ...(wheel.maxForce !== undefined ? { maxBrakeTorque: wheel.maxForce * wheel.radius } : {}),
        });
    }
    if (thruster) {
        ecctrl.maxThrust = thruster.maxForce;
        if (thruster.maxGimbalAngle !== undefined) ecctrl.maxGimbalAngle = thruster.maxGimbalAngle;
    }
    const nextExtras = { ...extras };
    if (Object.keys(ecctrl).length > 0) nextExtras.ecctrl = { ...asRecord(nextExtras.ecctrl), ...ecctrl };
    return { ...rest, ...(Object.keys(nextExtras).length > 0 ? { extras: nextExtras } : {}) };
}

/** Writes KHR physics plus `extras.ecctrl`. Wheel and thruster fields are not a second physics extension. */
export function exportVehicleGlb(
    root: Parameters<typeof exportKhrGlb>[0],
    specs: readonly VehicleExportNode[],
    sceneExtras?: Record<string, unknown>,
): Promise<ArrayBuffer> {
    const extras = sceneExtras ? { ...sceneExtras } : undefined;
    if (extras && (extras.tune || extras.droneTune || extras.flightTune || extras.ikSockets || extras.ikSocketPoses)) {
        extras.ecctrl = {
            ...asRecord(extras.ecctrl),
            ...(extras.tune ? { tune: extras.tune } : {}),
            ...(extras.droneTune ? { droneTune: extras.droneTune } : {}),
            ...(extras.flightTune ? { flightTune: extras.flightTune } : {}),
            ...(extras.ikSockets ? { sockets: extras.ikSockets } : {}),
            ...(extras.ikSocketPoses ? { socketPoses: extras.ikSocketPoses } : {}),
        };
    }
    return exportKhrGlb(root, specs.map(withControllerExtras), extras);
}

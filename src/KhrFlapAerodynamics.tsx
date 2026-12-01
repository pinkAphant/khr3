import { useMemo } from "react";
import * as THREE from "three";
import { useFrame } from "@react-three/fiber";
import { useRapier } from "@react-three/rapier";
import type { DroneControlMode, EcctrlVehicleHandle } from "@pinkaphant/ecctrl/vehicle";
import { applyFlapSurfaceAerodynamics, type FlapAerodynamicSurface, type FlapAerodynamicsInput } from "./flapAerodynamics.js";
import { isLiveRapierBody } from "./inertia.js";
import type { KhrFlightConfig } from "./types.js";
import type { KhrVehicleJointsHandle } from "./vehicleJoints.js";

export function KhrFlapAerodynamics({
    enable,
    controlMode,
    flightConfig,
    vehicleRef,
    jointsRef,
}: {
    enable: boolean;
    controlMode: DroneControlMode | undefined;
    flightConfig: Partial<KhrFlightConfig> | undefined;
    vehicleRef: React.RefObject<EcctrlVehicleHandle | null>;
    jointsRef: React.RefObject<KhrVehicleJointsHandle | null>;
}): null {
    const { world } = useRapier();
    const input = useMemo<FlapAerodynamicsInput>(() => ({
        velocity: new THREE.Vector3(),
        airDensity: 1.225,
        wingArea: 14,
        aspectRatio: 6.5,
        stallAngle: 0.32,
        left: { angle: 0, offset: new THREE.Vector3(), attached: false },
        right: { angle: 0, offset: new THREE.Vector3(), attached: false },
    }), []);
    const force = useMemo(() => new THREE.Vector3(), []);
    const orientation = useMemo(() => new THREE.Quaternion(), []);
    const inverseOrientation = useMemo(() => new THREE.Quaternion(), []);

    useFrame(() => {
        if (!enable || controlMode !== "FLIGHT" || world.timestep <= 0)
            return;
        const body = vehicleRef.current?.body;
        const joints = jointsRef.current;
        if (!body || !joints || !isLiveRapierBody(world, body) || body.isSleeping())
            return;

        const rotation = body.rotation();
        orientation.set(rotation.x, rotation.y, rotation.z, rotation.w);
        inverseOrientation.copy(orientation).invert();
        const velocity = body.linvel();
        input.velocity.set(velocity.x, velocity.y, velocity.z).applyQuaternion(inverseOrientation);
        input.airDensity = flightConfig?.airDensity ?? 1.225;
        input.wingArea = flightConfig?.wingArea ?? 14;
        input.aspectRatio = flightConfig?.aspectRatio ?? 6.5;
        input.stallAngle = flightConfig?.stallAngle ?? 0.32;

        for (let side = 0; side < 2; side++) {
            const name = side === 0 ? "flap_l" : "flap_r";
            const surface: FlapAerodynamicSurface = side === 0 ? input.left : input.right;
            const runtime = joints.getJointRuntime(name);
            const flapBody = joints.getBody(name);
            const angle = joints.getJointAngle(name);
            if (!runtime || runtime.detached || !flapBody || angle === null || !isLiveRapierBody(world, flapBody)) {
                surface.attached = false;
                surface.angle = 0;
                continue;
            }
            surface.attached = true;
            surface.angle = angle;
            applyFlapSurfaceAerodynamics(flapBody, orientation, input, surface, force, world.timestep);
        }
    });
    return null;
}

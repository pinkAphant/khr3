import React, { useMemo, type ReactNode, type RefObject } from "react";
import { useFrame } from "@react-three/fiber";
import { Physics, useRapier, type PhysicsProps } from "@react-three/rapier";
import { TimeControl } from "@pinkaphant/ecctrl/time";
import { JointRegistryContext, type JointRuntime } from "./types.js";
import { resolvePhysicsStep } from "./physicsStep.js";

export type TimeControlValue = number | RefObject<number>;

export interface PhysicsWorldProps extends Omit<PhysicsProps, "paused" | "timeStep" | "gravity" | "children"> {
    paused?: boolean;
    timeScale?: TimeControlValue;
    maxDelta?: TimeControlValue;
    gravity?: [number, number, number];
    children: ReactNode;
}

const readVal = (v: TimeControlValue): number => (typeof v === "number" ? v : v.current);

function TimestepPresync({ paused, timeScale, maxDelta }: { paused: boolean; timeScale: TimeControlValue; maxDelta: TimeControlValue }): null {
    const { world } = useRapier();
    // Publishes world.timestep BEFORE scene useFrame callbacks (EcctrlVehicle, ShapeCastWheel,
    // ThrustPropeller, KhrFlapAerodynamics) queue impulses; <TimeControl> steps Rapier AFTER children.
    useFrame((_, delta) => {
        world.timestep = resolvePhysicsStep(paused, delta, readVal(timeScale), readVal(maxDelta));
    });
    return null;
}

export function PhysicsWorld({
    paused = false,
    timeScale = 1,
    maxDelta = 1 / 30,
    gravity = [0, -9.81, 0],
    children,
    ...physicsProps
}: PhysicsWorldProps): React.JSX.Element {
    const jointRegistry = useMemo(() => new Set<JointRuntime>(), []);
    return (
        <JointRegistryContext.Provider value={jointRegistry}>
            <Physics {...physicsProps} paused timeStep="vary" gravity={gravity}>
                <TimestepPresync paused={paused} timeScale={timeScale} maxDelta={maxDelta} />
                {children}
                <TimeControl paused={paused} timeScale={timeScale} maxDelta={maxDelta} />
            </Physics>
        </JointRegistryContext.Provider>
    );
}

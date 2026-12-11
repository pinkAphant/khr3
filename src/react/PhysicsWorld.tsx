import React, { useMemo, type ReactNode, type RefObject } from "react";
import { useFrame } from "@react-three/fiber";
import { Physics, useRapier, type PhysicsProps } from "@react-three/rapier";
import { resolvePhysicsStep } from "../core/assemblyPlan.js";
import type { JointRuntime } from "../core/types.js";
import { JointRegistryContext } from "./context.js";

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
    // Publishes world.timestep BEFORE scene useFrame callbacks queue impulses;
    // <TimeStepper> steps Rapier AFTER children.
    useFrame((_, delta) => {
        world.timestep = resolvePhysicsStep(paused, delta, readVal(timeScale), readVal(maxDelta));
    });
    return null;
}

function TimeStepper({ paused, timeScale, maxDelta }: { paused: boolean; timeScale: TimeControlValue; maxDelta: TimeControlValue }): null {
    const { step } = useRapier();
    useFrame((_, delta) => {
        const dt = resolvePhysicsStep(paused, delta, readVal(timeScale), readVal(maxDelta));
        if (dt > 0)
            step(dt);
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
                <TimeStepper paused={paused} timeScale={timeScale} maxDelta={maxDelta} />
            </Physics>
        </JointRegistryContext.Provider>
    );
}

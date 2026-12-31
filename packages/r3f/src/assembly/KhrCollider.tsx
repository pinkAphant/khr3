import React, { useEffect, useMemo, useRef, useState } from "react";
import * as THREE from "three";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import {
    BallCollider,
    CapsuleCollider,
    CoefficientCombineRule,
    ConeCollider,
    ConvexHullCollider,
    ConvexMeshCollider,
    RoundConvexHullCollider,
    RoundConvexMeshCollider,
    RoundCuboidCollider,
    RoundCylinderCollider,
    RoundTriangleCollider,
    TaperedCapsuleCollider,
    TaperedCylinderCollider,
    CuboidCollider,
    CylinderCollider,
    RoundConeCollider,
    TrimeshCollider,
    useRapier,
    type IntersectionEnterHandler,
    type IntersectionExitHandler,
    type RapierCollider,
    type RapierRigidBody,
} from "@pinkaphant/react-three-rapier";
import { isLiveRapierBody } from "./liveBody.js";
import { KhrValidationError, type KhrCombineMode } from "@khr3/core";
import { KHR_TRIMESH_FLAGS } from "./liveBody.js";
import { type KhrColliderSpec } from "@khr3/core/bundle";
import { assignRef } from "./context.js";

export { KHR_TRIMESH_FLAGS };

/**
 * Collision types for trigger sensors: every pair Rapier reports by default plus kinematic-vs-fixed,
 * never fixed-vs-fixed, so a static trigger does not fire against static terrain on load.
 */
export const KHR_TRIGGER_COLLISION_TYPES = RAPIER.ActiveCollisionTypes.DEFAULT | RAPIER.ActiveCollisionTypes.KINEMATIC_FIXED;

const FINITE_PLANE_HALF_THICKNESS = 0.001;

const COMBINE_RULES: Record<KhrCombineMode, CoefficientCombineRule> = {
    average: CoefficientCombineRule.Average,
    minimum: CoefficientCombineRule.Min,
    maximum: CoefficientCombineRule.Max,
    multiply: CoefficientCombineRule.Multiply,
};

export interface KhrColliderProps {
    c: KhrColliderSpec;
    /** Native parent for infinite planes and decomposed meshes. Omit to use the nearest enclosing RigidBody. */
    parentBody?: RapierRigidBody | null;
    position?: [number, number, number];
    quaternion?: [number, number, number, number];
    density?: number;
    collisionGroups?: number;
    solverGroups?: number;
    /** Mount as a trigger: a sensor with zero density that reports overlaps and never pushes back. */
    sensor?: boolean;
    onIntersectionEnter?: IntersectionEnterHandler;
    onIntersectionExit?: IntersectionExitHandler;
    ref?: React.Ref<RapierCollider>;
}

type CommonColliderProps = {
    ref?: React.Ref<RapierCollider>;
    position: [number, number, number];
    quaternion: [number, number, number, number];
    density?: number;
    friction?: number;
    restitution?: number;
    frictionCombineRule?: CoefficientCombineRule;
    restitutionCombineRule?: CoefficientCombineRule;
    collisionGroups?: number;
    solverGroups?: number;
    sensor?: boolean;
    activeCollisionTypes?: RAPIER.ActiveCollisionTypes;
    onIntersectionEnter?: IntersectionEnterHandler;
    onIntersectionExit?: IntersectionExitHandler;
};

function DoubleSidedFinitePlaneCollider({
    sizeX,
    sizeZ,
    common,
}: {
    sizeX: number;
    sizeZ: number;
    common: CommonColliderProps;
}): React.JSX.Element {
    const [vertices, indices] = useMemo(() => {
        const hx = sizeX * 0.5;
        const hz = sizeZ * 0.5;
        return [
            new Float32Array([
                -hx, 0, -hz,
                hx, 0, -hz,
                hx, 0, hz,
                -hx, 0, hz,
            ]),
            new Uint32Array([
                0, 2, 1,
                0, 3, 2,
            ]),
        ];
    }, [sizeX, sizeZ]);
    return <TrimeshCollider args={[vertices, indices, KHR_TRIMESH_FLAGS] as unknown as [Float32Array, Uint32Array]} {...common} />;
}

function enclosingBody(object: THREE.Object3D, states: ReturnType<typeof useRapier>["rigidBodyStates"]) {
    for (let parent = object.parent; parent; parent = parent.parent) {
        for (const state of states.values()) {
            if (state.object === parent) return state.rigidBody;
        }
    }
    throw new KhrValidationError("Descriptor collider requires a parent <RigidBody>");
}

function DescriptorCollider({
    parentBody,
    c,
    position,
    quaternion,
    density,
    collisionGroups,
    solverGroups,
    sensor,
    onIntersectionEnter,
    onIntersectionExit,
    colliderRef,
}: {
    parentBody?: RapierRigidBody | null;
    c: KhrColliderSpec;
    position: [number, number, number];
    quaternion: [number, number, number, number];
    density?: number;
    collisionGroups?: number;
    solverGroups?: number;
    sensor?: boolean;
    onIntersectionEnter?: IntersectionEnterHandler;
    onIntersectionExit?: IntersectionExitHandler;
    colliderRef?: React.Ref<RapierCollider>;
}): React.JSX.Element {
    const { rapier, world, colliderStates, colliderEvents, rigidBodyStates } = useRapier();
    const objRef = useRef<THREE.Object3D | null>(null);
    // Standalone callers can omit the body. Its parent registers after child effects.
    const [mounted, setMounted] = useState(false);
    useEffect(() => {
        if (parentBody === undefined) setMounted(true);
    }, [parentBody]);

    const decomposition = c.shape.type === "convexDecomposition" ? c.shape : undefined;
    const [px, py, pz] = position;
    const [qx, qy, qz, qw] = quaternion;

    useEffect(() => {
        const object = objRef.current;
        if (!object || parentBody === null || (parentBody === undefined && !mounted))
            return;
        const body = parentBody ?? enclosingBody(object, rigidBodyStates);
        if (!isLiveRapierBody(world, body)) return;
        const desc = decomposition
            ? rapier.ColliderDesc.convexDecomposition(decomposition.vertices, decomposition.indices)
            : rapier.ColliderDesc.halfspace({ x: 0, y: 1, z: 0 });
        if (!desc) throw new KhrValidationError("Rapier could not decompose the collider mesh");

        desc.setTranslation(px, py, pz);
        desc.setRotation({ x: qx, y: qy, z: qz, w: qw });
        if (sensor) {
            desc.setSensor(true);
            desc.setDensity(0);
            desc.setActiveCollisionTypes(KHR_TRIGGER_COLLISION_TYPES);
            if (onIntersectionEnter || onIntersectionExit)
                desc.setActiveEvents(rapier.ActiveEvents.COLLISION_EVENTS);
        }
        else if (density !== undefined) desc.setDensity(density);
        if (c.friction !== undefined)
            desc.setFriction(c.friction);
        if (c.restitution !== undefined)
            desc.setRestitution(c.restitution);
        if (c.frictionCombine !== undefined)
            desc.setFrictionCombineRule(COMBINE_RULES[c.frictionCombine]);
        if (c.restitutionCombine !== undefined)
            desc.setRestitutionCombineRule(COMBINE_RULES[c.restitutionCombine]);
        if (collisionGroups !== undefined)
            desc.setCollisionGroups(collisionGroups);
        if (solverGroups !== undefined)
            desc.setSolverGroups(solverGroups);

        const collider = world.createCollider(desc, body);
        colliderStates.set(collider.handle, {
            collider,
            worldParent: rigidBodyStates.get(body.handle)?.object,
            object,
        });
        if (sensor && (onIntersectionEnter || onIntersectionExit))
            colliderEvents.set(collider.handle, { onIntersectionEnter, onIntersectionExit });
        const refCleanup = assignRef(colliderRef, collider);
        return () => {
            colliderEvents.delete(collider.handle);
            if (refCleanup)
                refCleanup();
            else
                assignRef(colliderRef, null);
            colliderStates.delete(collider.handle);
            if (world.getCollider(collider.handle) === collider)
                world.removeCollider(collider, true);
        };
    }, [
        rapier,
        world,
        colliderStates,
        colliderEvents,
        rigidBodyStates,
        mounted,
        parentBody,
        px,
        py,
        pz,
        qx,
        qy,
        qz,
        qw,
        density,
        decomposition,
        c.friction,
        c.restitution,
        c.frictionCombine,
        c.restitutionCombine,
        collisionGroups,
        solverGroups,
        sensor,
        onIntersectionEnter,
        onIntersectionExit,
        colliderRef,
    ]);

    return <object3D ref={objRef} position={position} quaternion={quaternion} />;
}

export function KhrCollider({
    parentBody,
    c,
    position,
    quaternion,
    density,
    collisionGroups,
    solverGroups,
    sensor,
    onIntersectionEnter,
    onIntersectionExit,
    ref,
}: KhrColliderProps): React.JSX.Element {
    const effPos = position ?? c.localPosition;
    const effQuat = quaternion ?? c.localQuaternion;
    const effCollisionGroups = collisionGroups ?? c.collisionGroups;
    const { shape } = c;
    const infinite = shape.type === "plane" && shape.sizeX === 0 && shape.sizeZ === 0;
    const local = useRef<RapierCollider | null>(null);
    const capture = React.useCallback((collider: RapierCollider | null) => {
        local.current = collider;
        return assignRef(ref, collider);
    }, [ref]);
    // React Three Rapier 2.2 doesn't watch density-only prop changes.
    const requestedDensity = sensor ? 0 : density ?? c.density;
    const previousDensity = useRef(requestedDensity);
    useEffect(() => {
        const collider = local.current;
        const previous = previousDensity.current;
        previousDensity.current = requestedDensity;
        if (infinite || !collider || !collider.isValid()) return;
        if (requestedDensity === undefined && previous === undefined) return;
        const next = requestedDensity ?? 1;
        if (collider.density() !== Math.fround(next)) {
            collider.setDensity(next);
            // Rapier 0.19.2 leaves the parent mass stale after a density-only edit.
            collider.parent()?.recomputeMassPropertiesFromColliders();
        }
    }, [requestedDensity, infinite]);

    if (requestedDensity !== undefined && !(Number.isFinite(Math.fround(requestedDensity)) && requestedDensity >= 0))
        throw new KhrValidationError("Collider density must be finite and nonnegative");

    const common: CommonColliderProps = {
        ref: capture,
        position: effPos,
        quaternion: effQuat,
        ...(requestedDensity === undefined ? {} : { density: requestedDensity }),
        ...(c.friction === undefined ? {} : { friction: c.friction }),
        ...(c.restitution === undefined ? {} : { restitution: c.restitution }),
        ...(c.frictionCombine === undefined ? {} : { frictionCombineRule: COMBINE_RULES[c.frictionCombine] }),
        ...(c.restitutionCombine === undefined ? {} : { restitutionCombineRule: COMBINE_RULES[c.restitutionCombine] }),
        ...(effCollisionGroups === undefined ? {} : { collisionGroups: effCollisionGroups }),
        ...(solverGroups === undefined ? {} : { solverGroups }),
        ...(sensor
            ? {
                sensor: true,
                activeCollisionTypes: KHR_TRIGGER_COLLISION_TYPES,
                ...(onIntersectionEnter ? { onIntersectionEnter } : {}),
                ...(onIntersectionExit ? { onIntersectionExit } : {}),
            }
            : {}),
    };

    const border = "borderRadius" in shape ? shape.borderRadius ?? 0 : 0;
    if (!Number.isFinite(border) || border < 0) throw new KhrValidationError("Invalid border radius");
    if (shape.type === "box") {
        const [hx, hy, hz] = shape.size.map(size => size * 0.5);
        if (border && border >= Math.min(hx, hy, hz)) throw new KhrValidationError("Box border exceeds half-extent");
        return border
            ? <RoundCuboidCollider args={[hx - border, hy - border, hz - border, border]} {...common} />
            : <CuboidCollider args={[hx, hy, hz]} {...common} />;
    }
    if (shape.type === "sphere")
        return <BallCollider args={[shape.radius]} {...common} />;
    if (shape.type === "cylinder") {
        const half = shape.height * 0.5;
        const {radiusBottom, radiusTop} = shape;
        if (border) {
            const radius = Math.max(radiusBottom, radiusTop);
            if (border >= Math.min(half, radius)) throw new KhrValidationError("Cylinder border exceeds radius or half-height");
            if (radiusTop === 0 || radiusBottom === 0) {
                const rotation = radiusBottom === 0
                    ? new THREE.Quaternion(...effQuat).multiply(new THREE.Quaternion(1, 0, 0, 0)).toArray()
                    : effQuat;
                return <RoundConeCollider args={[half - border, radius - border, border]} {...common} quaternion={rotation} />;
            }
            if (radiusTop !== radiusBottom) throw new KhrValidationError("Unsupported rounded tapered cylinder");
            return <RoundCylinderCollider args={[half - border, radius - border, border]} {...common} />;
        }
        if (radiusTop === 0) return <ConeCollider args={[half, radiusBottom]} {...common} />;
        if (radiusTop !== radiusBottom) return <TaperedCylinderCollider args={[half, radiusBottom, radiusTop]} {...common} />;
        return <CylinderCollider args={[half, radiusTop]} {...common} />;
    }
    if (shape.type === "capsule") {
        const half = shape.height * 0.5;
        return shape.radiusTop === shape.radiusBottom
            ? <CapsuleCollider args={[half, shape.radiusTop]} {...common} />
            : <TaperedCapsuleCollider args={[half, shape.radiusBottom, shape.radiusTop]} {...common} />;
    }
    if (shape.type === "plane" || shape.type === "convexDecomposition") {
        if (shape.type === "convexDecomposition" || (shape.sizeX === 0 && shape.sizeZ === 0)) {
            if (shape.type === "plane" && shape.doubleSided) {
                throw new KhrValidationError(
                    "Infinite plane collider with doubleSided=true is unsupported; Rapier HalfSpace is single-sided (+Y)",
                );
            }
            return (
                <DescriptorCollider
                    parentBody={parentBody}
                    c={c}
                    position={effPos}
                    quaternion={effQuat}
                    density={requestedDensity}
                    collisionGroups={effCollisionGroups}
                    solverGroups={solverGroups}
                    sensor={sensor}
                    onIntersectionEnter={onIntersectionEnter}
                    onIntersectionExit={onIntersectionExit}
                    colliderRef={ref}
                />
            );
        }
        if (!(shape.sizeX > 0 && shape.sizeZ > 0)) {
            throw new KhrValidationError(
                `Invalid plane dimensions (${shape.sizeX}, ${shape.sizeZ}): expected both > 0 (finite) or both === 0 (infinite)`,
            );
        }
        if (shape.doubleSided)
            return <DoubleSidedFinitePlaneCollider sizeX={shape.sizeX} sizeZ={shape.sizeZ} common={common} />;
        const offset = new THREE.Vector3(0, -FINITE_PLANE_HALF_THICKNESS, 0).applyQuaternion(
            new THREE.Quaternion(effQuat[0], effQuat[1], effQuat[2], effQuat[3]).normalize(),
        );
        const topAlignedPos: [number, number, number] = [
            effPos[0] + offset.x,
            effPos[1] + offset.y,
            effPos[2] + offset.z,
        ];
        return (
            <CuboidCollider
                args={[shape.sizeX * 0.5, FINITE_PLANE_HALF_THICKNESS, shape.sizeZ * 0.5]}
                {...common}
                position={topAlignedPos}
            />
        );
    }
    if (shape.type === "convexHull")
        return border
            ? <RoundConvexHullCollider args={[shape.vertices, border]} {...common} />
            : <ConvexHullCollider args={[shape.vertices]} {...common} />;
    if (shape.type === "convexMesh")
        return border
            ? <RoundConvexMeshCollider args={[shape.vertices, shape.indices, border]} {...common} />
            : <ConvexMeshCollider args={[shape.vertices, shape.indices]} {...common} />;
    if (border) {
        if (shape.indices.length !== 3) throw new KhrValidationError("Only a single triangle can have a trimesh border");
        const point = (i: number) => new THREE.Vector3().fromArray(shape.vertices, shape.indices[i] * 3);
        return <RoundTriangleCollider args={[point(0), point(1), point(2), border]} {...common} />;
    }
    return <TrimeshCollider args={[shape.vertices, shape.indices, KHR_TRIMESH_FLAGS] as unknown as [Float32Array, Uint32Array]} {...common} />;
}

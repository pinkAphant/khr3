import { useCallback, useEffect, useMemo, useRef, useState, type RefObject } from "react";
import { useLoader } from "@react-three/fiber";
import {
  BallCollider,
  CapsuleCollider,
  CoefficientCombineRule as Rule,
  ConeCollider,
  ConvexHullCollider,
  CuboidCollider,
  CylinderCollider,
  RigidBody,
  RoundConeCollider,
  TrimeshCollider,
  interactionGroups,
  useImpulseJoint,
  useRapier,
  type RapierRigidBody,
} from "@react-three/rapier";
import type RAPIER from "@dimforge/rapier3d-compat";
import { Object3D, Quaternion, Skeleton, SkinnedMesh, Vector3 } from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  decomposeTaperedCapsule,
  extractColliderBuffers,
  nearEqualScale,
  readScene,
  roundHull,
  roundHullMassProperties,
} from "@khr3/core";
import type {
  KhrBodyMassOptions,
  KhrColliderProps,
  KhrCollisionFilter,
  KhrGlbHandlers,
  KhrGlbProps,
  KhrJointProps,
  KhrMotion,
  KhrParsedAsset,
  KhrSceneProps,
} from "./types.js";

const rules = { average: Rule.Average, minimum: Rule.Min, maximum: Rule.Max, multiply: Rule.Multiply };
const systems = new WeakMap<RAPIER.World, Map<string, number>>();
const allGroups = Array.from({ length: 16 }, (_, i) => i);
const DEFAULT_UNNAMED_GROUP = 0;
const MAX_NAMED_SYSTEMS = allGroups.length - 1;
const defaultCollisionGroups = interactionGroups([DEFAULT_UNNAMED_GROUP], allGroups);
const TRIMESH_FIX_INTERNAL_EDGES = 144;
const ZERO_VEC = { x: 0, y: 0, z: 0 } as const;
const IDENTITY_QUAT = { x: 0, y: 0, z: 0, w: 1 } as const;
const UNIT_SCALE = new Vector3(1, 1, 1);

interface UnitDensityMassProps {
  readonly mass: number;
  readonly centerOfMass: { readonly x: number; readonly y: number; readonly z: number };
  readonly principalAngularInertia: { readonly x: number; readonly y: number; readonly z: number };
  readonly angularInertiaLocalFrame: { readonly x: number; readonly y: number; readonly z: number; readonly w: number };
}

const naturalDensityByCollider = new WeakMap<RAPIER.Collider, number>();
const customMassPropsByCollider = new WeakMap<RAPIER.Collider, UnitDensityMassProps>();
const zeroDensityColliders = new WeakSet<RAPIER.Collider>();

function scaleMassProperties(mp: UnitDensityMassProps, density: number) {
  return {
    mass: mp.mass * density,
    centerOfMass: mp.centerOfMass,
    principalAngularInertia: {
      x: mp.principalAngularInertia.x * density,
      y: mp.principalAngularInertia.y * density,
      z: mp.principalAngularInertia.z * density,
    },
    angularInertiaLocalFrame: mp.angularInertiaLocalFrame,
  };
}

/** Verifies that `body` is currently live inside `world` (guards stale handles across remounts). */
export function isLiveRapierBody(
  world: { getRigidBody(handle: number): unknown },
  body: RapierRigidBody | null | undefined,
): body is RapierRigidBody {
  return Boolean(body && world.getRigidBody(body.handle) === body);
}

export function resolveCollisionGroups(world: RAPIER.World, filter: KhrCollisionFilter) {
  const ids = systems.get(world) ?? new Map<string, number>();
  const names = new Set([
    ...ids.keys(),
    ...(filter.collisionSystems ?? []),
    ...(filter.collideWithSystems ?? []),
    ...(filter.notCollideWithSystems ?? []),
  ]);
  if (names.size > MAX_NAMED_SYSTEMS) return null;
  systems.set(world, ids);
  function bit(name: string) {
    if (!ids.has(name)) ids.set(name, ids.size + 1);
    return ids.get(name)!;
  }
  const sysBits = (filter.collisionSystems ?? []).map(bit);
  const members = sysBits.length > 0 ? sysBits : [DEFAULT_UNNAMED_GROUP];
  if (filter.notCollideWithSystems) {
    const excluded = filter.notCollideWithSystems.map(bit);
    return interactionGroups(members, allGroups.filter((i) => !excluded.includes(i)));
  }
  return interactionGroups(members, filter.collideWithSystems?.map(bit));
}

/** Applies authored node-local `linearVelocity` and `angularVelocity` in Rapier's world frame once at spawn. */
export function applyKhrBodyVelocities(body: RapierRigidBody, motion: KhrMotion | undefined): void {
  if (!motion) return;
  if (motion.linearVelocity) {
    body.setLinvel(new Vector3(...motion.linearVelocity).applyQuaternion(body.rotation()), true);
  }
  if (motion.angularVelocity) {
    body.setAngvel(new Vector3(...motion.angularVelocity).applyQuaternion(body.rotation()), true);
  }
}

function restoreColliderMass(col: RAPIER.Collider, densityOverride?: number): void {
  if (col.isSensor()) return;
  if (zeroDensityColliders.has(col)) {
    col.setDensity(0);
    return;
  }
  const custom = customMassPropsByCollider.get(col);
  if (custom) {
    const d = densityOverride ?? 1;
    const scaled = scaleMassProperties(custom, d);
    col.setMassProperties(
      scaled.mass,
      scaled.centerOfMass,
      scaled.principalAngularInertia,
      scaled.angularInertiaLocalFrame,
    );
    return;
  }
  const cached = naturalDensityByCollider.get(col);
  const raw = cached ?? col.density();
  const base = raw !== undefined && raw > 0 ? raw : 1;
  if (cached === undefined) {
    naturalDensityByCollider.set(col, base);
  }
  col.setDensity(densityOverride ?? base);
}

/**
 * Idempotently applies `KHR_physics_rigid_bodies` mass, center of mass, principal inertia, and
 * inertia orientation (or an explicit `density` override) onto a live Rapier `RigidBody` without
 * stacking collider densities or resetting live body velocities.
 */
export function applyKhrBodyMass(
  body: RapierRigidBody,
  motion: KhrMotion | undefined,
  options?: KhrBodyMassOptions,
): void {
  if (motion?.isKinematic) return;
  if (motion?.mass === 0) {
    body.lockTranslations(true, true);
  }
  const count = body.numColliders();
  body.setAdditionalMassProperties(0, ZERO_VEC, ZERO_VEC, IDENTITY_QUAT, false);
  if (options?.density !== undefined) {
    for (let i = 0; i < count; i++) {
      restoreColliderMass(body.collider(i), options.density);
    }
    body.recomputeMassPropertiesFromColliders();
    return;
  }
  for (let i = 0; i < count; i++) {
    restoreColliderMass(body.collider(i));
  }
  body.recomputeMassPropertiesFromColliders();
  if (!motion || (motion.mass === undefined && !motion.centerOfMass && !motion.inertiaDiagonal && !motion.inertiaOrientation)) {
    return;
  }
  const scale = options?.scale ?? UNIT_SCALE;
  const basis = options?.nodeToBody
    ? options.nodeToBody instanceof Quaternion
      ? options.nodeToBody.clone().normalize()
      : new Quaternion(
          options.nodeToBody[0],
          options.nodeToBody[1],
          options.nodeToBody[2],
          options.nodeToBody[3],
        ).normalize()
    : null;
  const original = body.mass();
  const mass = motion.mass ?? original;
  if (!(mass >= 0)) return;
  if (mass === 0 && motion.mass === undefined && !motion.inertiaDiagonal) return;
  const ratio = motion.mass !== undefined && motion.mass > 0 && original > 0 ? motion.mass / original : 1;
  const prevCom = body.localCom();
  const center = motion.centerOfMass ? new Vector3(...motion.centerOfMass).multiply(scale) : new Vector3(prevCom.x, prevCom.y, prevCom.z);
  if (motion.centerOfMass && basis) center.applyQuaternion(basis);
  const baseFrame = body.principalInertiaLocalFrame();
  let frame = new Quaternion(baseFrame.x, baseFrame.y, baseFrame.z, baseFrame.w);
  if (motion.inertiaOrientation) {
    const q = new Quaternion(...motion.inertiaOrientation);
    if (q.lengthSq() > 1e-12) {
      frame = basis ? basis.clone().multiply(q.normalize()).normalize() : q.normalize();
    }
  } else if (motion.inertiaDiagonal && basis) {
    frame.copy(basis);
  }
  let inertia: Vector3;
  if (motion.inertiaDiagonal) {
    const avgScaleSq = (scale.x * scale.x + scale.y * scale.y + scale.z * scale.z) / 3;
    const s2 = Number.isFinite(avgScaleSq) && avgScaleSq > 0 ? avgScaleSq : 1;
    inertia = new Vector3(
      motion.inertiaDiagonal[0] * s2,
      motion.inertiaDiagonal[1] * s2,
      motion.inertiaDiagonal[2] * s2,
    );
  } else {
    const prevI = body.principalInertia();
    inertia = new Vector3(prevI.x * ratio, prevI.y * ratio, prevI.z * ratio);
  }
  let nextLinvel: { x: number; y: number; z: number } | null = null;
  if (
    body.isMoving() &&
    (Math.abs(center.x - prevCom.x) > 1e-9 || Math.abs(center.y - prevCom.y) > 1e-9 || Math.abs(center.z - prevCom.z) > 1e-9)
  ) {
    const bt = body.translation();
    const br = body.rotation();
    const worldNewCom = center
      .clone()
      .applyQuaternion(new Quaternion(br.x, br.y, br.z, br.w))
      .add(new Vector3(bt.x, bt.y, bt.z));
    nextLinvel = body.velocityAtPoint(worldNewCom);
  }
  for (let i = 0; i < count; i++) body.collider(i).setDensity(0);
  body.setAdditionalMassProperties(mass, center, inertia, frame, false);
  body.recomputeMassPropertiesFromColliders();
  if (nextLinvel) body.setLinvel(nextLinvel, false);
}

/** Declarative `@react-three/rapier` joint component bound from a parsed `KHR_physics_rigid_bodies` joint. */
export function KhrJoint({ link, firstRef, secondRef }: KhrJointProps): null {
  const { rapier } = useRapier();
  const { first, second, a, b, contacts, axis, spherical, bounds, drives } = link;
  const descriptor = useMemo(() => {
    const J = rapier.JointData;
    if (axis === undefined) return J.fixed(a.position, a.quaternion, b.position, b.quaternion);
    if (spherical) return J.spherical(a.position, b.position);
    const direction = new Vector3().setComponent(axis % 3, 1).applyQuaternion(a.quaternion);
    return axis < 3 ? J.prismatic(a.position, b.position, direction) : J.revolute(a.position, b.position, direction);
  }, [rapier, axis, spherical, a.position, a.quaternion, b.position, b.quaternion]);
  const ref = useImpulseJoint(
    (firstRef ?? first.ref) as RefObject<RapierRigidBody>,
    (secondRef ?? second.ref) as RefObject<RapierRigidBody>,
    descriptor,
  );
  useEffect(() => {
    const joint = ref.current ?? null;
    link.ref.current = joint;
    if (!joint) return;
    joint.setContactsEnabled(contacts);
    if (joint instanceof rapier.RevoluteImpulseJoint || joint instanceof rapier.PrismaticImpulseJoint) {
      if (bounds) joint.setLimits(...bounds);
      for (const drive of drives) {
        joint.configureMotorModel(
          drive.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased,
        );
        joint.configureMotor(
          drive.positionTarget ?? 0,
          drive.velocityTarget ?? 0,
          drive.stiffness ?? 0,
          drive.damping ?? 0,
        );
      }
    }
    return () => {
      if (link.ref.current === joint) {
        link.ref.current = null;
      }
    };
  }, [link, rapier, ref, bounds, contacts, drives]);
  return null;
}

function findEnclosingBody(
  object: Object3D,
  states: ReturnType<typeof useRapier>["rigidBodyStates"],
): RapierRigidBody | null {
  for (let parent = object.parent; parent; parent = parent.parent) {
    for (const state of states.values()) {
      if (state.object === parent) return state.rigidBody;
    }
  }
  return null;
}

function KhrHalfSpaceCollider({
  name,
  position,
  quaternion,
  sensor,
  collisionGroups,
  friction,
  restitution,
  frictionCombineRule,
  restitutionCombineRule,
  parentBody,
  onCollider,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
}: {
  name: string;
  position: [number, number, number];
  quaternion: [number, number, number, number];
  sensor: boolean;
  collisionGroups?: number;
  friction?: number;
  restitution?: number;
  frictionCombineRule?: Rule;
  restitutionCombineRule?: Rule;
  parentBody?: RefObject<RapierRigidBody | null>;
  onCollider?: (collider: RAPIER.Collider | null) => void;
} & KhrGlbHandlers) {
  const { rapier, world, colliderStates, colliderEvents, rigidBodyStates, rigidBodyEvents } = useRapier();
  const objRef = useRef<Object3D | null>(null);
  const colRef = useRef<RAPIER.Collider | null>(null);
  const [deferred, setDeferred] = useState(false);
  const currentParent = parentBody?.current ?? null;
  const [px, py, pz] = position;
  const [qx, qy, qz, qw] = quaternion;

  useEffect(() => {
    const object = objRef.current;
    if (!object) return;
    const body = currentParent ?? findEnclosingBody(object, rigidBodyStates);
    if (!body) {
      if (!deferred) setDeferred(true);
      return;
    }
    if (!isLiveRapierBody(world, body)) return;
    const desc = new rapier.ColliderDesc(new rapier.HalfSpace(new rapier.Vector3(0, 1, 0)))
      .setTranslation(px, py, pz)
      .setRotation({ x: qx, y: qy, z: qz, w: qw });
    if (sensor) {
      desc.setSensor(true).setDensity(0);
      desc.setActiveCollisionTypes(
        rapier.ActiveCollisionTypes.DEFAULT | rapier.ActiveCollisionTypes.KINEMATIC_FIXED,
      );
    }
    if (collisionGroups !== undefined) desc.setCollisionGroups(collisionGroups);
    if (friction !== undefined) desc.setFriction(friction);
    if (restitution !== undefined) desc.setRestitution(restitution);
    if (frictionCombineRule !== undefined) desc.setFrictionCombineRule(frictionCombineRule);
    if (restitutionCombineRule !== undefined) desc.setRestitutionCombineRule(restitutionCombineRule);

    const collider = world.createCollider(desc, body);
    colRef.current = collider;
    colliderStates.set(collider.handle, {
      collider,
      worldParent: rigidBodyStates.get(body.handle)?.object,
      object,
    });
    onCollider?.(collider);
    return () => {
      colRef.current = null;
      onCollider?.(null);
      colliderEvents.delete(collider.handle);
      colliderStates.delete(collider.handle);
      if (world.getCollider(collider.handle) === collider) {
        world.removeCollider(collider, true);
      }
    };
  }, [
    rapier,
    world,
    colliderStates,
    colliderEvents,
    rigidBodyStates,
    currentParent,
    deferred,
    px,
    py,
    pz,
    qx,
    qy,
    qz,
    qw,
    sensor,
    collisionGroups,
    friction,
    restitution,
    frictionCombineRule,
    restitutionCombineRule,
    onCollider,
  ]);

  useEffect(() => {
    const collider = colRef.current;
    if (!collider || world.getCollider(collider.handle) !== collider) return;
    const parentHandle = collider.parent()?.handle;
    const parentEv = parentHandle !== undefined ? rigidBodyEvents.get(parentHandle) : undefined;
    const hasCollision = Boolean(
      onCollisionEnter ||
        onCollisionExit ||
        onIntersectionEnter ||
        onIntersectionExit ||
        parentEv?.onCollisionEnter ||
        parentEv?.onCollisionExit ||
        parentEv?.onIntersectionEnter ||
        parentEv?.onIntersectionExit,
    );
    const hasForce = Boolean(onContactForce || parentEv?.onContactForce);
    const active =
      (hasCollision ? rapier.ActiveEvents.COLLISION_EVENTS : 0) |
      (hasForce ? rapier.ActiveEvents.CONTACT_FORCE_EVENTS : 0);
    collider.setActiveEvents(active);
    if (onCollisionEnter || onCollisionExit || onIntersectionEnter || onIntersectionExit || onContactForce) {
      colliderEvents.set(collider.handle, {
        onCollisionEnter,
        onCollisionExit,
        onIntersectionEnter,
        onIntersectionExit,
        onContactForce,
      });
    } else {
      colliderEvents.delete(collider.handle);
    }
  }, [
    rapier,
    world,
    colliderEvents,
    rigidBodyEvents,
    deferred,
    onCollisionEnter,
    onCollisionExit,
    onIntersectionEnter,
    onIntersectionExit,
    onContactForce,
  ]);

  return <object3D ref={objRef} name={name} position={position} quaternion={quaternion} />;
}

/** Declarative `@react-three/rapier` collider component built from a parsed `KHR_physics_rigid_bodies` collider or sensor. */
export function KhrCollider({
  item,
  asset,
  density,
  parentBody,
  onCollider,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
}: KhrColliderProps) {
  const { world } = useRapier();
  const primaryRef = useRef<RAPIER.Collider | null>(null);
  const mountedCountRef = useRef(0);
  const onColliderRef = useRef(onCollider);
  onColliderRef.current = onCollider;
  const { data, scale, sensor, position, quaternion } = item;
  const geo = data.geometry;
  const shape = geo?.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  function skip(reason: string) {
    const kind = sensor ? "sensor" : "collider";
    return asset.warn(`Node ${item.index} (${item.name}): skipped ${kind} — ${reason}`);
  }
  const [x, y, z] = scale.toArray().map(Math.abs);
  const circular = nearEqualScale(x, z);
  const uniform = circular && nearEqualScale(x, y);
  const rScale = 0.5 * (x + z);
  const buffers = useMemo(() => extractColliderBuffers(item, asset), [item, asset]);
  const taperedCapsule = useMemo(() => {
    if (shape?.type !== "capsule") return undefined;
    const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = shape.capsule ?? {};
    if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0)) return undefined;
    if (!uniform || radiusTop === radiusBottom) return undefined;
    return decomposeTaperedCapsule(height * y, radiusBottom * rScale, radiusTop * rScale);
  }, [shape, uniform, rScale, y]);
  const hullFallback = useMemo(() => {
    if (!shape || taperedCapsule) return undefined;
    if (shape.type === "sphere") {
      const radius = shape.sphere?.radius ?? 0.5;
      if (radius > 0 && !uniform) {
        const spec = { type: "sphere" as const, radius };
        return { points: roundHull(spec, scale), mp: roundHullMassProperties(spec, x, y, z) };
      }
      return undefined;
    }
    if (shape.type === "capsule" || shape.type === "cylinder") {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0)) return undefined;
      const distorted = !circular || (shape.type === "capsule" && !uniform);
      const tapered = radiusTop !== radiusBottom && !(shape.type === "cylinder" && (radiusTop === 0 || radiusBottom === 0));
      if (distorted || tapered) {
        const spec = { type: shape.type, height, radiusTop, radiusBottom };
        return { points: roundHull(spec, scale), mp: roundHullMassProperties(spec, x, y, z) };
      }
    }
    return undefined;
  }, [shape, scale, taperedCapsule, circular, uniform, x, y, z]);

  const unitCustomMp = useMemo<UnitDensityMassProps | null>(() => {
    if (sensor) return null;
    if (taperedCapsule && taperedCapsule.kind === "tapered") {
      const mp = taperedCapsule.massProps;
      return {
        mass: mp.volume,
        centerOfMass: { x: 0, y: mp.centerY - taperedCapsule.ball.y, z: 0 },
        principalAngularInertia: { x: mp.ixx, y: mp.iyy, z: mp.ixx },
        angularInertiaLocalFrame: IDENTITY_QUAT,
      };
    }
    if (hullFallback) {
      const mp = hullFallback.mp;
      return {
        mass: mp.volume,
        centerOfMass: { x: 0, y: mp.centerY, z: 0 },
        principalAngularInertia: { x: mp.ixx, y: mp.iyy, z: mp.izz },
        angularInertiaLocalFrame: IDENTITY_QUAT,
      };
    }
    return null;
  }, [sensor, taperedCapsule, hullFallback]);

  const bindPrimary = useCallback(
    (col: RAPIER.Collider | null) => {
      primaryRef.current = col;
      if (col) {
        if (unitCustomMp) customMassPropsByCollider.set(col, unitCustomMp);
        else if (!sensor) naturalDensityByCollider.set(col, density ?? 1);
        mountedCountRef.current++;
        onColliderRef.current?.(col);
      }
    },
    [unitCustomMp, sensor, density],
  );

  const bindZeroCone = useCallback((col: RAPIER.Collider | null) => {
    if (col) {
      zeroDensityColliders.add(col);
      mountedCountRef.current++;
      onColliderRef.current?.(col);
    }
  }, []);

  // @react-three/rapier's AnyCollider invokes callback refs manually on creation without calling ref(null) on unmount.
  useEffect(() => {
    return () => {
      primaryRef.current = null;
      const count = mountedCountRef.current;
      mountedCountRef.current = 0;
      for (let i = 0; i < count; i++) {
        onColliderRef.current?.(null);
      }
    };
  }, []);

  // @react-three/rapier 2.2 does not watch density-only prop updates after mount.
  const prevDensity = useRef(density);
  useEffect(() => {
    if (prevDensity.current === density) return;
    prevDensity.current = density;
    const col = primaryRef.current;
    if (sensor || !col || world.getCollider(col.handle) !== col) return;
    if (unitCustomMp) {
      const scaled = scaleMassProperties(unitCustomMp, density ?? 1);
      col.setMassProperties(
        scaled.mass,
        scaled.centerOfMass,
        scaled.principalAngularInertia,
        scaled.angularInertiaLocalFrame,
      );
    } else {
      const next = density ?? 1;
      naturalDensityByCollider.set(col, next);
      col.setDensity(next);
    }
    col.parent()?.recomputeMassPropertiesFromColliders();
  }, [density, sensor, unitCustomMp, world]);

  const hasMeshRef = geo?.node !== undefined || geo?.mesh !== undefined;
  if (!geo || (geo.shape !== undefined) === hasMeshRef)
    return skip("expected either a shape reference or a node/mesh reference");
  if (typeof buffers === "string") return skip(buffers);
  if (hasMeshRef && !buffers) return skip(`missing collider geometry (node=${geo.node ?? "none"}, mesh=${geo.mesh ?? "none"})`);
  const mat = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  if ((data.physicsMaterial !== undefined && !mat) || (data.collisionFilter !== undefined && !filter))
    return skip("missing physics material or filter");
  const collisionGroups = filter ? resolveCollisionGroups(world, filter) : defaultCollisionGroups;
  if (collisionGroups === null) return skip("Rapier collision groups exhausted");

  const posTuple = position.toArray() as [number, number, number];
  const quatTuple = quaternion.toArray() as [number, number, number, number];
  const friction = mat ? (mat.dynamicFriction ?? mat.staticFriction ?? 0.6) : undefined;
  const restitution = mat ? (mat.restitution ?? 0) : undefined;
  const frictionCombineRule = mat?.frictionCombine ? rules[mat.frictionCombine] : undefined;
  const restitutionCombineRule = mat?.restitutionCombine ? rules[mat.restitutionCombine] : undefined;

  const baseProps = {
    ref: bindPrimary,
    position: posTuple,
    quaternion: quatTuple,
    sensor,
    name: item.name,
    ...(sensor
      ? { onIntersectionEnter, onIntersectionExit }
      : { onCollisionEnter, onCollisionExit, onContactForce }),
    ...(collisionGroups !== undefined && { collisionGroups }),
    ...(friction !== undefined && { friction }),
    ...(restitution !== undefined && { restitution }),
    ...(frictionCombineRule !== undefined && { frictionCombineRule }),
    ...(restitutionCombineRule !== undefined && { restitutionCombineRule }),
  };
  const standardProps = {
    ...baseProps,
    ...(sensor ? { density: 0 } : density !== undefined ? { density } : {}),
  };

  if (buffers)
    return hasMeshRef && geo.convexHull ? (
      <ConvexHullCollider {...standardProps} args={[buffers.points]} />
    ) : (
      <TrimeshCollider
        {...standardProps}
        args={[buffers.points, buffers.indices, TRIMESH_FIX_INTERNAL_EDGES] as unknown as [Float32Array, Uint32Array]}
      />
    );
  if (!shape) return skip("missing shape " + geo.shape);
  if (taperedCapsule) {
    const offsetPos = (dy: number): [number, number, number] =>
      position.clone().add(new Vector3(0, dy, 0).applyQuaternion(quaternion)).toArray() as [number, number, number];
    if (taperedCapsule.kind === "ball") {
      return <BallCollider {...standardProps} position={offsetPos(taperedCapsule.y)} args={[taperedCapsule.radius]} />;
    }
    if (taperedCapsule.kind === "capsule") {
      return <CapsuleCollider {...standardProps} args={[taperedCapsule.halfHeight, taperedCapsule.radius]} />;
    }
    const coneQuat = (taperedCapsule.cone.flipX
      ? quaternion.clone().multiply(new Quaternion(1, 0, 0, 0)).toArray()
      : quatTuple) as [number, number, number, number];
    const coneProps = {
      ...baseProps,
      ref: bindZeroCone,
      density: 0,
    };
    return (
      <>
        <BallCollider
          {...baseProps}
          {...(sensor ? { density: 0 } : { massProperties: scaleMassProperties(unitCustomMp!, density ?? 1) })}
          position={offsetPos(taperedCapsule.ball.y)}
          args={[taperedCapsule.ball.radius]}
        />
        {taperedCapsule.cone.borderRadius > 0 ? (
          <RoundConeCollider
            {...coneProps}
            position={offsetPos(taperedCapsule.cone.y)}
            quaternion={coneQuat}
            args={[taperedCapsule.cone.halfHeight, taperedCapsule.cone.baseRadius, taperedCapsule.cone.borderRadius]}
          />
        ) : (
          <ConeCollider
            {...coneProps}
            position={offsetPos(taperedCapsule.cone.y)}
            quaternion={coneQuat}
            args={[taperedCapsule.cone.halfHeight, taperedCapsule.cone.baseRadius]}
          />
        )}
      </>
    );
  }
  if (hullFallback)
    return (
      <ConvexHullCollider
        {...baseProps}
        {...(sensor ? { density: 0 } : { massProperties: scaleMassProperties(unitCustomMp!, density ?? 1) })}
        args={[hullFallback.points]}
      />
    );
  switch (shape.type) {
    case "box": {
      const [w, h, d] = shape.box?.size ?? [1, 1, 1];
      if (!(w > 0 && h > 0 && d > 0)) return skip("invalid box dimensions");
      return <CuboidCollider {...standardProps} args={[(w * x) / 2, (h * y) / 2, (d * z) / 2]} />;
    }
    case "sphere": {
      const radius = shape.sphere?.radius ?? 0.5;
      if (!(radius > 0)) return skip("invalid sphere radius");
      return <BallCollider {...standardProps} args={[radius * rScale]} />;
    }
    case "capsule":
    case "cylinder": {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
        return skip(`Invalid ${shape.type} dimensions at shape ${geo.shape}`);
      const half = (height * y) / 2;
      if (shape.type === "cylinder" && radiusTop === 0)
        return <ConeCollider {...standardProps} args={[half, radiusBottom * rScale]} />;
      if (shape.type === "cylinder" && radiusBottom === 0) {
        const flipped = quaternion.clone().multiply(new Quaternion(1, 0, 0, 0)).toArray() as [number, number, number, number];
        return <ConeCollider {...standardProps} quaternion={flipped} args={[half, radiusTop * rScale]} />;
      }
      return shape.type === "capsule" ? (
        <CapsuleCollider {...standardProps} args={[half, radiusTop * rScale]} />
      ) : (
        <CylinderCollider {...standardProps} args={[half, radiusTop * rScale]} />
      );
    }
    case "plane": {
      const { sizeX = 0, sizeZ = 0, doubleSided = false } = shape.plane ?? {};
      if (sizeX !== 0 || sizeZ !== 0) return skip("invalid plane dimensions");
      if (doubleSided) return skip("double-sided infinite plane is unsupported by Rapier HalfSpace");
      return (
        <KhrHalfSpaceCollider
          name={item.name}
          position={posTuple}
          quaternion={quatTuple}
          sensor={sensor}
          collisionGroups={collisionGroups}
          friction={friction}
          restitution={restitution}
          frictionCombineRule={frictionCombineRule}
          restitutionCombineRule={restitutionCombineRule}
          parentBody={parentBody}
          onCollider={onCollider}
          onIntersectionEnter={onIntersectionEnter}
          onIntersectionExit={onIntersectionExit}
          onCollisionEnter={onCollisionEnter}
          onCollisionExit={onCollisionExit}
          onContactForce={onContactForce}
        />
      );
    }
    default:
      return skip("Unknown implicit shape " + geo.shape);
  }
}

function assetHasInfinitePlane(asset: KhrParsedAsset): boolean {
  const shapes = asset.shapes;
  if (!shapes?.length) return false;
  for (const body of asset.bodies) {
    for (const col of body.colliders) {
      const idx = col.data.geometry?.shape;
      if (idx === undefined) continue;
      const s = shapes[idx];
      if (s?.type === "plane" && (s.plane?.sizeX ?? 0) === 0 && (s.plane?.sizeZ ?? 0) === 0 && !s.plane?.doubleSided) {
        return true;
      }
    }
  }
  return false;
}

/** Declarative R3F + Rapier mount for a pre-parsed `KhrParsedAsset` (no URL / `GLTFLoader` step). */
export function KhrScene({
  asset,
  density,
  ref,
  onAsset,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
  ...props
}: KhrSceneProps) {
  const { world } = useRapier();
  const hasInfinitePlane = useMemo(() => assetHasInfinitePlane(asset), [asset]);
  const [halfSpaceReadyFor, setHalfSpaceReadyFor] = useState<KhrParsedAsset | null>(null);
  const collidersReady = !hasInfinitePlane || halfSpaceReadyFor === asset;

  useEffect(() => {
    if (hasInfinitePlane && halfSpaceReadyFor !== asset) {
      setHalfSpaceReadyFor(asset);
    }
  }, [asset, hasInfinitePlane, halfSpaceReadyFor]);

  useEffect(() => {
    for (const { ref: bodyRef, motion } of asset.bodies) {
      if (!motion || !isLiveRapierBody(world, bodyRef.current)) continue;
      applyKhrBodyVelocities(bodyRef.current, motion);
    }
    return () => {
      const skeletons = new Set<Skeleton>();
      for (const root of [asset.scene, ...asset.bodies.map((b) => b.object)]) {
        root.traverse((obj) => {
          const sk = obj as SkinnedMesh;
          if (sk.isSkinnedMesh && sk.skeleton) skeletons.add(sk.skeleton);
        });
      }
      skeletons.forEach((s) => s.dispose());
    };
  }, [asset, world]);

  useEffect(() => {
    if (!collidersReady) return;
    for (const { ref: bodyRef, motion, scale } of asset.bodies) {
      if (!motion || !isLiveRapierBody(world, bodyRef.current)) continue;
      applyKhrBodyMass(bodyRef.current, motion, { scale, density });
    }
  }, [asset, density, world, collidersReady]);

  useEffect(() => {
    if (!collidersReady) return;
    onAsset?.(asset);
  }, [asset, onAsset, collidersReady]);

  return (
    <group {...props} ref={ref} dispose={null}>
      <primitive object={asset.scene} />
      {asset.bodies.map(({ object, motion, position, rotation, colliders, ref: bodyRef }) => (
        <RigidBody
          key={object.uuid}
          ref={bodyRef as RefObject<RapierRigidBody>}
          name={object.name}
          colliders={false}
          type={
            !motion
              ? "fixed"
              : motion.isKinematic
                ? motion.linearVelocity || motion.angularVelocity
                  ? "kinematicVelocity"
                  : "kinematicPosition"
                : "dynamic"
          }
          position={position.toArray()}
          quaternion={rotation.toArray()}
          gravityScale={motion?.gravityFactor ?? 1}
        >
          {motion && <primitive object={object} />}
          {colliders.map((item, i) => (
            <KhrCollider
              key={`${item.index}:${item.sensor ? "s" : "c"}:${i}`}
              item={item}
              asset={asset}
              density={density}
              parentBody={bodyRef}
              onIntersectionEnter={onIntersectionEnter}
              onIntersectionExit={onIntersectionExit}
              onCollisionEnter={onCollisionEnter}
              onCollisionExit={onCollisionExit}
              onContactForce={onContactForce}
            />
          ))}
        </RigidBody>
      ))}
      {asset.joints.map((link) => (
        <KhrJoint key={asset.scene.uuid + link.index} link={link} />
      ))}
    </group>
  );
}

/** Loads a `.glb` / `.gltf` URL via R3F `useLoader(GLTFLoader)` and mounts it as a `<KhrScene />`. */
export function KhrGlb({ src, extendLoader, ...props }: KhrGlbProps) {
  const gltf = useLoader(GLTFLoader, src, extendLoader);
  const asset = useMemo(() => readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf, src), [gltf, src]);
  return <KhrScene {...props} asset={asset} />;
}

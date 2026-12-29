import { useCallback, useEffect, useMemo, useRef, type RefObject } from "react";
import { useLoader } from "@react-three/fiber";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { DRACOLoader } from "three/examples/jsm/loaders/DRACOLoader.js";
import { MeshoptDecoder } from "three/addons/libs/meshopt_decoder.module.js";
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
  useRapier,
  type RapierRigidBody,
} from "@pinkaphant/react-three-rapier";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { Object3D, Quaternion, Skeleton, SkinnedMesh, Vector3 } from "three";
import { clone } from "three/examples/jsm/utils/SkeletonUtils.js";
import {
  extractColliderBuffers,
  readScene,
  type KhrImplicitShape,
} from "@khr3/core";
import type {
  KhrColliderProps,
  KhrCollisionFilter,
  KhrGlbProps,
  KhrJointProps,
  KhrMotion,
  KhrParsedAsset,
  KhrParsedBody,
  KhrParsedJoint,
  KhrSceneProps,
} from "./types.js";

const rules = { average: Rule.Average, minimum: Rule.Min, maximum: Rule.Max, multiply: Rule.Multiply };
const allGroups = Array.from({ length: 16 }, (_, i) => i);
const DEFAULT_UNNAMED_GROUP = 0;
const MAX_NAMED_SYSTEMS = allGroups.length - 1;
const defaultCollisionGroups = interactionGroups([DEFAULT_UNNAMED_GROUP], allGroups);
const TRIMESH_FIX_INTERNAL_EDGES = 144;
const SCALE_UNIFORM_TOL = 1e-6;
const IDENTITY_QUAT = { x: 0, y: 0, z: 0, w: 1 } as const;
const ZERO_VEC = { x: 0, y: 0, z: 0 } as const;
const _vec = new Vector3();

function nearEqualScale(a: number, b: number): boolean {
  return Math.abs(a - b) <= SCALE_UNIFORM_TOL * Math.max(a, b);
}

type TaperedCapsuleParts =
  | { kind: "ball"; radius: number; y: number }
  | { kind: "capsule"; halfHeight: number; radius: number }
  | {
      kind: "tapered";
      ball: { radius: number; y: number };
      cone: { halfHeight: number; baseRadius: number; borderRadius: number; y: number; flipX: boolean };
    };

function decomposeTaperedCapsule(height: number, radiusBottom: number, radiusTop: number): TaperedCapsuleParts {
  const halfH = height * 0.5;
  const dr = radiusBottom - radiusTop;
  if (Math.abs(dr) <= 1e-6 * Math.max(radiusBottom, radiusTop)) {
    return { kind: "capsule", halfHeight: halfH, radius: (radiusBottom + radiusTop) * 0.5 };
  }
  if (height <= Math.abs(dr)) {
    return radiusBottom >= radiusTop
      ? { kind: "ball", radius: radiusBottom, y: -halfH }
      : { kind: "ball", radius: radiusTop, y: halfH };
  }
  const bottomBigger = radiusBottom > radiusTop;
  const rBig = bottomBigger ? radiusBottom : radiusTop;
  const rSmall = bottomBigger ? radiusTop : radiusBottom;
  const dR = rBig - rSmall;
  const cosT = Math.sqrt(Math.max(0, (height - dR) * (height + dR))) / height;
  const halfHCore = ((height - dR) * (height + dR)) / (2 * height);
  const rCore = dR * cosT;
  return {
    kind: "tapered",
    ball: { radius: rBig, y: bottomBigger ? -halfH : halfH },
    cone: {
      halfHeight: halfHCore,
      baseRadius: rCore,
      borderRadius: rSmall,
      y: bottomBigger ? halfH - halfHCore : -halfH + halfHCore,
      flipX: !bottomBigger,
    },
  };
}

function roundHull(
  shape: Extract<KhrImplicitShape, { type: "sphere" | "capsule" | "cylinder" }>,
  scale: Vector3,
): Float32Array {
  const points: number[] = [];
  function ring(radius: number, y: number) {
    for (let i = 0; i < 32; i++) {
      const angle = (i * Math.PI) / 16;
      points.push(scale.x * radius * Math.cos(angle), scale.y * y, scale.z * radius * Math.sin(angle));
    }
  }
  function sphere(radius: number, center: number) {
    for (let i = -8; i <= 8; i++) {
      const a = (i * Math.PI) / 16;
      ring(radius * Math.cos(a), center + radius * Math.sin(a));
    }
  }
  if (shape.type === "sphere") sphere(shape.radius, 0);
  else {
    const end = shape.type === "cylinder" ? ring : sphere;
    end(shape.radiusTop, shape.height / 2);
    end(shape.radiusBottom, -shape.height / 2);
  }
  return new Float32Array(points);
}
const _center = new Vector3();
const _inertia = new Vector3();
const _quat = new Quaternion();
const _frame = new Quaternion();

interface WorldCollisionSlots {
  nameToBit: Map<string, number>;
  bitToName: (string | null)[];
  refCount: Map<string, number>;
  pinned: Set<string>;
}

const worldSlots = new WeakMap<RAPIER.World, WorldCollisionSlots>();
const mountedInstances = new WeakMap<KhrParsedAsset, Set<KhrParsedAsset>>();

function getWorldSlots(world: RAPIER.World): WorldCollisionSlots {
  let state = worldSlots.get(world);
  if (!state) {
    state = {
      nameToBit: new Map(),
      bitToName: Array.from({ length: allGroups.length }, () => null),
      refCount: new Map(),
      pinned: new Set(),
    };
    worldSlots.set(world, state);
  }
  return state;
}

function collectFilterNames(filter: KhrCollisionFilter): string[] {
  return [
    ...new Set([
      ...(filter.collisionSystems ?? []),
      ...(filter.collideWithSystems ?? []),
      ...(filter.notCollideWithSystems ?? []),
    ]),
  ];
}

function allocateCollisionGroups(
  world: RAPIER.World,
  filter: KhrCollisionFilter,
  pin: boolean,
): { groups: number; entries: Array<[string, number]> } | null {
  const state = getWorldSlots(world);
  const filterNames = collectFilterNames(filter);
  const missing = filterNames.filter((n) => !state.nameToBit.has(n));
  let freeSlots = MAX_NAMED_SYSTEMS - state.nameToBit.size;
  if (missing.length > freeSlots) {
    for (const [name, bit] of [...state.nameToBit.entries()]) {
      if (!state.pinned.has(name) && (state.refCount.get(name) ?? 0) === 0 && !filterNames.includes(name)) {
        state.nameToBit.delete(name);
        state.bitToName[bit] = null;
        freeSlots++;
        if (freeSlots >= missing.length) break;
      }
    }
  }
  if (missing.length > freeSlots) return null;

  function bit(name: string): number {
    let b = state.nameToBit.get(name);
    if (b === undefined) {
      for (let slot = 1; slot <= MAX_NAMED_SYSTEMS; slot++) {
        if (state.bitToName[slot] === null) {
          b = slot;
          state.nameToBit.set(name, slot);
          state.bitToName[slot] = name;
          break;
        }
      }
    }
    if (pin) state.pinned.add(name);
    return b!;
  }

  const sysBits = (filter.collisionSystems ?? []).map(bit);
  const members = sysBits.length > 0 ? sysBits : [DEFAULT_UNNAMED_GROUP];
  let groups: number;
  if (filter.notCollideWithSystems) {
    const excluded = filter.notCollideWithSystems.map(bit);
    groups = interactionGroups(members, allGroups.filter((i) => !excluded.includes(i)));
  } else {
    groups = interactionGroups(members, filter.collideWithSystems?.map(bit));
  }
  const entries: Array<[string, number]> = filterNames.map((n) => [n, state.nameToBit.get(n)!]);
  return { groups, entries };
}

export function resolveCollisionGroups(world: RAPIER.World, filter: KhrCollisionFilter) {
  return allocateCollisionGroups(world, filter, true)?.groups ?? null;
}

function hasFullMotionOverride(motion: KhrMotion | undefined, fixed: boolean, density: number | undefined): boolean {
  return Boolean(
    !fixed &&
      density === undefined &&
      motion &&
      !motion.isKinematic &&
      motion.mass !== undefined &&
      motion.centerOfMass !== undefined &&
      motion.inertiaDiagonal !== undefined,
  );
}

function applyBodyMotion(
  body: RapierRigidBody,
  motion: KhrMotion,
  scale: Vector3,
  hasDensityOverride: boolean,
  declarativeZeroDensity: boolean,
  applyInitialVelocity: boolean,
): void {
  const wakeUp = applyInitialVelocity && Boolean(motion.linearVelocity || motion.angularVelocity);
  if (wakeUp) {
    const rot = body.rotation();
    _quat.set(rot.x, rot.y, rot.z, rot.w);
    if (motion.linearVelocity) body.setLinvel(_vec.set(...motion.linearVelocity).applyQuaternion(_quat), true);
    if (motion.angularVelocity) body.setAngvel(_vec.set(...motion.angularVelocity).applyQuaternion(_quat), true);
  }
  if (motion.isKinematic) return;

  body.setAdditionalMassProperties(0, ZERO_VEC, ZERO_VEC, IDENTITY_QUAT, false);
  body.recomputeMassPropertiesFromColliders();
  if (hasDensityOverride) return;

  const hasExplicitFrame = Boolean(motion.centerOfMass || motion.inertiaDiagonal || motion.inertiaOrientation);
  if (motion.mass === undefined && !hasExplicitFrame) return;

  // Scalar mass-only specification: scale Rapier's native collider-derived mass & inertia without zeroing colliders.
  if (motion.mass !== undefined && motion.mass > 0 && !hasExplicitFrame) {
    const baseMass = body.mass();
    if (baseMass > 0) {
      body.setAdditionalMass(motion.mass - baseMass, wakeUp);
    } else {
      body.setAdditionalMassProperties(motion.mass, ZERO_VEC, ZERO_VEC, IDENTITY_QUAT, wakeUp);
    }
    body.recomputeMassPropertiesFromColliders();
    return;
  }

  // Explicit KHR_physics_rigid_bodies centerOfMass / inertiaDiagonal / mass=0 conformance pass-through.
  const original = body.mass();
  const mass = motion.mass ?? original;
  if (!(mass >= 0)) return;
  if (mass === 0 && motion.mass === undefined && !motion.inertiaDiagonal) return;
  const ratio = motion.mass !== undefined && motion.mass > 0 && original > 0 ? motion.mass / original : 1;

  if (motion.centerOfMass) {
    _center.set(...motion.centerOfMass).multiply(scale);
  } else {
    const prevCom = body.localCom();
    _center.set(prevCom.x, prevCom.y, prevCom.z);
  }

  const baseFrame = body.principalInertiaLocalFrame();
  _frame.set(baseFrame.x, baseFrame.y, baseFrame.z, baseFrame.w);
  if (motion.inertiaOrientation) {
    _quat.set(...motion.inertiaOrientation);
    if (_quat.lengthSq() > 1e-12) _frame.copy(_quat.normalize());
  } else if (motion.inertiaDiagonal) {
    _frame.set(0, 0, 0, 1);
  }

  if (motion.inertiaDiagonal) {
    const avgScaleSq = (scale.x * scale.x + scale.y * scale.y + scale.z * scale.z) / 3;
    const s2 = Number.isFinite(avgScaleSq) && avgScaleSq > 0 ? avgScaleSq : 1;
    _inertia.set(motion.inertiaDiagonal[0] * s2, motion.inertiaDiagonal[1] * s2, motion.inertiaDiagonal[2] * s2);
  } else {
    const bi = body.principalInertia();
    _inertia.set(bi.x * ratio, bi.y * ratio, bi.z * ratio);
  }

  if (!declarativeZeroDensity) {
    for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
  }
  body.setAdditionalMassProperties(mass, _center, _inertia, _frame, wakeUp);
  body.recomputeMassPropertiesFromColliders();
}

function mapTreePairs(orig: Object3D, cloned: Object3D, out: Map<Object3D, Object3D>): void {
  out.set(orig, cloned);
  for (let i = 0; i < orig.children.length && i < cloned.children.length; i++) {
    mapTreePairs(orig.children[i]!, cloned.children[i]!, out);
  }
}

function cloneParsedAsset(asset: KhrParsedAsset): KhrParsedAsset {
  const clonedScene = clone(asset.scene);
  const animations = [...asset.animations];
  if (animations.length && !clonedScene.animations.length) {
    clonedScene.animations = [...animations];
  }
  const objMap = new Map<Object3D, Object3D>();
  mapTreePairs(asset.scene, clonedScene, objMap);

  const bodyMap = new Map<KhrParsedBody, KhrParsedBody>();
  const bodies: KhrParsedBody[] = asset.bodies.map((b) => {
    let clonedObj = objMap.get(b.object);
    if (!clonedObj) {
      clonedObj = clone(b.object);
      mapTreePairs(b.object, clonedObj, objMap);
    }
    const next: KhrParsedBody = {
      object: clonedObj,
      ref: { current: null },
      motion: b.motion,
      position: b.position,
      rotation: b.rotation,
      scale: b.scale,
      colliders: b.colliders,
    };
    bodyMap.set(b, next);
    return next;
  });

  const nodes = new Map<number, { source: Object3D; node: Object3D; owner: KhrParsedBody }>();
  for (const [idx, entry] of asset.nodes) {
    nodes.set(idx, {
      source: entry.source,
      node: objMap.get(entry.node) ?? entry.node,
      owner: bodyMap.get(entry.owner) ?? entry.owner,
    });
  }

  const joints: KhrParsedJoint[] = asset.joints.map((j) => ({
    ...j,
    ref: { current: null },
    first: bodyMap.get(j.first) ?? j.first,
    second: bodyMap.get(j.second) ?? j.second,
  }));

  return {
    scene: clonedScene,
    animations,
    nodes,
    meshes: asset.meshes,
    bodies,
    joints,
    physics: asset.physics,
    shapes: asset.shapes,
    parser: asset.parser,
    warn: (message: string) => asset.warn(message),
  };
}

const X_AXIS = { x: 1, y: 0, z: 0 } as const;

export function KhrJoint({ link, firstRef, secondRef }: KhrJointProps): null {
  const { world, rapier } = useRapier();
  const b1Ref = firstRef ?? link.first.ref;
  const b2Ref = secondRef ?? link.second.ref;
  const mountedRef = useRef<{
    joint: RAPIER.ImpulseJoint;
    b1: RapierRigidBody;
    b2: RapierRigidBody;
    sig: number;
    linkRef: { current: RAPIER.ImpulseJoint | null };
  } | null>(null);

  useEffect(() => {
    const release = () => {
      const prev = mountedRef.current;
      if (!prev) return;
      mountedRef.current = null;
      if (world.getImpulseJoint(prev.joint.handle)) world.removeImpulseJoint(prev.joint, true);
      if (prev.linkRef.current === prev.joint) prev.linkRef.current = null;
    };
    const b1 = b1Ref.current;
    const b2 = b2Ref.current;
    if (!b1 || !b2 || b1 === b2) {
      release();
      return;
    }
    const { a, b, contacts, lockedAxes, axisBounds, drives } = link;
    let boundedMask = 0;
    for (let ax = 0; ax < 6; ax++) if (axisBounds[ax]) boundedMask |= 1 << ax;
    let drivenMask = 0;
    for (const d of drives) drivenMask |= 1 << (d.axis + (d.type === "angular" ? 3 : 0));
    const sig = lockedAxes | (boundedMask << 6) | (drivenMask << 12);

    let cur = mountedRef.current;
    if (!cur || cur.b1 !== b1 || cur.b2 !== b2 || cur.sig !== sig || !world.getImpulseJoint(cur.joint.handle)) {
      release();
      const joint = world.createImpulseJoint(
        rapier.JointData.generic(a.position, b.position, X_AXIS, lockedAxes),
        b1,
        b2,
        true,
      );
      cur = { joint, b1, b2, sig, linkRef: link.ref };
      mountedRef.current = cur;
    } else if (cur.linkRef !== link.ref) {
      if (cur.linkRef.current === cur.joint) cur.linkRef.current = null;
      cur.linkRef = link.ref;
    }

    const { joint } = cur;
    link.ref.current = joint;
    joint.setLocalFrame1(a.position, a.quaternion);
    joint.setLocalFrame2(b.position, b.quaternion);
    joint.setContactsEnabled(contacts);

    const raw = world.impulseJoints.raw;
    for (let ax = 0; ax < 6; ax++) {
      const lim = axisBounds[ax];
      if (lim) raw.jointSetLimits(joint.handle, ax, lim[0], lim[1]);
    }
    for (const d of drives) {
      const ax = d.axis + (d.type === "angular" ? 3 : 0);
      raw.jointConfigureMotorModel(
        joint.handle,
        ax,
        d.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased,
      );
      raw.jointConfigureMotor(
        joint.handle,
        ax,
        d.positionTarget ?? 0,
        d.velocityTarget ?? 0,
        d.stiffness ?? 0,
        d.damping ?? 0,
      );
      raw.jointSetMotorMaxForce(
        joint.handle,
        ax,
        d.maxForce !== undefined && Number.isFinite(d.maxForce) ? d.maxForce : Number.MAX_VALUE,
      );
    }
  });

  useEffect(
    () => () => {
      const prev = mountedRef.current;
      if (!prev) return;
      mountedRef.current = null;
      if (world.getImpulseJoint(prev.joint.handle)) world.removeImpulseJoint(prev.joint, true);
      if (prev.linkRef.current === prev.joint) prev.linkRef.current = null;
    },
    [world],
  );

  return null;
}

export function KhrCollider({
  item,
  asset,
  density,
  onCollider,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
}: KhrColliderProps) {
  const { world, rapier } = useRapier();
  const primaryRef = useRef<RAPIER.Collider | null>(null);
  const mountedCountRef = useRef(0);
  const onColliderRef = useRef(onCollider);
  onColliderRef.current = onCollider;
  const bindRef = useCallback((col: RAPIER.Collider | null) => {
    if (col) {
      primaryRef.current = col;
      mountedCountRef.current++;
      onColliderRef.current?.(col);
    }
  }, []);
  useEffect(() => {
    primaryRef.current?.parent()?.recomputeMassPropertiesFromColliders();
  }, [item, asset, density]);
  useEffect(() => {
    return () => {
      primaryRef.current = null;
      const count = mountedCountRef.current;
      mountedCountRef.current = 0;
      for (let i = 0; i < count; i++) onColliderRef.current?.(null);
    };
  }, []);

  const { data, scale, sensor, position, quaternion } = item;
  const geo = data.geometry;
  const shape = geo?.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  const resolvedFilter = useMemo(
    () => (filter ? allocateCollisionGroups(world, filter, false) : undefined),
    [world, filter],
  );
  useEffect(() => {
    if (!resolvedFilter || resolvedFilter.entries.length === 0) return;
    const state = getWorldSlots(world);
    for (const [name, bit] of resolvedFilter.entries) {
      if (!state.nameToBit.has(name) && state.bitToName[bit] === null) {
        state.nameToBit.set(name, bit);
        state.bitToName[bit] = name;
      }
      state.refCount.set(name, (state.refCount.get(name) ?? 0) + 1);
    }
    return () => {
      for (const [name] of resolvedFilter.entries) {
        const next = (state.refCount.get(name) ?? 1) - 1;
        if (next <= 0) {
          state.refCount.delete(name);
          if (!state.pinned.has(name)) {
            const bit = state.nameToBit.get(name);
            if (bit !== undefined) {
              state.nameToBit.delete(name);
              state.bitToName[bit] = null;
            }
          }
        } else {
          state.refCount.set(name, next);
        }
      }
    };
  }, [world, resolvedFilter]);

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
  const hullPoints = useMemo(() => {
    if (!shape || taperedCapsule) return undefined;
    if (shape.type === "sphere") {
      const radius = shape.sphere?.radius ?? 0.5;
      return radius > 0 && !uniform ? roundHull({ type: "sphere", radius }, scale) : undefined;
    }
    if (shape.type === "capsule" || shape.type === "cylinder") {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0)) return undefined;
      const distorted = !circular || (shape.type === "capsule" && !uniform);
      const tapered = radiusTop !== radiusBottom && !(shape.type === "cylinder" && (radiusTop === 0 || radiusBottom === 0));
      if (distorted || tapered) {
        return roundHull({ type: shape.type, height, radiusTop, radiusBottom }, scale);
      }
    }
    return undefined;
  }, [shape, scale, taperedCapsule, circular, uniform]);

  const hasMeshRef = geo?.node !== undefined || geo?.mesh !== undefined;
  if (!geo || (geo.shape !== undefined) === hasMeshRef)
    return skip("expected either a shape reference or a node/mesh reference");
  if (typeof buffers === "string") return skip(buffers);
  if (hasMeshRef && !buffers) return skip(`missing collider geometry (node=${geo.node ?? "none"}, mesh=${geo.mesh ?? "none"})`);
  const mat = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  if ((data.physicsMaterial !== undefined && !mat) || (data.collisionFilter !== undefined && !filter))
    return skip("missing physics material or filter");
  const collisionGroups = filter ? (resolvedFilter?.groups ?? null) : defaultCollisionGroups;
  if (collisionGroups === null) return skip("Rapier collision groups exhausted");

  const sensorCollisionTypes =
    rapier.ActiveCollisionTypes.DEFAULT |
    rapier.ActiveCollisionTypes.KINEMATIC_FIXED |
    rapier.ActiveCollisionTypes.KINEMATIC_KINEMATIC;
  const baseProps = {
    ref: bindRef,
    position: position.toArray(),
    quaternion: quaternion.toArray(),
    sensor,
    name: item.name,
    collisionGroups,
    ...(sensor
      ? { activeCollisionTypes: sensorCollisionTypes, onIntersectionEnter, onIntersectionExit }
      : { onCollisionEnter, onCollisionExit, onContactForce }),
    ...(mat && { friction: mat.dynamicFriction ?? mat.staticFriction ?? 0.6, restitution: mat.restitution ?? 0 }),
    ...(mat?.frictionCombine && { frictionCombineRule: rules[mat.frictionCombine] }),
    ...(mat?.restitutionCombine && { restitutionCombineRule: rules[mat.restitutionCombine] }),
  };
  const props = {
    ...baseProps,
    ...(sensor ? { density: 0 } : density !== undefined ? { density } : {}),
  };

  if (buffers)
    return hasMeshRef && geo.convexHull ? (
      <ConvexHullCollider key={density ?? "khr"} {...props} args={[buffers.points]} />
    ) : (
      <TrimeshCollider
        key={density ?? "khr"}
        {...props}
        args={[buffers.points, buffers.indices, TRIMESH_FIX_INTERNAL_EDGES]}
      />
    );
  if (!shape) return skip("missing shape " + geo.shape);
  if (taperedCapsule) {
    const offsetPos = (dy: number): [number, number, number] =>
      position.clone().add(new Vector3(0, dy, 0).applyQuaternion(quaternion)).toArray() as [number, number, number];
    if (taperedCapsule.kind === "ball") {
      return <BallCollider key={density ?? "khr"} {...props} position={offsetPos(taperedCapsule.y)} args={[taperedCapsule.radius]} />;
    }
    if (taperedCapsule.kind === "capsule") {
      return <CapsuleCollider key={density ?? "khr"} {...props} args={[taperedCapsule.halfHeight, taperedCapsule.radius]} />;
    }
    const coneQuat = (taperedCapsule.cone.flipX
      ? quaternion.clone().multiply(new Quaternion(1, 0, 0, 0)).toArray()
      : quaternion.toArray()) as [number, number, number, number];
    return (
      <>
        <BallCollider
          key={`ball:${density ?? "khr"}`}
          {...props}
          position={offsetPos(taperedCapsule.ball.y)}
          args={[taperedCapsule.ball.radius]}
        />
        {taperedCapsule.cone.borderRadius > 0 ? (
          <RoundConeCollider
            key={`cone:${density ?? "khr"}`}
            {...props}
            position={offsetPos(taperedCapsule.cone.y)}
            quaternion={coneQuat}
            args={[taperedCapsule.cone.halfHeight, taperedCapsule.cone.baseRadius, taperedCapsule.cone.borderRadius]}
          />
        ) : (
          <ConeCollider
            key={`cone:${density ?? "khr"}`}
            {...props}
            position={offsetPos(taperedCapsule.cone.y)}
            quaternion={coneQuat}
            args={[taperedCapsule.cone.halfHeight, taperedCapsule.cone.baseRadius]}
          />
        )}
      </>
    );
  }
  if (hullPoints) return <ConvexHullCollider key={density ?? "khr"} {...props} args={[hullPoints]} />;
  switch (shape.type) {
    case "box": {
      const [w, h, dep] = shape.box?.size ?? [1, 1, 1];
      if (!(w > 0 && h > 0 && dep > 0)) return skip("invalid box dimensions");
      return <CuboidCollider key={density ?? "khr"} {...props} args={[(w * x) / 2, (h * y) / 2, (dep * z) / 2]} />;
    }
    case "sphere": {
      const radius = shape.sphere?.radius ?? 0.5;
      if (!(radius > 0)) return skip("invalid sphere radius");
      return <BallCollider key={density ?? "khr"} {...props} args={[radius * rScale]} />;
    }
    case "capsule":
    case "cylinder": {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
        return skip(`Invalid ${shape.type} dimensions at shape ${geo.shape}`);
      const half = (height * y) / 2;
      if (shape.type === "cylinder" && radiusTop === 0)
        return <ConeCollider key={density ?? "khr"} {...props} args={[half, radiusBottom * rScale]} />;
      if (shape.type === "cylinder" && radiusBottom === 0) {
        const flipped = quaternion.clone().multiply(new Quaternion(1, 0, 0, 0));
        return <ConeCollider key={density ?? "khr"} {...props} quaternion={flipped.toArray()} args={[half, radiusTop * rScale]} />;
      }
      return shape.type === "capsule" ? (
        <CapsuleCollider key={density ?? "khr"} {...props} args={[half, radiusTop * rScale]} />
      ) : (
        <CylinderCollider key={density ?? "khr"} {...props} args={[half, radiusTop * rScale]} />
      );
    }
    default:
      return skip("Unknown implicit shape " + geo.shape);
  }
}

export function KhrScene({
  asset,
  fixed = false,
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
  const instance = useMemo(() => cloneParsedAsset(asset), [asset]);
  const initializedVelocitiesRef = useRef<WeakSet<RapierRigidBody>>(new WeakSet());

  useEffect(() => {
    let set = mountedInstances.get(asset);
    if (!set) {
      set = new Set();
      mountedInstances.set(asset, set);
    }
    set.add(instance);
    return () => {
      set!.delete(instance);
      if (set!.size === 0) mountedInstances.delete(asset);
      for (let i = 0; i < asset.bodies.length; i++) {
        if (asset.bodies[i]!.ref.current === instance.bodies[i]!.ref.current) {
          asset.bodies[i]!.ref.current = null;
        }
      }
      for (let i = 0; i < asset.joints.length; i++) {
        if (asset.joints[i]!.ref.current === instance.joints[i]!.ref.current) {
          asset.joints[i]!.ref.current = null;
        }
      }
    };
  }, [asset, instance]);

  useEffect(() => {
    if (!fixed) {
      const hasDensityOverride = density !== undefined;
      const initialized = initializedVelocitiesRef.current;
      for (const { ref: bodyRef, motion, scale } of instance.bodies) {
        if (!motion || !bodyRef.current) continue;
        const fullOverride = hasFullMotionOverride(motion, fixed, density);
        const applyInitialVelocity = !initialized.has(bodyRef.current);
        if (applyInitialVelocity) initialized.add(bodyRef.current);
        applyBodyMotion(bodyRef.current, motion, scale, hasDensityOverride, fullOverride, applyInitialVelocity);
      }
    }
    if (mountedInstances.get(asset)?.size === 1) {
      for (let i = 0; i < asset.bodies.length; i++) {
        asset.bodies[i]!.ref.current = instance.bodies[i]!.ref.current;
      }
      for (let i = 0; i < asset.joints.length; i++) {
        asset.joints[i]!.ref.current = instance.joints[i]!.ref.current;
      }
    }
  }, [asset, instance, fixed, density]);

  useEffect(() => {
    onAsset?.(instance);
  }, [instance, onAsset]);

  useEffect(() => {
    return () => {
      const skeletons = new Set<Skeleton>();
      for (const root of [instance.scene, ...instance.bodies.map((b) => b.object)]) {
        root.traverse((obj) => {
          const sk = obj as SkinnedMesh;
          if (sk.isSkinnedMesh && sk.skeleton) skeletons.add(sk.skeleton);
        });
      }
      skeletons.forEach((s) => s.dispose());
    };
  }, [instance]);

  return (
    <group {...props} ref={ref} dispose={null}>
      <primitive object={instance.scene} />
      {instance.bodies.map(({ object, motion, position, rotation, colliders, ref: bodyRef }) => {
        const colliderDensity = hasFullMotionOverride(motion, fixed, density) ? 0 : density;
        return (
          <RigidBody
            key={object.uuid}
            ref={bodyRef as RefObject<RapierRigidBody>}
            name={object.name}
            colliders={false}
            type={
              fixed || !motion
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
            lockTranslations={!fixed && Boolean(motion && !motion.isKinematic && motion.mass === 0)}
          >
            {motion && <primitive object={object} />}
            {colliders.map((item, i) => (
              <KhrCollider
                key={`${item.index}:${item.sensor ? "s" : "c"}:${i}`}
                item={item}
                asset={instance}
                density={colliderDensity}
                onIntersectionEnter={onIntersectionEnter}
                onIntersectionExit={onIntersectionExit}
                onCollisionEnter={onCollisionEnter}
                onCollisionExit={onCollisionExit}
                onContactForce={onContactForce}
              />
            ))}
          </RigidBody>
        );
      })}
      {instance.joints.map((link) => (
        <KhrJoint key={instance.scene.uuid + link.index} link={link} warn={instance.warn} />
      ))}
    </group>
  );
}

const DEFAULT_DRACO_DECODER_PATH = "https://www.gstatic.com/draco/versioned/decoders/1.5.5/";
let sharedDracoLoader: DRACOLoader | null = null;

function buildGltfExtensions(
  useDraco: boolean | string = true,
  useMeshopt = true,
  extendLoader?: (loader: GLTFLoader) => void,
) {
  return (loader: GLTFLoader) => {
    extendLoader?.(loader);
    if (useDraco) {
      if (!sharedDracoLoader) sharedDracoLoader = new DRACOLoader();
      sharedDracoLoader.setDecoderPath(
        typeof useDraco === "string" ? useDraco : DEFAULT_DRACO_DECODER_PATH,
      );
      loader.setDRACOLoader(sharedDracoLoader);
    }
    if (useMeshopt) {
      const decoder =
        typeof MeshoptDecoder === "function"
          ? (MeshoptDecoder as unknown as () => typeof MeshoptDecoder)()
          : MeshoptDecoder;
      loader.setMeshoptDecoder(decoder);
    }
  };
}

export function KhrGlb({ src, useDraco, useMeshopt, extendLoader, ...props }: KhrGlbProps) {
  const gltf = useLoader(
    GLTFLoader,
    src,
    buildGltfExtensions(useDraco, useMeshopt, extendLoader),
  );
  const asset = useMemo(
    () => readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf as unknown as Parameters<typeof readScene>[0], src),
    [gltf, src],
  );
  return <KhrScene {...props} asset={asset} />;
}

KhrGlb.preload = (
  path: string | string[],
  useDraco: boolean | string = true,
  useMeshopt = true,
  extendLoader?: (loader: GLTFLoader) => void,
) => useLoader.preload(GLTFLoader, path, buildGltfExtensions(useDraco, useMeshopt, extendLoader));

KhrGlb.clear = (input: string | string[]) => useLoader.clear(GLTFLoader, input);

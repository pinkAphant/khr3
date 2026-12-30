import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, useState, type RefObject } from "react";
import { useLoader, useThree } from "@react-three/fiber";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { DRACOLoader } from "three/addons/loaders/DRACOLoader.js";
import { KTX2Loader } from "three/addons/loaders/KTX2Loader.js";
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
  TaperedCapsuleCollider,
  TaperedCylinderCollider,
  TrimeshCollider,
  interactionGroups,
  useRapier,
  type RapierRigidBody,
} from "@pinkaphant/react-three-rapier";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { Object3D, Quaternion, Skeleton, SkinnedMesh, Vector3 } from "three";
import { clone } from "three/addons/utils/SkeletonUtils.js";
import {
  createKhrLoaderPlugin,
  extractColliderBuffers,
  readScene,
  type KhrImplicitShape,
} from "@khr3/core";
import type {
  KhrColliderProps,
  KhrCollisionFilter,
  KhrGlbLoaderOptions,
  KhrGlbPreloadOptions,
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
  if (!declarativeZeroDensity && !hasDensityOverride) {
    for (let i = 0; i < body.numColliders(); i++) {
      const c = body.collider(i);
      if (!c.isSensor()) c.setDensity(1);
    }
  }
  body.recomputeMassPropertiesFromColliders();
  if (hasDensityOverride) return;

  const hasExplicitFrame = Boolean(motion.centerOfMass || motion.inertiaDiagonal || motion.inertiaOrientation);
  if (motion.mass === undefined && !hasExplicitFrame) return;

  // Scalar mass-only specification: scale collider densities proportionally so mass < baseMass and mass > baseMass
  // both preserve volume-weighted CoM and exact scaled principal inertia.
  if (motion.mass !== undefined && motion.mass > 0 && !hasExplicitFrame) {
    const baseMass = body.mass();
    if (baseMass > 0) {
      const ratio = motion.mass / baseMass;
      for (let i = 0; i < body.numColliders(); i++) {
        const c = body.collider(i);
        if (!c.isSensor()) c.setDensity(ratio);
      }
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

/** Uniform world scale of the group a scene is mounted in. Parsed frames only include scale from inside the asset. */
function mountScale(scene: Object3D | undefined, warn?: (message: string) => unknown): number {
  if (!scene?.parent) return 1;
  const { x, y, z } = scene.parent.getWorldScale(new Vector3());
  if (Math.max(Math.abs(x - y), Math.abs(x - z)) > 1e-4 * Math.abs(x)) {
    warn?.(`Parent group scale (${x}, ${y}, ${z}) is not uniform; joints and mass properties use its average`);
  }
  return (Math.abs(x) + Math.abs(y) + Math.abs(z)) / 3;
}

const X_AXIS = { x: 1, y: 0, z: 0 } as const;

export function KhrJoint({ link, firstRef, secondRef, mountedScene, warn }: KhrJointProps): null {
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
    // Distances grow with the parent group, matching the bodies and colliders. Angles do not.
    const size = mountScale(mountedScene, warn);
    const anchorA = a.position.clone().multiplyScalar(size);
    const anchorB = b.position.clone().multiplyScalar(size);
    let boundedMask = 0;
    for (let ax = 0; ax < 6; ax++) if (axisBounds[ax]) boundedMask |= 1 << ax;
    let drivenMask = 0;
    for (const d of drives) drivenMask |= 1 << (d.axis + (d.type === "angular" ? 3 : 0));
    const sig = lockedAxes | (boundedMask << 6) | (drivenMask << 12);

    let cur = mountedRef.current;
    if (!cur || cur.b1 !== b1 || cur.b2 !== b2 || cur.sig !== sig || !world.getImpulseJoint(cur.joint.handle)) {
      release();
      const joint = world.createImpulseJoint(
        rapier.JointData.generic(anchorA, anchorB, X_AXIS, lockedAxes),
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
    joint.setLocalFrame1(anchorA, a.quaternion);
    joint.setLocalFrame2(anchorB, b.quaternion);
    joint.setContactsEnabled(contacts);

    const raw = world.impulseJoints.raw;
    for (let ax = 0; ax < 6; ax++) {
      const lim = axisBounds[ax];
      const unit = ax < 3 ? size : 1;
      const F32_MAX = 3.4028234663852886e38;
      if (lim) {
        const lo = Number.isFinite(lim[0]) ? lim[0] * unit : -F32_MAX;
        const hi = Number.isFinite(lim[1]) ? lim[1] * unit : F32_MAX;
        raw.jointSetLimits(joint.handle, ax, lo, hi);
      }
    }
    const F32_MAX = 3.4028234663852886e38;
    for (const d of drives) {
      const ax = d.axis + (d.type === "angular" ? 3 : 0);
      const unit = ax < 3 ? size : 1;
      raw.jointConfigureMotorModel(
        joint.handle,
        ax,
        d.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased,
      );
      raw.jointConfigureMotor(
        joint.handle,
        ax,
        (d.positionTarget ?? 0) * unit,
        (d.velocityTarget ?? 0) * unit,
        d.stiffness ?? 0,
        d.damping ?? 0,
      );
      raw.jointSetMotorMaxForce(
        joint.handle,
        ax,
        d.maxForce !== undefined && Number.isFinite(d.maxForce) ? Math.min(d.maxForce, F32_MAX) : F32_MAX,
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
  const [slotEpoch, setSlotEpoch] = useState(0);
  const resolvedFilter = useMemo(
    () => (filter ? allocateCollisionGroups(world, filter, false) : undefined),
    [world, filter, slotEpoch],
  );
  // Slots chosen during render are only claimed here, so a collider rendered later may have evicted them.
  // Claim all or none; on a lost slot, allocate again now that the winners hold references.
  useLayoutEffect(() => {
    if (!resolvedFilter || resolvedFilter.entries.length === 0) return;
    const state = getWorldSlots(world);
    const lostSlot = resolvedFilter.entries.some(([name, bit]) => {
      const holder = state.bitToName[bit];
      return (state.nameToBit.get(name) ?? bit) !== bit || (holder !== null && holder !== name);
    });
    if (lostSlot) {
      setSlotEpoch((n) => n + 1);
      return;
    }
    for (const [name, bit] of resolvedFilter.entries) {
      state.nameToBit.set(name, bit);
      state.bitToName[bit] = name;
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
  const hasZeroScale = !(x > 1e-6 && y > 1e-6 && z > 1e-6);
  const circular = nearEqualScale(x, z);
  const uniform = circular && nearEqualScale(x, y);
  const rScale = 0.5 * (x + z);
  const buffers = useMemo(() => extractColliderBuffers(item, asset), [item, asset]);
  const hullPoints = useMemo(() => {
    if (!shape) return undefined;
    if (shape.type === "sphere") {
      const radius = shape.sphere?.radius ?? 0.5;
      return radius > 0 && !uniform ? roundHull({ type: "sphere", radius }, scale) : undefined;
    }
    if (shape.type === "capsule" || shape.type === "cylinder") {
      const round = shape.type === "capsule" ? shape.capsule : shape.cylinder;
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = round ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0)) return undefined;
      const distorted = !circular || (shape.type === "capsule" && !uniform);
      if (distorted) {
        return roundHull({ type: shape.type, height, radiusTop, radiusBottom }, scale);
      }
    }
    return undefined;
  }, [shape, scale, circular, uniform]);

  const hasMeshRef = geo?.node !== undefined || geo?.mesh !== undefined;
  if (hasZeroScale) return skip("degenerate zero-component scale");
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
    case "capsule": {
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = shape.capsule ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
        return skip(`Invalid capsule dimensions at shape ${geo.shape}`);
      const half = (height * y) / 2;
      const flipY = scale.y < 0;
      const effTop = flipY ? radiusBottom : radiusTop;
      const effBottom = flipY ? radiusTop : radiusBottom;
      if (effTop === effBottom) {
        return <CapsuleCollider key={density ?? "khr"} {...props} args={[half, effTop * rScale]} />;
      }
      return (
        <TaperedCapsuleCollider
          key={density ?? "khr"}
          {...props}
          args={[half, effBottom * rScale, effTop * rScale]}
        />
      );
    }
    case "cylinder": {
      const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = shape.cylinder ?? {};
      if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
        return skip(`Invalid cylinder dimensions at shape ${geo.shape}`);
      const half = (height * y) / 2;
      const flipY = scale.y < 0;
      const effTop = flipY ? radiusBottom : radiusTop;
      const effBottom = flipY ? radiusTop : radiusBottom;
      if (effTop === 0)
        return <ConeCollider key={density ?? "khr"} {...props} args={[half, effBottom * rScale]} />;
      if (effBottom === 0) {
        const flipped = quaternion.clone().multiply(new Quaternion(1, 0, 0, 0));
        return <ConeCollider key={density ?? "khr"} {...props} quaternion={flipped.toArray()} args={[half, effTop * rScale]} />;
      }
      if (effTop === effBottom) {
        return <CylinderCollider key={density ?? "khr"} {...props} args={[half, effTop * rScale]} />;
      }
      return (
        <TaperedCylinderCollider
          key={density ?? "khr"}
          {...props}
          args={[half, effBottom * rScale, effTop * rScale]}
        />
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
      if (set!.size === 0) {
        mountedInstances.delete(asset);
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
      } else if (set!.size === 1) {
        const remaining = set!.values().next().value!;
        for (let i = 0; i < asset.bodies.length; i++) {
          asset.bodies[i]!.ref.current = remaining.bodies[i]!.ref.current;
        }
        for (let i = 0; i < asset.joints.length; i++) {
          asset.joints[i]!.ref.current = remaining.joints[i]!.ref.current;
        }
      }
    };
  }, [asset, instance]);

  useEffect(() => {
    if (!fixed) {
      const hasDensityOverride = density !== undefined;
      const initialized = initializedVelocitiesRef.current;
      const size = mountScale(instance.scene);
      for (const { ref: bodyRef, motion, scale } of instance.bodies) {
        if (!motion || !bodyRef.current) continue;
        const fullOverride = hasFullMotionOverride(motion, fixed, density);
        const applyInitialVelocity = !initialized.has(bodyRef.current);
        if (applyInitialVelocity) initialized.add(bodyRef.current);
        applyBodyMotion(bodyRef.current, motion, scale.clone().multiplyScalar(size), hasDensityOverride, fullOverride, applyInitialVelocity);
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
      skeletons.forEach((s) => {
        s.dispose();
        s.boneTexture = null;
      });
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
        <KhrJoint key={instance.scene.uuid + link.index} link={link} mountedScene={instance.scene} warn={instance.warn} />
      ))}
    </group>
  );
}

let defaultDracoDecoderPath = "https://www.gstatic.com/draco/versioned/decoders/1.5.7/";
let defaultKtx2TranscoderPath = "https://www.gstatic.com/basis-universal/versioned/2021-04-15-ba1c3e4/";
const sharedDracoLoaders = new Map<string, DRACOLoader>();
const sharedKtx2Loaders = new Map<string, { loader: KTX2Loader; detected: WeakSet<object> }>();

type Ktx2CapableRenderer = Parameters<KTX2Loader["detectSupport"]>[0];

/**
 * R3F v10 exposes `state.renderer` (`WebGPURenderer | WebGLRenderer`) and deprecates `state.gl`
 * with a runtime warning getter, while R3F v9 exposes `state.gl`. Checking `"renderer" in state`
 * reads `state.renderer` on v10 without triggering the `state.gl` getter and falls back on v9.
 */
function selectActiveRenderer(state: object): unknown {
  return "renderer" in state
    ? (state as { renderer?: unknown }).renderer
    : (state as { gl?: unknown }).gl;
}

/**
 * Three r188 `KTX2Loader.detectSupport(renderer)` branches on `renderer.isWebGPURenderer === true`
 * (calling `renderer.hasFeature(...)`) versus `WebGLRenderer` (calling `renderer.extensions.has(...)`).
 * Guarding both shapes supports WebGPU and WebGL renderers while skipping headless test stubs.
 */
function canDetectKtx2Support(renderer: unknown): renderer is Ktx2CapableRenderer {
  if (typeof renderer !== "object" || renderer === null) return false;
  const candidate = renderer as {
    isWebGPURenderer?: boolean;
    hasFeature?: unknown;
    extensions?: { has?: unknown } | null;
  };
  if (candidate.isWebGPURenderer === true) {
    return typeof candidate.hasFeature === "function";
  }
  return typeof candidate.extensions?.has === "function";
}

function resolveLoaderOptions(
  optionsOrDraco?: KhrGlbPreloadOptions | boolean | string,
  useMeshoptArg?: boolean,
  useKtx2OrExtend?: boolean | string | ((loader: GLTFLoader) => void),
  extendLoaderArg?: (loader: GLTFLoader) => void,
): Required<Omit<KhrGlbLoaderOptions, "extendLoader">> &
  Pick<KhrGlbPreloadOptions, "extendLoader" | "renderer"> {
  if (typeof optionsOrDraco === "object" && optionsOrDraco !== null) {
    return {
      draco: optionsOrDraco.draco ?? true,
      meshopt: optionsOrDraco.meshopt ?? true,
      ktx2: optionsOrDraco.ktx2 ?? false,
      extendLoader: optionsOrDraco.extendLoader,
      renderer: optionsOrDraco.renderer,
    };
  }
  const legacyExtend = typeof useKtx2OrExtend === "function" ? useKtx2OrExtend : extendLoaderArg;
  const ktx2 = typeof useKtx2OrExtend === "function" ? false : (useKtx2OrExtend ?? false);
  return {
    draco: optionsOrDraco ?? true,
    meshopt: useMeshoptArg ?? true,
    ktx2,
    extendLoader: legacyExtend,
  };
}

/**
 * R3F keeps one loader per class and reruns `extensions` on it for every asset. Each load therefore runs on
 * its own `GLTFLoader` snapshot, so plugins and decoders never leak into other (even concurrent) assets.
 */
class KhrGltfLoader extends GLTFLoader {
  reset(): void {
    Object.assign(this, new GLTFLoader(this.manager));
  }

  override load(...args: Parameters<GLTFLoader["load"]>): void {
    const { pluginCallbacks } = this as unknown as { pluginCallbacks: unknown[] };
    Object.assign(new GLTFLoader(this.manager), this, { pluginCallbacks: [...pluginCallbacks] }).load(...args);
  }
}

function buildGltfExtensions(
  src: string,
  options: ReturnType<typeof resolveLoaderOptions>,
  renderer?: unknown,
) {
  return (loader: KhrGltfLoader) => {
    loader.reset();
    loader.register(createKhrLoaderPlugin<RapierRigidBody, RAPIER.ImpulseJoint>({ src }));
    if (options.draco) {
      const dracoPath = typeof options.draco === "string" ? options.draco : defaultDracoDecoderPath;
      let dracoLoader = sharedDracoLoaders.get(dracoPath);
      if (!dracoLoader) {
        dracoLoader = new DRACOLoader();
        dracoLoader.setDecoderPath(dracoPath);
        sharedDracoLoaders.set(dracoPath, dracoLoader);
      }
      loader.setDRACOLoader(dracoLoader);
    }
    if (options.meshopt) {
      loader.setMeshoptDecoder(MeshoptDecoder);
    }
    if (options.ktx2) {
      const ktx2Path = typeof options.ktx2 === "string" ? options.ktx2 : defaultKtx2TranscoderPath;
      let entry = sharedKtx2Loaders.get(ktx2Path);
      if (!entry) {
        const ktx2Loader = new KTX2Loader();
        ktx2Loader.setTranscoderPath(ktx2Path);
        entry = { loader: ktx2Loader, detected: new WeakSet<object>() };
        sharedKtx2Loaders.set(ktx2Path, entry);
      }
      const targetRenderer = renderer ?? options.renderer;
      if (canDetectKtx2Support(targetRenderer) && !entry.detected.has(targetRenderer)) {
        entry.loader.detectSupport(targetRenderer);
        entry.detected.add(targetRenderer);
      }
      loader.setKTX2Loader(entry.loader);
    }
    options.extendLoader?.(loader);
  };
}

export function KhrGlb({
  src,
  draco,
  meshopt,
  ktx2,
  useDraco,
  useMeshopt,
  useKtx2,
  extendLoader,
  ...props
}: KhrGlbProps) {
  const resolved = resolveLoaderOptions({
    draco: draco ?? useDraco,
    meshopt: meshopt ?? useMeshopt,
    ktx2: ktx2 ?? useKtx2,
    extendLoader,
  });
  const renderer = useThree((state) => (resolved.ktx2 ? selectActiveRenderer(state) : undefined));
  const gltf = useLoader(
    KhrGltfLoader,
    src,
    buildGltfExtensions(src, resolved, renderer),
  );
  const asset = useMemo(
    () =>
      (gltf.userData?.khr as KhrParsedAsset | undefined) ??
      readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf, src),
    [gltf, src],
  );
  return <KhrScene {...props} asset={asset} />;
}

KhrGlb.preload = (
  path: string | string[],
  optionsOrDraco?: KhrGlbPreloadOptions | boolean | string,
  useMeshopt?: boolean,
  useKtx2OrExtend?: boolean | string | ((loader: GLTFLoader) => void),
  extendLoader?: (loader: GLTFLoader) => void,
) => {
  const srcLabel = Array.isArray(path) ? (path[0] ?? "embedded glTF") : path;
  const resolved = resolveLoaderOptions(optionsOrDraco, useMeshopt, useKtx2OrExtend, extendLoader);
  return useLoader.preload(KhrGltfLoader, path, buildGltfExtensions(srcLabel, resolved, resolved.renderer));
};

KhrGlb.clear = (input: string | string[]) => useLoader.clear(KhrGltfLoader, input);

KhrGlb.setDecoderPath = (path: string) => {
  defaultDracoDecoderPath = path;
};

KhrGlb.setKTX2TranscoderPath = (path: string) => {
  defaultKtx2TranscoderPath = path;
};

KhrGlb.disposeDecoders = () => {
  for (const loader of sharedDracoLoaders.values()) loader.dispose();
  sharedDracoLoaders.clear();
  for (const entry of sharedKtx2Loaders.values()) entry.loader.dispose();
  sharedKtx2Loaders.clear();
};

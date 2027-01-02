import { useCallback, useEffect, useLayoutEffect, useMemo, useRef, type RefObject, useState } from "react";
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
  HalfSpaceCollider,
  RigidBody,
  RoundConeCollider,
  RoundCuboidCollider,
  RoundCylinderCollider,
  EllipsoidCollider,
  RoundTaperedCylinderCollider,
  ScaledTaperedCapsuleCollider,
  ScaledTaperedCylinderCollider,
  TaperedCapsuleCollider,
  TaperedCylinderCollider,
  TrimeshCollider,
  useBeforePhysicsStep,
  useFilterContactPair,
  useFilterIntersectionPair,
  useRapier,
  type RapierRigidBody,
} from "@pinkaphant/react-three-rapier";
import type RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { type Object3D, Quaternion, type Skeleton, type SkinnedMesh, Vector3 } from "three";
import { insetCylinder, extractColliderBuffers, registerKhrPlugins, cloneTree } from "@khr3/core";
import type {
  KhrColliderProps,
  KhrCollisionFilter,
  KhrGlbHandlers,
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
const F32_MAX = 3.4028234663852886e38;
const SCALE_UNIFORM_TOL = 1e-6;
const IDENTITY_QUAT = { x: 0, y: 0, z: 0, w: 1 } as const;
const ZERO_VEC = { x: 0, y: 0, z: 0 } as const;
const _vec = new Vector3();

function nearEqualScale(a: number, b: number): boolean {
  return Math.abs(a - b) <= SCALE_UNIFORM_TOL * Math.max(a, b);
}

type Round = { height?: number; radiusTop?: number; radiusBottom?: number };
const _center = new Vector3();
const _inertia = new Vector3();
const _quat = new Quaternion();
const _frame = new Quaternion();

interface CompiledCollisionFilter {
  systems: readonly string[];
  collideWith: ReadonlySet<string> | null;
  notCollideWith: ReadonlySet<string> | null;
}

const worldFilters = new WeakMap<RAPIER.World, Map<number, CompiledCollisionFilter>>();

function getWorldFilters(world: RAPIER.World): Map<number, CompiledCollisionFilter> {
  let map = worldFilters.get(world);
  if (!map) {
    map = new Map();
    worldFilters.set(world, map);
  }
  return map;
}

function compileCollisionFilter(filter: KhrCollisionFilter): CompiledCollisionFilter {
  return {
    systems: filter.collisionSystems ?? [],
    collideWith: filter.collideWithSystems ? new Set(filter.collideWithSystems) : null,
    notCollideWith: filter.notCollideWithSystems ? new Set(filter.notCollideWithSystems) : null,
  };
}

function filterAllows(filter: CompiledCollisionFilter | undefined, otherSystems: readonly string[]): boolean {
  if (!filter) return true;
  if (filter.notCollideWith) {
    for (const s of otherSystems) {
      if (filter.notCollideWith.has(s)) return false;
    }
    return true;
  }
  if (filter.collideWith) {
    for (const s of otherSystems) {
      if (filter.collideWith.has(s)) return true;
    }
    return false;
  }
  return true;
}

function pairAllows(
  a: CompiledCollisionFilter | undefined,
  b: CompiledCollisionFilter | undefined,
): boolean {
  return filterAllows(a, b?.systems ?? []) && filterAllows(b, a?.systems ?? []);
}

function KhrFilterHooks(): null {
  const { world, rapier } = useRapier();
  useFilterContactPair((c1, c2) => {
    const map = worldFilters.get(world);
    if (!map) return null;
    const f1 = map.get(c1);
    const f2 = map.get(c2);
    if (!f1 && !f2) return null;
    return pairAllows(f1, f2) ? rapier.SolverFlags.COMPUTE_IMPULSE : rapier.SolverFlags.EMPTY;
  });
  useFilterIntersectionPair((c1, c2) => {
    const map = worldFilters.get(world);
    if (!map) return true;
    const f1 = map.get(c1);
    const f2 = map.get(c2);
    if (!f1 && !f2) return true;
    return pairAllows(f1, f2);
  });
  return null;
}

/** Give a mounted body its authored velocity, mass, centre of mass and inertia. */
function applyBodyMotion(
  rapier: typeof RAPIER,
  body: RapierRigidBody,
  motion: KhrMotion,
  scale: Vector3,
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
  for (let i = 0; i < body.numColliders(); i++) {
    const c = body.collider(i);
    if (!c.isSensor()) c.setDensity(1);
  }
  body.recomputeMassPropertiesFromColliders();

  const hasExplicitFrame = Boolean(motion.centerOfMass || motion.inertiaDiagonal || motion.inertiaOrientation);
  if (motion.mass === undefined && !hasExplicitFrame) return;

  // Scalar mass-only specification: scale collider densities proportionally so mass < baseMass and mass > baseMass
  // both preserve volume-weighted CoM and exact scaled principal inertia.
  const original = body.mass();
  if (motion.mass !== undefined && motion.mass > 0 && original > 0 && !hasExplicitFrame) {
    for (let i = 0; i < body.numColliders(); i++) {
      const c = body.collider(i);
      if (!c.isSensor()) c.setDensity(motion.mass / original);
    }
    body.recomputeMassPropertiesFromColliders();
    return;
  }

  // Explicit KHR_physics_rigid_bodies centerOfMass / inertiaDiagonal / mass=0 conformance pass-through.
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
    const [ix, iy, iz] = motion.inertiaDiagonal;
    const [sx, sy, sz] = scale.toArray().map(Math.abs);
    const uniform = nearEqualScale(sx, sy) && nearEqualScale(sx, sz);
    const locked = ix === 0 || iy === 0 || iz === 0;
    if (uniform || locked) {
      // For the diagonal sign matrix D, D R D is a proper rotation even for a reflection.
      // The second D only reverses principal axis directions, leaving the tensor unchanged.
      const [a, b, c] = scale.toArray().map(Math.sign);
      _frame.set(_frame.x * b * c, _frame.y * a * c, _frame.z * a * b, _frame.w);
      _inertia.set(ix, iy, iz);
      if (uniform) {
        _inertia.multiplyScalar(sx * sx);
      } else {
        // A lock replaces a physical moment with zero. A free moment is still exact
        // when the scale in its perpendicular plane is isotropic. Keep the authored
        // value otherwise, since the two contributing moments cannot be recovered.
        for (let j = 0; j < 3; j++) {
          const value = _inertia.getComponent(j);
          if (value === 0) continue;
          _vec.set(0, 0, 0).setComponent(j, 1).applyQuaternion(_frame);
          const axis = _vec.toArray().findIndex(v => Math.abs(v) > 1 - 1e-6);
          const u = Math.abs(scale.getComponent((axis + 1) % 3));
          const v = Math.abs(scale.getComponent((axis + 2) % 3));
          if (axis >= 0 && Math.abs(u * u - v * v) <= 1e-9 * Math.max(1, u * u, v * v)) _inertia.setComponent(j, value * u * u);
          else console.warn(`[@khr3/r3f] locked inertia: axis ${"xyz"[j]} under non-uniform scale has no exact value; authored ${value} kept`);
        }
      }
    } else {
      // Only Parry has the native second-moment transform and glamx diagonalization.
      if (typeof rapier.scaleMassProperties !== "function") {
        throw new Error("[@khr3/r3f] Non-uniform authored inertia requires Rapier WASM with scaleMassProperties (0.21.5+)");
      }
      const scaled = rapier.scaleMassProperties(
        {
          mass,
          centerOfMass: ZERO_VEC,
          principalAngularInertia: { x: ix, y: iy, z: iz },
          angularInertiaLocalFrame: _frame,
        },
        scale,
      );
      const pi = scaled.principalAngularInertia;
      const pf = scaled.angularInertiaLocalFrame;
      _inertia.set(pi.x, pi.y, pi.z);
      _frame.set(pf.x, pf.y, pf.z, pf.w);
    }
  } else if (original > 0) {
    const bi = body.principalInertia();
    _inertia.set(bi.x * ratio, bi.y * ratio, bi.z * ratio);
  } else {
    // No collider to derive inertia from, and zero would mean infinite. Use unit inertia per kilogram,
    // close to the unit inertia Babylon.js gives such a body.
    _inertia.setScalar(mass);
  }

  for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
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
  const clonedScene = cloneTree(asset.scene);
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
      clonedObj = cloneTree(b.object);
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
      animated: b.animated,
    };
    bodyMap.set(b, next);
    return next;
  });

  // `clone` only rebinds bones inside the tree it copies. A bone that rides a body sits outside the scene.
  for (const [source, copy] of objMap) {
    const { isSkinnedMesh, skeleton } = source as SkinnedMesh;
    if (!isSkinnedMesh) continue;
    (copy as SkinnedMesh).skeleton.bones = skeleton.bones.map((bone) => (objMap.get(bone) as typeof bone) ?? bone);
    // Its bounds stay where it was bound, while the bodies carry the skin elsewhere.
    copy.frustumCulled = false;
  }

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
  const { x, y, z } = scene.parent.getWorldScale(_vec);
  if (Math.max(Math.abs(x - y), Math.abs(x - z)) > 1e-4 * Math.abs(x)) {
    warn?.(`Parent group scale (${x}, ${y}, ${z}) is not uniform; joints and mass properties use its average`);
  }
  return (Math.abs(x) + Math.abs(y) + Math.abs(z)) / 3;
}

const _p1 = new Vector3();
const _p2 = new Vector3();
const _q1 = new Quaternion();
const _q2 = new Quaternion();
const _w = new Vector3();
const UNIT_X = new Vector3(1, 0, 0);

/** Where a node sits on its body's node, in world units. */
function onBody(node: Object3D, frame: Object3D, position: Vector3, quaternion: Quaternion) {
  node.updateWorldMatrix(true, false);
  frame.updateWorldMatrix(true, false);
  const inverse = frame.getWorldQuaternion(quaternion).invert();
  node.getWorldPosition(position).sub(frame.getWorldPosition(_w)).applyQuaternion(inverse);
  inverse.multiply(node.getWorldQuaternion(_q2));
}

function KhrJoint({ link, nodes, mountedScene, warn, onBreakaway }: KhrJointProps) {
  const { world, rapier, jointEvents } = useRapier();
  const onBreakawayRef = useRef(onBreakaway);
  onBreakawayRef.current = onBreakaway;

  // An animated anchor goes where its node goes.
  useBeforePhysicsStep(() => {
    const joint = link.ref.current;
    if (!link.follow || !joint) return;
    const size = mountScale(mountedScene);
    (["a", "b"] as const).forEach((side, i) => {
      const index = link.follow![i];
      if (index === undefined) return;
      const position = new Vector3(), quaternion = new Quaternion();
      onBody(nodes.get(index)!.node, (i ? link.second : link.first).object, position, quaternion);
      const next = { position: position.clone().divideScalar(size), quaternion };
      if (next.position.distanceTo(link[side].position) < 1e-6 && next.quaternion.angleTo(link[side].quaternion) < 1e-6) return;
      link[side] = next;
      joint[i ? "setLocalFrame2" : "setLocalFrame1"](position, quaternion);
      link.first.ref.current?.wakeUp();
      link.second.ref.current?.wakeUp();
    });
  });
  const b1Ref = link.first.ref;
  const b2Ref = link.second.ref;
  const mountedRef = useRef<{
    world: RAPIER.World;
    joint: RAPIER.ImpulseJoint;
    b1: RapierRigidBody;
    b2: RapierRigidBody;
    sig: string;
    linkRef: { current: RAPIER.ImpulseJoint | null };
  } | null>(null);

  const releaseMounted = useCallback(() => {
    const prev = mountedRef.current;
    if (!prev) return;
    mountedRef.current = null;
    jointEvents.delete(prev.joint.handle);
    if (prev.world.getImpulseJoint(prev.joint.handle) === prev.joint) {
      prev.world.removeImpulseJoint(prev.joint, true);
    }
    if (prev.linkRef.current === prev.joint) prev.linkRef.current = null;
  }, [jointEvents]);

  useEffect(() => {
    const b1 = b1Ref.current;
    const b2 = b2Ref.current;
    if (!b1 || !b2 || b1 === b2) {
      releaseMounted();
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
    const sig = JSON.stringify([lockedAxes, boundedMask, drivenMask, link.compound]);

    let cur = mountedRef.current;
    if (
      !cur ||
      cur.world !== world ||
      cur.b1 !== b1 ||
      cur.b2 !== b2 ||
      cur.sig !== sig ||
      world.getImpulseJoint(cur.joint.handle) !== cur.joint
    ) {
      releaseMounted();
      const joint = world.createImpulseJoint(
        rapier.JointData.generic(anchorA, anchorB, UNIT_X, lockedAxes),
        b1,
        b2,
        true,
      );
      cur = { world, joint, b1, b2, sig, linkRef: link.ref };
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

    const rule = link.breakaway;
    joint.setBreakForce(rule?.maxForceN !== undefined && Number.isFinite(rule.maxForceN) ? rule.maxForceN : F32_MAX);
    joint.setBreakTorque(rule?.maxTorqueNm !== undefined && Number.isFinite(rule.maxTorqueNm) ? rule.maxTorqueNm : F32_MAX);
    if (rule) {
      jointEvents.set(joint.handle, ({ forceImpulse, torqueImpulse }) => {
        const dt = world.timestep > 0 ? world.timestep : 1 / 60;
        const forceN = Math.hypot(forceImpulse.x, forceImpulse.y, forceImpulse.z) / dt;
        const torqueNm = Math.hypot(torqueImpulse.x, torqueImpulse.y, torqueImpulse.z) / dt;
        onBreakawayRef.current?.(link, forceN, torqueNm);
      });
    } else {
      jointEvents.delete(joint.handle);
    }

    const raw = world.impulseJoints.raw;
    for (let ax = 0; ax < 6; ax++) {
      const lim = axisBounds[ax];
      const unit = ax < 3 ? size : 1;
      if (lim) {
        const lo = Number.isFinite(lim[0]) ? lim[0] * unit : -F32_MAX;
        const hi = Number.isFinite(lim[1]) ? lim[1] * unit : F32_MAX;
        raw.jointSetLimits(joint.handle, ax, lo, hi);
      }
    }
    let coupled = 0;
    for (const limit of link.compound) {
      if (!limit.axes.length) continue;
      const linear = limit.type === "linear";
      const axes = limit.axes.map((axis) => axis + (linear ? 0 : 3));
      const first = Math.min(...axes);
      const unit = linear ? size : 1;
      if (axes.length > 1) for (const axis of axes) coupled |= 1 << axis;
      raw.jointSetLimits(joint.handle, first, Math.max(-F32_MAX, limit.min * unit), Math.min(F32_MAX, limit.max * unit));
      if (Number.isFinite(limit.stiffness)) {
        raw.jointSetLimitSpring(joint.handle, first, limit.stiffness, limit.damping);
      }
    }
    raw.jointSetCoupledAxes(joint.handle, coupled, true);
    for (const d of drives) {
      const ax = d.axis + (d.type === "angular" ? 3 : 0);
      const unit = ax < 3 ? size : 1;
      // The raw WASM API uses a separate enum with the same numeric discriminants.
      const motorModel: number = d.mode === "force" ? rapier.MotorModel.ForceBased : rapier.MotorModel.AccelerationBased;
      raw.jointConfigureMotorModel(joint.handle, ax, motorModel);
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

  useEffect(() => releaseMounted, [releaseMounted, world]);

  return null;
}

function KhrCollider({ item, asset, frame, onResize, onIntersectionEnter, onIntersectionExit, onCollisionEnter, onCollisionExit, onContactForce }: KhrColliderProps) {
  const { world, rapier } = useRapier();
  const { data, sensor, position, quaternion } = item;
  const [resized, setResized] = useState<Vector3>();
  const scale = resized ?? item.scale;
  const geo = data.geometry;
  const shape = geo.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  const compiledFilter = useMemo(() => filter && compileCollisionFilter(filter), [filter]);

  const bound = useRef<RAPIER.Collider | null>(null);
  const bind = useCallback(
    (col: RAPIER.Collider | null) => {
      // react-three-rapier never calls ref(null), so retire the previous handle here.
      if (bound.current) worldFilters.get(world)?.delete(bound.current.handle);
      bound.current = col;
      if (!col || !compiledFilter) return;
      col.setActiveHooks(col.activeHooks() | rapier.ActiveHooks.FILTER_CONTACT_PAIRS | rapier.ActiveHooks.FILTER_INTERSECTION_PAIRS);
      getWorldFilters(world).set(col.handle, compiledFilter);
    },
    [world, rapier, compiledFilter],
  );
  // An animated collider follows its node on its body. Each copy of it does.
  useBeforePhysicsStep(() => {
    const collider = bound.current;
    if (!collider || !asset.animations.length) return;
    const { node } = asset.nodes.get(item.index)!;
    if (item.animated) {
      onBody(node, frame, _p1, _q1);
      collider.setTranslationWrtParent(_p1);
      collider.setRotationWrtParent(_q1);
    }
    node.updateWorldMatrix(true, false);
    const next = node.getWorldScale(_p2).divideScalar(mountScale(asset.scene));
    const size = Math.max(Math.abs(next.x), Math.abs(next.y), Math.abs(next.z));
    // A node scaled to nothing keeps its last shape.
    if (Math.min(Math.abs(next.x), Math.abs(next.y), Math.abs(next.z)) > 1e-6 && next.distanceTo(scale) > 1e-4 * size) setResized(next.clone());
  });
  // Runs after the rebuilt collider is in the world.
  useEffect(() => {
    if (resized) onResize();
  }, [resized]);

  useLayoutEffect(() => {
    if (bound.current) bind(bound.current);
    return () => {
      if (bound.current) worldFilters.get(world)?.delete(bound.current.handle);
    };
  }, [world, bind]);

  const [x, y, z] = scale.toArray().map(Math.abs) as [number, number, number];
  const circular = nearEqualScale(x, z);
  const uniform = circular && nearEqualScale(x, y);
  const radial = 0.5 * (x + z);
  const buffers = useMemo(() => extractColliderBuffers({ ...item, scale }, asset), [item, scale, asset]);
  function skip(reason: string) {
    return asset.warn(`Node ${item.index} (${item.name}): skipped ${sensor ? "trigger" : "collider"} — ${reason}`);
  }
  const rounded = ((shape?.extras?.khr3 ?? shape?.extras)?.borderRadius ?? 0) * x;
  const ends = shape?.type === "cylinder" ? shape.cylinder : undefined;
  const inset = ends && uniform && rounded > 0
    ? insetCylinder(ends.height! * y, ends.radiusBottom! * radial, ends.radiusTop! * radial, rounded) : null;
  const fits = shape?.type === "box" ? rounded < Math.min(...shape.box!.size!) * x / 2 : inset;
  // A rounding that Rapier cannot build keeps the collider, with its edges sharp.
  const border = rounded > 0 && uniform && fits ? rounded : 0;
  if (rounded > 0 && !border) asset.warn(`Node ${item.index} (${item.name}): borderRadius ignored, because its shape or scale does not allow it`);

  const material = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  const { DEFAULT, KINEMATIC_FIXED, KINEMATIC_KINEMATIC } = rapier.ActiveCollisionTypes;
  const props = {
    ref: bind,
    position: position.toArray(),
    quaternion: quaternion.toArray(),
    sensor,
    name: item.name,
    ...(sensor
      ? { density: 0, activeCollisionTypes: DEFAULT | KINEMATIC_FIXED | KINEMATIC_KINEMATIC, onIntersectionEnter, onIntersectionExit }
      : { onCollisionEnter, onCollisionExit, onContactForce }),
    ...(material && {
      friction: material.dynamicFriction,
      staticFriction: material.staticFriction,
      restitution: material.restitution,
    }),
    frictionCombineRule: material?.frictionCombine ? rules[material.frictionCombine] : Rule.Unset,
    restitutionCombineRule: material?.restitutionCombine ? rules[material.restitutionCombine] : Rule.Unset,
  };

  if (buffers === "infinite plane") return <HalfSpaceCollider {...props} args={[{ x: 0, y: 1, z: 0 }]} />;
  if (typeof buffers === "string") return skip(buffers);
  if (buffers) {
    return geo.convexHull && !shape ? (
      <ConvexHullCollider {...props} args={[buffers.points]} />
    ) : (
      <TrimeshCollider {...props} args={[buffers.points, buffers.indices, rapier.TriMeshFlags.FIX_INTERNAL_EDGES]} />
    );
  }

  switch (shape?.type) {
    case "box": {
      const [w, h, d] = shape.box!.size!;
      const [hx, hy, hz] = [(w * x) / 2, (h * y) / 2, (d * z) / 2];
      if (border === 0) return <CuboidCollider {...props} args={[hx, hy, hz]} />;
      return <RoundCuboidCollider {...props} args={[hx - border, hy - border, hz - border, border]} />;
    }
    case "sphere": {
      const radius = shape.sphere!.radius!;
      return uniform ? <BallCollider {...props} args={[radius * radial]} />
        : <EllipsoidCollider {...props} args={[radius * x, radius * y, radius * z]} />;
    }
    case "capsule":
    case "cylinder": {
      const round = (shape.type === "capsule" ? shape.capsule : shape.cylinder) as Required<Round>;
      if ((shape.type === "capsule" && !uniform) || !circular) {
        const args: [number, number, number, number, number, number] = [
          round.height / 2, round.radiusBottom, round.radiusTop, x, y, z,
        ];
        return shape.type === "capsule" ? <ScaledTaperedCapsuleCollider {...props} args={args} />
          : <ScaledTaperedCylinderCollider {...props} args={args} />;
      }
      const half = (round.height * y) / 2;
      // A mirrored node arrives here as a half turn and a negative X scale, so the ends keep their places.
      const top = round.radiusTop * radial, bottom = round.radiusBottom * radial;
      if (shape.type === "capsule") {
        return top === bottom ? (
          <CapsuleCollider {...props} args={[half, top]} />
        ) : (
          <TaperedCapsuleCollider {...props} args={[half, bottom, top]} />
        );
      }
      if (border === 0) {
        if (top === bottom) return <CylinderCollider {...props} args={[half, top]} />;
        if (top === 0) return <ConeCollider {...props} args={[half, bottom]} />;
        return <TaperedCylinderCollider {...props} args={[half, bottom, top]} />;
      }
      const wide = Math.max(top, bottom);
      if (top === bottom) return <RoundCylinderCollider {...props} args={[half - border, wide - border, border]} />;
      if (top && bottom && inset) return <RoundTaperedCylinderCollider {...props} args={inset} />;
      // Rapier cones point up. Turn one that points down over.
      const turned = bottom === 0 ? { quaternion: quaternion.clone().multiply(new Quaternion(1, 0, 0, 0)).toArray() } : {};
      return <RoundConeCollider {...props} {...turned} args={[half - border, wide - border, border]} />;
    }
    default:
      return skip(`unknown shape type "${String((shape as { type?: unknown } | undefined)?.type)}"`);
  }
}

/** Mounts a parsed asset. `<KhrGlb />` and `<KhrCad />` both render through it. */
export function KhrScene({
  asset,
  ref,
  onAsset,
  onBreakaway,
  onIntersectionEnter,
  onIntersectionExit,
  onCollisionEnter,
  onCollisionExit,
  onContactForce,
  ...props
}: KhrSceneProps) {
  const { rapier, world } = useRapier();
  const instance = useMemo(() => cloneParsedAsset(asset), [asset]);
  const started = useRef(new WeakSet<RapierRigidBody>());

  function rebuildMass(ref: KhrParsedBody["ref"]) {
    const { motion, animated, scale } = instance.bodies.find((b) => b.ref === ref)!;
    if (ref.current && motion && !animated) applyBodyMotion(rapier, ref.current, motion, scale.clone().multiplyScalar(mountScale(instance.scene)), false);
  }

  useEffect(() => {
    const size = mountScale(instance.scene);
    for (const { ref: bodyRef, motion, animated, scale } of instance.bodies) {
      const body = bodyRef.current;
      if (!motion || animated || !body) continue;
      applyBodyMotion(rapier, body, motion, scale.clone().multiplyScalar(size), !started.current.has(body));
      started.current.add(body);
    }
  }, [instance, rapier]);

  // While an animation moves a node, its body or collider goes where the node is.
  const placed = useRef(new WeakSet<RapierRigidBody>());
  useBeforePhysicsStep(() => {
    for (const { ref: { current: body }, object, animated } of instance.bodies) {
      if (body && animated) {
        object.updateWorldMatrix(true, false);
        object.getWorldPosition(_p1);
        object.getWorldQuaternion(_q1);
        if (!placed.current.has(body)) {
          // The first pose of a clip may be far from the file's. Start there, without the speed of the jump.
          placed.current.add(body);
          body.setTranslation(_p1, true);
          body.setRotation(_q1, true);
        }
        body.setNextKinematicTranslation(_p1);
        body.setNextKinematicRotation(_q1);
      }
    }
  });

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

  const filtered = instance.bodies.some((b) => b.colliders.some((c) => c.data.collisionFilter !== undefined));
  const handlers = { onIntersectionEnter, onIntersectionExit, onCollisionEnter, onCollisionExit, onContactForce };

  return (
    <group {...props} ref={ref} dispose={null}>
      {filtered && <KhrFilterHooks />}
      <primitive object={instance.scene} />
      {instance.bodies.map(({ object, motion, animated, position, rotation, colliders, ref: bodyRef }) => (
        <RigidBody
          key={object.uuid}
          ref={bodyRef as RefObject<RapierRigidBody>}
          name={object.name}
          colliders={false}
          type={
            animated
              ? "kinematicPosition"
              : !motion
              ? "fixed"
              : !motion.isKinematic
                ? "dynamic"
                : motion.linearVelocity || motion.angularVelocity
                  ? "kinematicVelocity"
                  : "kinematicPosition"
          }
          position={position.toArray()}
          quaternion={rotation.toArray()}
          gravityScale={motion?.gravityFactor ?? 1}
          lockTranslations={Boolean(motion && !animated && !motion.isKinematic && motion.mass === 0)}
        >
          {motion && !animated && <primitive object={object} />}
          {colliders.map((item, i) => (
            <KhrCollider key={i} item={item} asset={instance} frame={object} onResize={() => rebuildMass(bodyRef)} {...handlers} />
          ))}
        </RigidBody>
      ))}
      {instance.joints.map((link) => (
        <KhrJoint
          key={link.index}
          link={link}
          nodes={instance.nodes}
          mountedScene={instance.scene}
          warn={instance.warn}
          onBreakaway={onBreakaway}
        />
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
  options: KhrGlbPreloadOptions = {},
): Required<Omit<KhrGlbLoaderOptions, "extendLoader">> &
  Pick<KhrGlbPreloadOptions, "extendLoader" | "renderer"> {
  return {
    draco: options.draco ?? true,
    meshopt: options.meshopt ?? true,
    ktx2: options.ktx2 ?? false,
    extendLoader: options.extendLoader,
    renderer: options.renderer,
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
    registerKhrPlugins(loader, { src });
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
  extendLoader,
  ...props
}: KhrGlbProps) {
  const resolved = resolveLoaderOptions({ draco, meshopt, ktx2, extendLoader });
  const renderer = useThree((state) => (resolved.ktx2 ? selectActiveRenderer(state) : undefined));
  const gltf = useLoader(
    KhrGltfLoader,
    src,
    buildGltfExtensions(src, resolved, renderer),
  );
  return <KhrScene {...props} asset={gltf.userData.khr as KhrParsedAsset} />;
}

KhrGlb.preload = (path: string | string[], options?: KhrGlbPreloadOptions) => {
  const srcLabel = Array.isArray(path) ? (path[0] ?? "embedded glTF") : path;
  const resolved = resolveLoaderOptions(options);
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

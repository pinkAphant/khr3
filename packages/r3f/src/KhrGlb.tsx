import { createContext, useCallback, useContext, useEffect, useLayoutEffect, useMemo, useRef, type RefObject } from "react";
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
  PolylineCollider,
  RigidBody,
  RoundConeCollider,
  RoundConvexHullCollider,
  RoundCuboidCollider,
  RoundCylinderCollider,
  RoundTriangleCollider,
  SegmentCollider,
  TaperedCapsuleCollider,
  TaperedCylinderCollider,
  TrimeshCollider,
  TriangleCollider,
  VoxelsCollider,
  useFilterContactPair,
  useFilterIntersectionPair,
  useRapier,
  type RapierRigidBody,
  useBeforePhysicsStep,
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
const F32_MAX = 3.4028234663852886e38;
const SCALE_UNIFORM_TOL = 1e-6;
const IDENTITY_QUAT = { x: 0, y: 0, z: 0, w: 1 } as const;
const ZERO_VEC = { x: 0, y: 0, z: 0 } as const;
const _vec = new Vector3();

type Vec3Like = { x: number; y: number; z: number };
function triangleVerts(b: { points: Float32Array; indices: Uint32Array }): [Vec3Like, Vec3Like, Vec3Like] {
  const at = (k: number) => {
    const i = b.indices[k]! * 3;
    return { x: b.points[i]!, y: b.points[i + 1]!, z: b.points[i + 2]! };
  };
  return [at(0), at(1), at(2)];
}

function segmentVerts(b: { points: Float32Array; indices: Uint32Array }): [Vec3Like, Vec3Like] {
  const at = (k: number) => {
    const i = b.indices[k]! * 3;
    return { x: b.points[i]!, y: b.points[i + 1]!, z: b.points[i + 2]! };
  };
  return [at(0), at(1)];
}

// Voxel size authored in the node's local space, scaled by |node scale| (centers are already scaled).
function voxelSize(raw: unknown, x: number, y: number, z: number): Vec3Like | undefined {
  const s = typeof raw === "number" ? [raw, raw, raw] : Array.isArray(raw) && raw.length === 3 ? raw : undefined;
  if (!s || !s.every((n) => typeof n === "number" && Number.isFinite(n) && n > 0)) return undefined;
  return { x: s[0] * x, y: s[1] * y, z: s[2] * z };
}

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

interface CompiledCollisionFilter {
  systems: readonly string[];
  collideWith: ReadonlySet<string> | null;
  notCollideWith: ReadonlySet<string> | null;
}

const worldFilters = new WeakMap<RAPIER.World, Map<number, CompiledCollisionFilter>>();
const mountedInstances = new WeakMap<KhrParsedAsset, Set<KhrParsedAsset>>();
const KhrSceneFilterContext = createContext(false);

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
  return filterAllows(a, b ? b.systems : []) && filterAllows(b, a ? a.systems : []);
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
  rapier: typeof RAPIER,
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
    // inertiaDiagonal/inertiaOrientation are authored in the node's unscaled local space. Parry maps them through
    // the node scale at fixed mass (second-moment tensor S·C·Sᵀ, glamx eigensolver): non-uniform and reflected
    // scales give the exact tensor and its new principal frame; zero (locked) axes stay locked.
    const [ix, iy, iz] = motion.inertiaDiagonal;
    const lockedAxes = [ix === 0, iy === 0, iz === 0];
    if (lockedAxes.some(Boolean)) {
      // Authored values, locked axes kept in the body frame. A locked axis carries no moment, so the
      // second moments are known only up to one unknown: with C_a = integral of a^2 dm, I_j = C_a + C_b
      // for the other two axes a, b of j. Under scale S, I_j' = s_a^2 C_a + s_b^2 C_b, which is exact
      // (= s^2 I_j) only when |s_a| = |s_b|. Where it is not exact, the authored I_j is kept unscaled
      // and a warning is logged; no moment is made up. A zero principal inertia is infinite inertia in
      // the body's local principal frame, so the lock turns with the body.
      const authored = [ix, iy, iz];
      // Scale along each authored principal axis: exact only when the authored frame is axis-aligned.
      const axisScale: number[] = [];
      const sv = [scale.x, scale.y, scale.z];
      for (let k = 0; k < 3; k++) {
        _vec.set(k === 0 ? 1 : 0, k === 1 ? 1 : 0, k === 2 ? 1 : 0).applyQuaternion(_frame);
        const c = [Math.abs(_vec.x), Math.abs(_vec.y), Math.abs(_vec.z)].findIndex((v) => v > 1 - 1e-6);
        if (c >= 0) axisScale.push(Math.abs(sv[c]!));
      }
      const principal = [...authored];
      if (axisScale.length === 3) {
        for (let j = 0; j < 3; j++) {
          if (lockedAxes[j]) continue;
          const [a2, b2] = [axisScale[(j + 1) % 3]! ** 2, axisScale[(j + 2) % 3]! ** 2];
          if (Math.abs(a2 - b2) <= 1e-9 * Math.max(1, a2, b2)) principal[j] = authored[j]! * a2;
          else console.warn(`[@khr3/r3f] locked inertia: axis ${"xyz"[j]} under non-uniform scale has no exact value; authored ${authored[j]} kept`);
        }
      } else {
        console.warn("[@khr3/r3f] locked inertia in a rotated authored frame: authored values kept unscaled");
      }
      _inertia.set(principal[0]!, principal[1]!, principal[2]!);
    } else if (Number.isFinite(scale.x) && Number.isFinite(scale.y) && Number.isFinite(scale.z)) {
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
    } else {
      _inertia.set(ix, iy, iz);
    }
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
  const { x, y, z } = scene.parent.getWorldScale(_vec);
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
    world: RAPIER.World;
    joint: RAPIER.ImpulseJoint;
    b1: RapierRigidBody;
    b2: RapierRigidBody;
    sig: number;
    linkRef: { current: RAPIER.ImpulseJoint | null };
  } | null>(null);

  const releaseMounted = useCallback(() => {
    const prev = mountedRef.current;
    if (!prev) return;
    mountedRef.current = null;
    if (prev.world.getImpulseJoint(prev.joint.handle) === prev.joint) {
      prev.world.removeImpulseJoint(prev.joint, true);
    }
    if (prev.linkRef.current === prev.joint) prev.linkRef.current = null;
  }, []);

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
    const sig = lockedAxes | (boundedMask << 6) | (drivenMask << 12);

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
        rapier.JointData.generic(anchorA, anchorB, X_AXIS, lockedAxes),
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

  useEffect(() => releaseMounted, [releaseMounted, world]);

  return null;
}

const KhrBodyContext = createContext<RefObject<RapierRigidBody | null> | null>(null);

type DescColliderProps = {
  build: () => RAPIER.ColliderDesc | null;
  offset?: { x: number; y: number; z: number };
  ref: (col: RAPIER.Collider | null) => void;
  position: number[];
  quaternion: number[];
  sensor?: boolean;
  density?: number;
  friction?: number;
  restitution?: number;
  frictionCombineRule?: RAPIER.CoefficientCombineRule;
  restitutionCombineRule?: RAPIER.CoefficientCombineRule;
  activeCollisionTypes?: number;
};

/** Mounts a collider straight from a Rapier ColliderDesc (Compound, HeightField) on the enclosing RigidBody. */
function KhrDescCollider({ build, offset, ref, position, quaternion, sensor, density, friction, restitution, frictionCombineRule, restitutionCombineRule, activeCollisionTypes }: DescColliderProps) {
  const { world } = useRapier();
  const bodyRef = useContext(KhrBodyContext);
  const refCb = useRef(ref);
  refCb.current = ref;
  const buildRef = useRef(build);
  buildRef.current = build;
  const key = JSON.stringify([position, quaternion, offset, sensor, density, friction, restitution, frictionCombineRule, restitutionCombineRule, activeCollisionTypes]);
  // The enclosing RigidBody creates its Rapier body in its own effect, after its children's
  // effects have run, so the collider is created on the first frame where the body exists.
  const colRef = useRef<RAPIER.Collider | null>(null);
  const tryCreate = () => {
    if (colRef.current) return;
    const body = bodyRef?.current;
    if (!body) return;
    const desc = buildRef.current();
    if (!desc) return;
    const q = new Quaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
    const off = new Vector3(offset?.x ?? 0, offset?.y ?? 0, offset?.z ?? 0).applyQuaternion(q);
    desc.setTranslation(position[0]! + off.x, position[1]! + off.y, position[2]! + off.z);
    desc.setRotation({ x: q.x, y: q.y, z: q.z, w: q.w });
    if (sensor) desc.setSensor(true);
    if (density !== undefined) desc.setDensity(density);
    if (friction !== undefined) desc.setFriction(friction);
    if (restitution !== undefined) desc.setRestitution(restitution);
    if (frictionCombineRule !== undefined) desc.setFrictionCombineRule(frictionCombineRule);
    if (restitutionCombineRule !== undefined) desc.setRestitutionCombineRule(restitutionCombineRule);
    if (activeCollisionTypes !== undefined) desc.setActiveCollisionTypes(activeCollisionTypes);
    colRef.current = world.createCollider(desc, body);
    refCb.current(colRef.current);
  };
  useEffect(() => {
    tryCreate();
    return () => {
      const col = colRef.current;
      colRef.current = null;
      if (col && world.getCollider(col.handle)) world.removeCollider(col, true);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [world, bodyRef, key]);
  useBeforePhysicsStep(tryCreate);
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
  const inKhrScene = useContext(KhrSceneFilterContext);
  const { data, scale, sensor, position, quaternion } = item;
  const geo = data.geometry;
  const shape = geo?.shape === undefined ? undefined : asset.shapes?.[geo.shape];
  const filter = data.collisionFilter === undefined ? undefined : asset.physics.collisionFilters?.[data.collisionFilter];
  const compiledFilter = useMemo(() => (filter ? compileCollisionFilter(filter) : undefined), [filter]);
  const filterHooksMask =
    rapier.ActiveHooks.FILTER_CONTACT_PAIRS | rapier.ActiveHooks.FILTER_INTERSECTION_PAIRS;

  const primaryRef = useRef<RAPIER.Collider | null>(null);
  const registeredHandleRef = useRef<number | null>(null);
  const compiledFilterRef = useRef(compiledFilter);
  compiledFilterRef.current = compiledFilter;
  const onColliderRef = useRef(onCollider);
  onColliderRef.current = onCollider;
  const clearRegisteredFilter = useCallback(
    (col?: RAPIER.Collider | null) => {
      if (registeredHandleRef.current !== null) {
        worldFilters.get(world)?.delete(registeredHandleRef.current);
        registeredHandleRef.current = null;
      }
      if (col && (col.activeHooks() & filterHooksMask) !== 0) {
        col.setActiveHooks(col.activeHooks() & ~filterHooksMask);
      }
    },
    [world, filterHooksMask],
  );
  const bindRef = useCallback(
    (col: RAPIER.Collider | null) => {
      const prev = primaryRef.current;
      // react-three-rapier's AnyCollider never calls ref(null) on cleanup/remount,
      // so retire the previous collider here before registering its replacement.
      if (prev && prev !== col) {
        clearRegisteredFilter();
        onColliderRef.current?.(null);
      }
      primaryRef.current = col;
      if (col) {
        const cf = compiledFilterRef.current;
        if (cf) {
          col.setActiveHooks(col.activeHooks() | filterHooksMask);
          getWorldFilters(world).set(col.handle, cf);
          registeredHandleRef.current = col.handle;
        }
        onColliderRef.current?.(col);
      }
    },
    [world, filterHooksMask, clearRegisteredFilter],
  );
  useLayoutEffect(() => {
    const col = primaryRef.current;
    if (!col) return;
    const map = getWorldFilters(world);
    if (compiledFilter) {
      col.setActiveHooks(col.activeHooks() | filterHooksMask);
      map.set(col.handle, compiledFilter);
      registeredHandleRef.current = col.handle;
    } else {
      clearRegisteredFilter(col);
    }
    return () => {
      if (registeredHandleRef.current !== null) {
        worldFilters.get(world)?.delete(registeredHandleRef.current);
        registeredHandleRef.current = null;
      }
    };
  }, [world, compiledFilter, filterHooksMask, clearRegisteredFilter]);
  useEffect(() => {
    primaryRef.current?.parent()?.recomputeMassPropertiesFromColliders();
  }, [item, asset, density]);
  useEffect(() => {
    return () => {
      const prev = primaryRef.current;
      primaryRef.current = null;
      clearRegisteredFilter();
      if (prev) onColliderRef.current?.(null);
    };
  }, [clearRegisteredFilter]);

  function skip(reason: string) {
    const kind = sensor ? "sensor" : "collider";
    return asset.warn(`Node ${item.index} (${item.name}): skipped ${kind} — ${reason}`);
  }
  const [x, y, z] = scale.toArray().map(Math.abs);
  const hasZeroScale = !(x > 1e-6 && y > 1e-6 && z > 1e-6);
  const circular = nearEqualScale(x, z);
  const uniform = circular && nearEqualScale(x, y);
  const rScale = 0.5 * (x + z);
  // khr3 extension: glTF extras.borderRadius on the implicit shape (or on the mesh collider geometry).
  // Implicit shapes keep their authored outer size (inner core shrinks by the radius); mesh hulls are
  // inflated by it, as Parry's round convex shapes are. Scaled by the smallest |scale| component.
  const rawBorder = (geo?.shape !== undefined ? shape?.extras?.borderRadius : geo?.extras?.borderRadius) ?? 0;
  const border = Number.isFinite(rawBorder) && rawBorder > 0 ? rawBorder * Math.min(x, y, z) : 0;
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
  if (typeof buffers === "string" && buffers !== "infinite plane") return skip(buffers);
  if (hasMeshRef && !buffers) return skip(`missing collider geometry (node=${geo.node ?? "none"}, mesh=${geo.mesh ?? "none"})`);
  const mat = data.physicsMaterial === undefined ? undefined : asset.physics.physicsMaterials?.[data.physicsMaterial];
  if ((data.physicsMaterial !== undefined && !mat) || (data.collisionFilter !== undefined && !filter))
    return skip("missing physics material or filter");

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

  let element;
  if (buffers === "infinite plane") {
    if (shape?.type !== "plane") return skip("expected a plane shape");
    const { sizeX = 0, sizeZ = 0 } = shape.plane ?? {};
    if (sizeX !== 0 || sizeZ !== 0) {
      return skip(`Invalid plane dimensions at shape ${geo.shape}`);
    }
    element = (
      <HalfSpaceCollider
        key={density ?? "khr"}
        {...props}
        args={[{ x: 0, y: scale.y < 0 ? -1 : 1, z: 0 }]}
      />
    );
  } else if (buffers)
    element = buffers.parts ? (
      <KhrDescCollider
        key={density ?? "khr"}
        {...props}
        build={() =>
          rapier.ColliderDesc.compound(
            buffers.parts!.map((p) => border > 0 ? new rapier.RoundConvexPolyhedron(p, null, border) : new rapier.ConvexPolyhedron(p, null)),
            buffers.parts!.map(() => ({ x: 0, y: 0, z: 0 })),
            buffers.parts!.map(() => ({ x: 0, y: 0, z: 0, w: 1 })),
          )
        }
      />
    ) : hasMeshRef && geo.convexHull && border > 0 ? (
      <RoundConvexHullCollider key={density ?? "khr"} {...props} args={[buffers.points, border]} />
    ) : hasMeshRef && geo.convexHull ? (
      <ConvexHullCollider key={density ?? "khr"} {...props} args={[buffers.points]} />
    ) : buffers.heightfield ? (
      <KhrDescCollider
        key={density ?? "khr"}
        {...props}
        offset={buffers.heightfield.center}
        build={() => {
          const hf = buffers.heightfield!;
          return rapier.ColliderDesc.heightfield(hf.nrows, hf.ncols, hf.heights, hf.scale);
        }}
      />
    ) : buffers.kind === "points" ? (
      voxelSize(geo.extras?.voxelSize, x, y, z) ? (
        <VoxelsCollider key={density ?? "khr"} {...props} args={[buffers.points, voxelSize(geo.extras?.voxelSize, x, y, z)!]} />
      ) : (
        skip("POINTS mesh collider needs extras.voxelSize (Parry Voxels)")
      )
    ) : buffers.kind === "lines" ? (
      buffers.indices.length === 2 ? (
        <SegmentCollider key={density ?? "khr"} {...props} args={segmentVerts(buffers)} />
      ) : (
        <PolylineCollider key={density ?? "khr"} {...props} args={[buffers.points, buffers.indices]} />
      )
    ) : buffers.indices.length === 3 ? (
      // A single-triangle mesh collider is a native Parry Triangle / RoundTriangle.
      border > 0 ? (
        <RoundTriangleCollider key={density ?? "khr"} {...props} args={[...triangleVerts(buffers), border]} />
      ) : (
        <TriangleCollider key={density ?? "khr"} {...props} args={triangleVerts(buffers)} />
      )
    ) : border > 0 ? (
      skip("borderRadius needs convexHull: true or a single triangle on a mesh collider (Parry has no rounded trimesh)")
    ) : (
      <TrimeshCollider
        key={density ?? "khr"}
        {...props}
        args={[buffers.points, buffers.indices, rapier.TriMeshFlags.FIX_INTERNAL_EDGES]}
      />
    );
  else if (!shape) return skip("missing shape " + geo.shape);
  else if (hullPoints)
    element =
      border > 0 ? (
        <RoundConvexHullCollider key={density ?? "khr"} {...props} args={[hullPoints, border]} />
      ) : (
        <ConvexHullCollider key={density ?? "khr"} {...props} args={[hullPoints]} />
      );
  else {
    switch (shape.type) {
      case "box": {
        const [w, h, dep] = shape.box?.size ?? [1, 1, 1];
        if (!(w > 0 && h > 0 && dep > 0)) return skip("invalid box dimensions");
        const [hx, hy, hz] = [(w * x) / 2, (h * y) / 2, (dep * z) / 2];
        if (border > 0) {
          if (!(border < Math.min(hx, hy, hz))) return skip("borderRadius must be smaller than every box half-extent");
          element = <RoundCuboidCollider key={density ?? "khr"} {...props} args={[hx - border, hy - border, hz - border, border]} />;
        } else element = <CuboidCollider key={density ?? "khr"} {...props} args={[hx, hy, hz]} />;
        break;
      }
      case "sphere": {
        const radius = shape.sphere?.radius ?? 0.5;
        if (!(radius > 0)) return skip("invalid sphere radius");
        element = <BallCollider key={density ?? "khr"} {...props} args={[radius * rScale]} />;
        break;
      }
      case "capsule": {
        const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = shape.capsule ?? {};
        if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
          return skip(`Invalid capsule dimensions at shape ${geo.shape}`);
        const half = (height * y) / 2;
        const flipY = scale.y < 0;
        const effTop = flipY ? radiusBottom : radiusTop;
        const effBottom = flipY ? radiusTop : radiusBottom;
        element =
          effTop === effBottom ? (
            <CapsuleCollider key={density ?? "khr"} {...props} args={[half, effTop * rScale]} />
          ) : (
            <TaperedCapsuleCollider
              key={density ?? "khr"}
              {...props}
              args={[half, effBottom * rScale, effTop * rScale]}
            />
          );
        break;
      }
      case "cylinder": {
        const { height = 0.5, radiusTop = 0.25, radiusBottom = 0.25 } = shape.cylinder ?? {};
        if (height <= 0 || radiusTop < 0 || radiusBottom < 0 || (radiusTop === 0 && radiusBottom === 0))
          return skip(`Invalid cylinder dimensions at shape ${geo.shape}`);
        const half = (height * y) / 2;
        const flipY = scale.y < 0;
        const effTop = flipY ? radiusBottom : radiusTop;
        const effBottom = flipY ? radiusTop : radiusBottom;
        if (border > 0 && effTop !== 0 && effTop !== effBottom) {
          return skip("borderRadius on a tapered cylinder is not supported (Parry has no round tapered cylinder)");
        }
        if (border > 0) {
          const rad = Math.max(effTop, effBottom) * rScale;
          if (!(border < half && border < rad)) return skip("borderRadius must be smaller than the half-height and radius");
          element =
            effTop === 0 ? (
              <RoundConeCollider key={density ?? "khr"} {...props} args={[half - border, rad - border, border]} />
            ) : (
              <RoundCylinderCollider key={density ?? "khr"} {...props} args={[half - border, rad - border, border]} />
            );
        } else if (effTop === 0) {
          element = <ConeCollider key={density ?? "khr"} {...props} args={[half, effBottom * rScale]} />;
        } else if (effTop === effBottom) {
          element = <CylinderCollider key={density ?? "khr"} {...props} args={[half, effTop * rScale]} />;
        } else {
          element = (
            <TaperedCylinderCollider
              key={density ?? "khr"}
              {...props}
              args={[half, effBottom * rScale, effTop * rScale]}
            />
          );
        }
        break;
      }
      default:
        return skip("Unknown implicit shape " + geo.shape);
    }
  }
  return compiledFilter && !inKhrScene ? (
    <>
      <KhrFilterHooks />
      {element}
    </>
  ) : (
    element
  );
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
  const { rapier } = useRapier();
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
        applyBodyMotion(rapier, bodyRef.current, motion, scale.clone().multiplyScalar(size), hasDensityOverride, fullOverride, applyInitialVelocity);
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
  }, [asset, instance, fixed, density, rapier]);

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

  const hasAnyFilter = useMemo(
    () => instance.bodies.some((b) => b.colliders.some((c) => c.data.collisionFilter !== undefined)),
    [instance],
  );

  return (
    <KhrSceneFilterContext.Provider value={hasAnyFilter}>
      <group {...props} ref={ref} dispose={null}>
        {hasAnyFilter && <KhrFilterHooks />}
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
            <KhrBodyContext.Provider value={bodyRef as RefObject<RapierRigidBody | null>}>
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
            </KhrBodyContext.Provider>
          </RigidBody>
        );
      })}
      {instance.joints.map((link) => (
        <KhrJoint key={instance.scene.uuid + link.index} link={link} mountedScene={instance.scene} warn={instance.warn} />
      ))}
      </group>
    </KhrSceneFilterContext.Provider>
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
  const asset = useMemo(
    () =>
      (gltf.userData?.khr as KhrParsedAsset | undefined) ??
      readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf, src),
    [gltf, src],
  );
  return <KhrScene {...props} asset={asset} />;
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

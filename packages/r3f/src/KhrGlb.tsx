import { useCallback, useEffect, useMemo, useRef, type RefObject } from "react";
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
import { Quaternion, Skeleton, SkinnedMesh, Vector3 } from "three";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import {
  decomposeTaperedCapsule,
  extractColliderBuffers,
  nearEqualScale,
  readScene,
  roundHull,
  roundHullMassProperties,
  scalePrincipalInertia,
} from "@khr3/core";
import type {
  KhrColliderProps,
  KhrCollisionFilter,
  KhrGlbProps,
  KhrJointProps,
  KhrMotion,
  KhrSceneProps,
} from "./types.js";

const rules = { average: Rule.Average, minimum: Rule.Min, maximum: Rule.Max, multiply: Rule.Multiply };
const systems = new WeakMap<RAPIER.World, Map<string, number>>();
const allGroups = Array.from({ length: 16 }, (_, i) => i);
const DEFAULT_UNNAMED_GROUP = 0;
const MAX_NAMED_SYSTEMS = allGroups.length - 1;
const defaultCollisionGroups = interactionGroups([DEFAULT_UNNAMED_GROUP], allGroups);
const TRIMESH_FIX_INTERNAL_EDGES = 144;
const IDENTITY_QUAT = { x: 0, y: 0, z: 0, w: 1 } as const;
const ZERO_VEC = { x: 0, y: 0, z: 0 } as const;
const _vec = new Vector3();
const _center = new Vector3();
const _inertia = new Vector3();
const _quat = new Quaternion();
const _frame = new Quaternion();

interface ColliderBaseline {
  readonly mass: number;
  readonly com: Vector3;
  readonly inertia: Vector3;
  readonly frame: Quaternion;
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
  baselines: WeakMap<RapierRigidBody, ColliderBaseline>,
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
  if (hasDensityOverride) {
    return;
  }
  const hasExplicitFrame = Boolean(motion.centerOfMass || motion.inertiaDiagonal || motion.inertiaOrientation);
  if (motion.mass === undefined && !hasExplicitFrame) {
    return;
  }

  const colliderMass = body.mass();
  const colliderInertia = body.principalInertia();
  if (!declarativeZeroDensity && (colliderMass > 0 || colliderInertia.x > 0 || colliderInertia.y > 0 || colliderInertia.z > 0)) {
    const lc = body.localCom();
    const lf = body.principalInertiaLocalFrame();
    baselines.set(body, {
      mass: colliderMass,
      com: new Vector3(lc.x, lc.y, lc.z),
      inertia: new Vector3(colliderInertia.x, colliderInertia.y, colliderInertia.z),
      frame: new Quaternion(lf.x, lf.y, lf.z, lf.w),
    });
  }

  // Uniform mass-only specification: scale Rapier's native collider-derived mass & inertia without zeroing colliders.
  if (motion.mass !== undefined && motion.mass > 0 && !hasExplicitFrame) {
    const baseMass = baselines.get(body)?.mass ?? colliderMass;
    if (baseMass > 0) {
      body.setAdditionalMass(motion.mass - baseMass, wakeUp);
    } else {
      body.setAdditionalMassProperties(motion.mass, ZERO_VEC, ZERO_VEC, IDENTITY_QUAT, wakeUp);
    }
    body.recomputeMassPropertiesFromColliders();
    return;
  }

  const base = baselines.get(body);
  const original = base?.mass ?? colliderMass;
  const mass = motion.mass ?? original;
  if (!(mass >= 0)) return;
  if (mass === 0 && motion.mass === undefined && !motion.inertiaDiagonal) return;
  const ratio = motion.mass !== undefined && motion.mass > 0 && original > 0 ? motion.mass / original : 1;

  if (motion.centerOfMass) {
    _center.set(...motion.centerOfMass).multiply(scale);
  } else if (base) {
    _center.copy(base.com);
  } else {
    const prevCom = body.localCom();
    _center.set(prevCom.x, prevCom.y, prevCom.z);
  }

  if (base) {
    _frame.copy(base.frame);
  } else {
    const baseFrame = body.principalInertiaLocalFrame();
    _frame.set(baseFrame.x, baseFrame.y, baseFrame.z, baseFrame.w);
  }

  const sx = Number.isFinite(scale.x) && scale.x !== 0 ? Math.abs(scale.x) : 1;
  const sy = Number.isFinite(scale.y) && scale.y !== 0 ? Math.abs(scale.y) : 1;
  const sz = Number.isFinite(scale.z) && scale.z !== 0 ? Math.abs(scale.z) : 1;

  let hasCustomOrientation = false;
  if (motion.inertiaOrientation) {
    _quat.set(...motion.inertiaOrientation);
    if (_quat.lengthSq() > 1e-12) {
      _quat.normalize();
      hasCustomOrientation = true;
    }
  }

  if (motion.inertiaDiagonal) {
    if (hasCustomOrientation) {
      _frame.copy(_quat);
    } else {
      _frame.set(0, 0, 0, 1);
    }
    const [ix, iy, iz] = motion.inertiaDiagonal;
    scalePrincipalInertia(ix, iy, iz, sx * sx, sy * sy, sz * sz, _frame, _inertia);
  } else {
    if (hasCustomOrientation) {
      _frame.copy(_quat);
    }
    const bi = base?.inertia ?? colliderInertia;
    _inertia.set(bi.x * ratio, bi.y * ratio, bi.z * ratio);
  }

  if (!declarativeZeroDensity) {
    for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
  }
  body.setAdditionalMassProperties(mass, _center, _inertia, _frame, wakeUp);
  body.recomputeMassPropertiesFromColliders();
}

export function KhrJoint({ link, firstRef, secondRef, warn }: KhrJointProps): null {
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
        if (drive.maxForce !== undefined && Number.isFinite(drive.maxForce)) {
          warn?.(
            `Joint ${link.index}: skipped motor drive with finite maxForce (${drive.maxForce}) — unsupported in Rapier 0.19`,
          );
          continue;
        }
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
  }, [link, rapier, ref, bounds, contacts, drives, warn]);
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
        return { points: roundHull(spec, scale), mp: roundHullMassProperties(spec, scale.x, scale.y, scale.z) };
      }
    }
    return undefined;
  }, [shape, scale, taperedCapsule, circular, uniform, x, y, z]);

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

  const d = density ?? 1;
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
        args={[buffers.points, buffers.indices, TRIMESH_FIX_INTERNAL_EDGES] as unknown as [Float32Array, Uint32Array]}
      />
    );
  if (!shape) return skip("missing shape " + geo.shape);
  if (taperedCapsule) {
    const offsetPos = (dy: number): [number, number, number] =>
      position.clone().add(new Vector3(0, dy, 0).applyQuaternion(quaternion)).toArray() as [number, number, number];
    const mp = taperedCapsule.massProps;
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
          {...baseProps}
          {...(sensor
            ? { density: 0 }
            : {
                massProperties: {
                  mass: mp.volume * d,
                  centerOfMass: { x: 0, y: mp.centerY - taperedCapsule.ball.y, z: 0 },
                  principalAngularInertia: { x: mp.ixx * d, y: mp.iyy * d, z: mp.ixx * d },
                  angularInertiaLocalFrame: IDENTITY_QUAT,
                },
              })}
          position={offsetPos(taperedCapsule.ball.y)}
          args={[taperedCapsule.ball.radius]}
        />
        {taperedCapsule.cone.borderRadius > 0 ? (
          <RoundConeCollider
            key={`cone:${density ?? "khr"}`}
            {...baseProps}
            density={0}
            position={offsetPos(taperedCapsule.cone.y)}
            quaternion={coneQuat}
            args={[taperedCapsule.cone.halfHeight, taperedCapsule.cone.baseRadius, taperedCapsule.cone.borderRadius]}
          />
        ) : (
          <ConeCollider
            key={`cone:${density ?? "khr"}`}
            {...baseProps}
            density={0}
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
        key={density ?? "khr"}
        {...baseProps}
        {...(sensor
          ? { density: 0 }
          : {
              massProperties: {
                mass: hullFallback.mp.volume * d,
                centerOfMass: { x: 0, y: hullFallback.mp.centerY, z: 0 },
                principalAngularInertia: {
                  x: hullFallback.mp.ixx * d,
                  y: hullFallback.mp.iyy * d,
                  z: hullFallback.mp.izz * d,
                },
                angularInertiaLocalFrame: IDENTITY_QUAT,
              },
            })}
        args={[hullFallback.points]}
      />
    );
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
  const baselinesRef = useRef<WeakMap<RapierRigidBody, ColliderBaseline>>(new WeakMap());
  const initializedVelocitiesRef = useRef<WeakSet<RapierRigidBody>>(new WeakSet());
  const prevDensityRef = useRef<number | undefined>(density);
  if (prevDensityRef.current !== density) {
    prevDensityRef.current = density;
    baselinesRef.current = new WeakMap();
  }
  useEffect(() => {
    if (fixed) return;
    const hasDensityOverride = density !== undefined;
    const baselines = baselinesRef.current;
    const initialized = initializedVelocitiesRef.current;
    for (const { ref: bodyRef, motion, scale } of asset.bodies) {
      if (!motion || !bodyRef.current) continue;
      const fullOverride = hasFullMotionOverride(motion, fixed, density);
      const applyInitialVelocity = !initialized.has(bodyRef.current);
      if (applyInitialVelocity) initialized.add(bodyRef.current);
      applyBodyMotion(bodyRef.current, motion, scale, hasDensityOverride, fullOverride, baselines, applyInitialVelocity);
    }
  }, [asset, fixed, density]);
  useEffect(() => {
    onAsset?.(asset);
  }, [asset, onAsset]);
  useEffect(() => {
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
  }, [asset]);
  return (
    <group {...props} ref={ref} dispose={null}>
      <primitive object={asset.scene} />
      {asset.bodies.map(({ object, motion, position, rotation, colliders, ref: bodyRef }) => {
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
                asset={asset}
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
      {asset.joints.map((link) => (
        <KhrJoint key={asset.scene.uuid + link.index} link={link} warn={asset.warn} />
      ))}
    </group>
  );
}

export function KhrGlb({ src, extendLoader, ...props }: KhrGlbProps) {
  const gltf = useLoader(GLTFLoader, src, extendLoader);
  const asset = useMemo(() => readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf, src), [gltf, src]);
  return <KhrScene {...props} asset={asset} />;
}

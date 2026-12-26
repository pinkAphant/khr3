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
import { Matrix4, Quaternion, Skeleton, SkinnedMesh, Vector3 } from "three";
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
const _priorCom = new Vector3();
const _priorInertia = new Vector3();
const _quat = new Quaternion();
const _frame = new Quaternion();
const _priorFrame = new Quaternion();
const _rotMat4 = new Matrix4();

function scalePrincipalInertia(
  ix: number,
  iy: number,
  iz: number,
  sx2: number,
  sy2: number,
  sz2: number,
  frame: Quaternion,
  outInertia: Vector3,
): void {
  const mx = Math.max(0, 0.5 * (iy + iz - ix));
  const my = Math.max(0, 0.5 * (iz + ix - iy));
  const mz = Math.max(0, 0.5 * (ix + iy - iz));
  if (Math.abs(sx2 - sy2) <= 1e-12 * (sx2 + sy2) && Math.abs(sx2 - sz2) <= 1e-12 * (sx2 + sz2)) {
    const s2 = (sx2 + sy2 + sz2) / 3;
    outInertia.set((my + mz) * s2, (mz + mx) * s2, (mx + my) * s2);
    return;
  }
  _rotMat4.makeRotationFromQuaternion(frame);
  const e = _rotMat4.elements;
  // Columns of R in Three.js column-major Matrix4: c0=(e0,e1,e2), c1=(e4,e5,e6), c2=(e8,e9,e10)
  const r00 = e[0], r10 = e[1], r20 = e[2];
  const r01 = e[4], r11 = e[5], r21 = e[6];
  const r02 = e[8], r12 = e[9], r22 = e[10];
  // Scaled second-moment covariance Sigma' = S * R * diag(mx, my, mz) * R^T * S^T
  const s00 = sx2 * (mx * r00 * r00 + my * r01 * r01 + mz * r02 * r02);
  const s11 = sy2 * (mx * r10 * r10 + my * r11 * r11 + mz * r12 * r12);
  const s22 = sz2 * (mx * r20 * r20 + my * r21 * r21 + mz * r22 * r22);
  const sxy = Math.sqrt(sx2 * sy2);
  const sxz = Math.sqrt(sx2 * sz2);
  const syz = Math.sqrt(sy2 * sz2);
  const s01 = sxy * (mx * r00 * r10 + my * r01 * r11 + mz * r02 * r12);
  const s02 = sxz * (mx * r00 * r20 + my * r01 * r21 + mz * r02 * r22);
  const s12 = syz * (mx * r10 * r20 + my * r11 * r21 + mz * r12 * r22);
  // Inertia tensor I' = tr(Sigma') * I_3 - Sigma'
  let a00 = s11 + s22, a11 = s00 + s22, a22 = s00 + s11;
  let a01 = -s01, a02 = -s02, a12 = -s12;
  const trace = a00 + a11 + a22;
  if (Math.abs(a01) + Math.abs(a02) + Math.abs(a12) <= 1e-15 * Math.max(1, trace)) {
    frame.set(0, 0, 0, 1);
    outInertia.set(Math.max(0, a00), Math.max(0, a11), Math.max(0, a22));
    return;
  }
  // Exact 3x3 symmetric Jacobi eigensolver accumulating V in SO(3)
  let v00 = 1, v01 = 0, v02 = 0;
  let v10 = 0, v11 = 1, v12 = 0;
  let v20 = 0, v21 = 0, v22 = 1;
  const tol = 1e-15 * Math.max(1, trace);
  for (let sweep = 0; sweep < 10; sweep++) {
    if (Math.abs(a01) + Math.abs(a02) + Math.abs(a12) <= tol) break;
    // (0, 1)
    if (Math.abs(a01) > tol * 0.1) {
      const tau = (a11 - a00) / (2 * a01);
      const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
      const c = 1 / Math.hypot(1, t);
      const s = t * c;
      const n00 = a00 - t * a01, n11 = a11 + t * a01;
      const n02 = c * a02 - s * a12, n12 = s * a02 + c * a12;
      a00 = n00; a11 = n11; a01 = 0; a02 = n02; a12 = n12;
      let t0 = c * v00 - s * v01, t1 = s * v00 + c * v01; v00 = t0; v01 = t1;
      t0 = c * v10 - s * v11; t1 = s * v10 + c * v11; v10 = t0; v11 = t1;
      t0 = c * v20 - s * v21; t1 = s * v20 + c * v21; v20 = t0; v21 = t1;
    }
    // (0, 2)
    if (Math.abs(a02) > tol * 0.1) {
      const tau = (a22 - a00) / (2 * a02);
      const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
      const c = 1 / Math.hypot(1, t);
      const s = t * c;
      const n00 = a00 - t * a02, n22 = a22 + t * a02;
      const n01 = c * a01 - s * a12, n12 = s * a01 + c * a12;
      a00 = n00; a22 = n22; a02 = 0; a01 = n01; a12 = n12;
      let t0 = c * v00 - s * v02, t2 = s * v00 + c * v02; v00 = t0; v02 = t2;
      t0 = c * v10 - s * v12; t2 = s * v10 + c * v12; v10 = t0; v12 = t2;
      t0 = c * v20 - s * v22; t2 = s * v20 + c * v22; v20 = t0; v22 = t2;
    }
    // (1, 2)
    if (Math.abs(a12) > tol * 0.1) {
      const tau = (a22 - a11) / (2 * a12);
      const t = tau >= 0 ? 1 / (tau + Math.hypot(1, tau)) : -1 / (-tau + Math.hypot(1, tau));
      const c = 1 / Math.hypot(1, t);
      const s = t * c;
      const n11 = a11 - t * a12, n22 = a22 + t * a12;
      const n01 = c * a01 - s * a02, n02 = s * a01 + c * a02;
      a11 = n11; a22 = n22; a12 = 0; a01 = n01; a02 = n02;
      let t1 = c * v01 - s * v02, t2 = s * v01 + c * v02; v01 = t1; v02 = t2;
      t1 = c * v11 - s * v12; t2 = s * v11 + c * v12; v11 = t1; v12 = t2;
      t1 = c * v21 - s * v22; t2 = s * v21 + c * v22; v21 = t1; v22 = t2;
    }
  }
  _rotMat4.set(
    v00, v01, v02, 0,
    v10, v11, v12, 0,
    v20, v21, v22, 0,
    0, 0, 0, 1,
  );
  frame.setFromRotationMatrix(_rotMat4).normalize();
  outInertia.set(Math.max(0, a00), Math.max(0, a11), Math.max(0, a22));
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

function applyBodyMotion(body: RapierRigidBody, motion: KhrMotion, scale: Vector3, hasDensityOverride: boolean): boolean {
  const wakeUp = Boolean(motion.linearVelocity || motion.angularVelocity);
  if (wakeUp) {
    const rot = body.rotation();
    _quat.set(rot.x, rot.y, rot.z, rot.w);
    if (motion.linearVelocity) body.setLinvel(_vec.set(...motion.linearVelocity).applyQuaternion(_quat), true);
    if (motion.angularVelocity) body.setAngvel(_vec.set(...motion.angularVelocity).applyQuaternion(_quat), true);
  }
  if (motion.isKinematic) return false;
  if (motion.mass === 0) {
    body.lockTranslations(true, wakeUp);
  }
  const priorMass = body.mass();
  const pc = body.localCom();
  _priorCom.set(pc.x, pc.y, pc.z);
  const pf = body.principalInertiaLocalFrame();
  _priorFrame.set(pf.x, pf.y, pf.z, pf.w);
  const pi = body.principalInertia();
  _priorInertia.set(pi.x, pi.y, pi.z);

  body.setAdditionalMassProperties(0, ZERO_VEC, ZERO_VEC, IDENTITY_QUAT, false);
  body.recomputeMassPropertiesFromColliders();
  if (hasDensityOverride) {
    return false;
  }
  if (motion.mass === undefined && !motion.centerOfMass && !motion.inertiaDiagonal && !motion.inertiaOrientation) {
    return false;
  }
  const colliderMass = body.mass();
  const colliderInertia = body.principalInertia();
  const reusePrior =
    colliderMass === 0 &&
    colliderInertia.x === 0 &&
    colliderInertia.y === 0 &&
    colliderInertia.z === 0 &&
    (priorMass > 0 || _priorInertia.lengthSq() > 0);
  const original = reusePrior ? priorMass : colliderMass;
  const mass = motion.mass ?? original;
  if (!(mass >= 0)) return false;
  if (mass === 0 && motion.mass === undefined && !motion.inertiaDiagonal) return false;
  const ratio = motion.mass !== undefined && motion.mass > 0 && original > 0 ? motion.mass / original : 1;
  if (motion.centerOfMass) {
    _center.set(...motion.centerOfMass).multiply(scale);
  } else if (reusePrior) {
    _center.copy(_priorCom);
  } else {
    const prevCom = body.localCom();
    _center.set(prevCom.x, prevCom.y, prevCom.z);
  }
  if (reusePrior) {
    _frame.copy(_priorFrame);
  } else {
    const baseFrame = body.principalInertiaLocalFrame();
    _frame.set(baseFrame.x, baseFrame.y, baseFrame.z, baseFrame.w);
  }
  if (motion.inertiaOrientation) {
    _quat.set(...motion.inertiaOrientation);
    if (_quat.lengthSq() > 1e-12) _frame.copy(_quat.normalize());
  } else if (motion.inertiaDiagonal) {
    _frame.set(0, 0, 0, 1);
  }
  if (motion.inertiaDiagonal) {
    const [ix, iy, iz] = motion.inertiaDiagonal;
    const sx2 = Number.isFinite(scale.x) && scale.x !== 0 ? scale.x * scale.x : 1;
    const sy2 = Number.isFinite(scale.y) && scale.y !== 0 ? scale.y * scale.y : 1;
    const sz2 = Number.isFinite(scale.z) && scale.z !== 0 ? scale.z * scale.z : 1;
    scalePrincipalInertia(ix, iy, iz, sx2, sy2, sz2, _frame, _inertia);
  } else if (reusePrior) {
    _inertia.copy(_priorInertia).multiplyScalar(ratio);
  } else {
    _inertia.set(colliderInertia.x * ratio, colliderInertia.y * ratio, colliderInertia.z * ratio);
  }
  for (let i = 0; i < body.numColliders(); i++) body.collider(i).setDensity(0);
  body.setAdditionalMassProperties(mass, _center, _inertia, _frame, wakeUp);
  body.recomputeMassPropertiesFromColliders();
  return true;
}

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
  });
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
        return { points: roundHull(spec, scale), mp: roundHullMassProperties(spec, x, y, z) };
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
  const overriddenBodiesRef = useRef<Set<RapierRigidBody>>(new Set());
  useEffect(() => {
    const overridden = overriddenBodiesRef.current;
    overridden.clear();
    if (fixed) return;
    const hasDensityOverride = density !== undefined;
    for (const { ref: bodyRef, motion, scale } of asset.bodies) {
      if (!motion || !bodyRef.current) continue;
      if (applyBodyMotion(bodyRef.current, motion, scale, hasDensityOverride)) {
        overridden.add(bodyRef.current);
      }
    }
    return () => {
      overridden.clear();
    };
  }, [asset, fixed, density]);
  useEffect(() => {
    for (const body of overriddenBodiesRef.current) {
      let dirty = false;
      for (let i = 0; i < body.numColliders(); i++) {
        const col = body.collider(i);
        if (col.mass() !== 0) {
          col.setDensity(0);
          dirty = true;
        }
      }
      if (dirty) body.recomputeMassPropertiesFromColliders();
    }
  });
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
      {asset.bodies.map(({ object, motion, position, rotation, colliders, ref: bodyRef }) => (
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
        >
          {motion && <primitive object={object} />}
          {colliders.map((item, i) => (
            <KhrCollider
              key={`${item.index}:${item.sensor ? "s" : "c"}:${i}`}
              item={item}
              asset={asset}
              density={density}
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

export function KhrGlb({ src, extendLoader, ...props }: KhrGlbProps) {
  const gltf = useLoader(GLTFLoader, src, extendLoader);
  const asset = useMemo(() => readScene<RapierRigidBody, RAPIER.ImpulseJoint>(gltf, src), [gltf, src]);
  return <KhrScene {...props} asset={asset} />;
}

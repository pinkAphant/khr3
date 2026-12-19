import * as THREE from 'three';
import { measureJointBounds, measureJointAxisBounds, nearScalar, finiteNumberArray, validateExpectedPayload, extractGlbJsonManifest, parseRawGlbJsonDocument, validateRawGlbJointReferences, type LocalJointBounds } from "@khr3/cad";
import { exportJointKind, type KhrColliderSpec } from "@khr3/cad/khr";
import { solveWheelLoads, type EcctrlWheelTag, type KolmoAssetBundle, type KolmoSocketPose } from "./bundle.js";
import { type VehicleExportNode } from "./vehicleGlb.js";
import type { CarConfigType } from "./ecctrlTypes.js";
/** Builds a canonical `CarConfigType` ground-vehicle tune from engine horsepower and optional overrides. */
export function buildEcctrlVehicleTune(
  engineHp: number,
  overrides?: Partial<CarConfigType>,
): Partial<CarConfigType> {
  return {
    controlMode: 'VELOCITY',
    engineHorsepower: Math.max(90, Math.round(engineHp)),
    engineMaxRPM: 6500,
    gearRatios: [3.55, 2.18, 1.42, 1.0, 0.82],
    finalDriveRatio: 3.42,
    transmissionMode: 'auto',
    shiftUpRPM: 5600,
    shiftDownRPM: 2300,
    shiftCooldown: 0.32,
    steerRate: Math.round(Math.PI * 2.2 * 1000) / 1000,
    maxSteerAngle: Math.round((Math.PI / 5.5) * 1000) / 1000,
    reverseTorqueScale: 1,
    reverseRPMScale: 0.45,
    ...overrides,
  };
}

export interface VehicleChassisColliderBox {
  name?: string;
  size: readonly [number, number, number];
  center: readonly [number, number, number];
  rotation?: readonly [number, number, number];
}

export interface VehicleJointInput {
  nodeName: string;
  connectedNodeName: string;
  kind: 'fixed' | 'revolute' | 'prismatic';
  axis: [number, number, number];
  limits: [number, number];
  stiffness: number;
  damping: number;
  driveMode?: 'acceleration' | 'force';
  massKg: number;
  role: string;
  breakawayImpulseNs: number;
  colliderSize?: [number, number, number];
}

export interface VehicleWheelInput {
  name: string;
  position: [number, number, number];
  radius: number;
  width: number;
  steer: boolean;
  steerInvert?: boolean;
  drive: boolean;
  brake: boolean;
  travel: number;
  driveTorqueWeight?: number;
  tireGripFactor?: number;
}

const SOCKET_PREFIX_RE = /^(?:socket|ik)_(.+)$/i;

/** Socket poses are in asset coordinates, even when the asset is mounted in a scene. */
export function collectCanonicalSockets(
  root: THREE.Object3D,
  defaultParentPartName: string | null = null,
  bodies?: ReadonlySet<THREE.Object3D>,
) {
  root.updateWorldMatrix(true, true);
  const inverse = root.matrixWorld.clone().invert();
  const sockets: Record<string, [number, number, number]> = Object.create(null);
  const socketPoses: Record<string, KolmoSocketPose> = Object.create(null);
  const relative = new THREE.Matrix4();
  const p = new THREE.Vector3(), q = new THREE.Quaternion(), scale = new THREE.Vector3();
  root.traverse((obj) => {
    if (obj === root) return;
    const short = SOCKET_PREFIX_RE.exec(obj.name)?.[1];
    const id = typeof obj.userData.socketId === 'string' ? obj.userData.socketId : '';
    if (!short && !id && !obj.userData.isIkAnchor) return;
    relative.multiplyMatrices(inverse, obj.matrixWorld).decompose(p, q, scale);
    const position: [number, number, number] = p.toArray();
    const quaternion: [number, number, number, number] = q.normalize().toArray();
    let owner = obj.parent;
    if (bodies) {
      while (owner && owner !== root && !bodies.has(owner)) owner = owner.parent;
      if (owner && !bodies.has(owner)) owner = null;
    }
    const parentPartName = bodies ? owner?.name || defaultParentPartName :
      defaultParentPartName ?? (owner !== root && owner?.name || null);
    for (const name of [obj.name, short, id]) {
      if (!name) continue;
      sockets[name] = position;
      socketPoses[name] = { name, position, quaternion, parentPartName };
    }
  });
  return { sockets, socketPoses };
}

export function normalizeJointAxis(axis: readonly [number, number, number]): {
  primary: 0 | 1 | 2;
  unit: [number, number, number];
} {
  const len = Math.hypot(axis[0], axis[1], axis[2]) || 1;
  const ux = axis[0] / len;
  const uy = axis[1] / len;
  const uz = axis[2] / len;
  const ax = Math.abs(ux);
  const ay = Math.abs(uy);
  const az = Math.abs(uz);
  const primary: 0 | 1 | 2 = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
  return { primary, unit: [ux, uy, uz] };
}

/** Clone a rig once per asset, keeping material and geometry sharing within the instance. */
export function prepareVehicleRig(root: THREE.Group, consume: boolean) {
  const scene = consume ? root : root.clone(true);
  if (!consume) cloneSceneMaterials(scene, { cloneGeometries: true });
  scene.updateMatrixWorld(true);
  const objByName = new Map<string, THREE.Object3D>();
  scene.traverse(obj => {
    if (obj.name && !objByName.has(obj.name)) objByName.set(obj.name, obj);
    if (obj instanceof THREE.SpotLight && obj.userData.kolmoHeadlight) {
      const target = obj.children.find(child => child.name === obj.target.name);
      if (target) obj.target = target;
    }
  });
  const chassisTarget = objByName.get('Chassis') ?? scene;
  if (!chassisTarget.name) chassisTarget.name = 'Chassis';
  return { scene, objByName, chassisTarget };
}

/**
 * Deduplicated deep clone of every `BufferGeometry` and `Material` on meshes under `root`
 * so export sanitization or disposal never mutates or frees caller-owned live GPU resources.
 */
export function cloneSceneMaterials(
  root: THREE.Object3D,
  opts?: { cloneGeometries?: boolean },
): { geometries: THREE.BufferGeometry[]; materials: THREE.Material[] } {
  const cloneGeos = opts?.cloneGeometries ?? false;
  const geoMap = new Map<THREE.BufferGeometry, THREE.BufferGeometry>();
  const matMap = new Map<THREE.Material, THREE.Material>();
  root.traverse((obj) => {
    if (!(obj instanceof THREE.Mesh)) return;
    if (cloneGeos && obj.geometry instanceof THREE.BufferGeometry) {
      let gHit = geoMap.get(obj.geometry);
      if (!gHit) {
        gHit = obj.geometry.clone();
        geoMap.set(obj.geometry, gHit);
      }
      obj.geometry = gHit;
    }
    const cloneMat = (m: THREE.Material): THREE.Material => {
      let mHit = matMap.get(m);
      if (!mHit) {
        mHit = m.clone();
        matMap.set(m, mHit);
      }
      return mHit;
    };
    if (Array.isArray(obj.material)) {
      obj.material = obj.material.map((m) => (m ? cloneMat(m) : m));
    } else if (obj.material) {
      obj.material = cloneMat(obj.material);
    }
  });
  return {
    geometries: [...geoMap.values()],
    materials: [...matMap.values()],
  };
}

export interface VehicleThrusterInput {
  name: string;
  maxThrust: number;
  maxGimbalAngle?: number;
  torqueRatio?: number;
  invertThrust?: boolean;
  invertTorque?: boolean;
  spinVisual?: boolean;
  boostMultiplier?: number;
  idleSpin?: number;
}

export interface BuildVehicleKhrSpecsOptions {
  root: THREE.Object3D;
  chassisName: string;
  chassisMassKg: number;
  totalMassKg: number;
  centerOfMass: [number, number, number];
  joints: readonly VehicleJointInput[];
  jointBounds: ReadonlyMap<string, LocalJointBounds>;
  wheels: ReadonlyMap<string, VehicleWheelInput>;
  thrusters: ReadonlyMap<string, VehicleThrusterInput>;
  maxSteerAngle?: number;
  chassisColliders?: readonly VehicleChassisColliderBox[];
  ownedPieceMeshes?: (body: THREE.Object3D, isBodyBoundary: (o: THREE.Object3D) => boolean) => THREE.Mesh[];
  includeRollingResistance?: boolean;
  emitThrusterForce?: boolean;
  colliderProps?: { friction: number; restitution: number };
}

const tempColliderNodesByRoot = new WeakMap<THREE.Object3D, THREE.Object3D[]>();

/** Removes any temporary `*_Col` nodes attached under `root` by `buildKhrSpecsForVehicle`. */
export function cleanupKhrSpecTempNodes(root: THREE.Object3D): void {
  const prev = tempColliderNodesByRoot.get(root);
  if (!prev) return;
  for (const node of prev) {
    node.parent?.remove(node);
  }
  tempColliderNodesByRoot.delete(root);
}

/**
 * Shared KHR physics node spec builder for ground cars and aircraft/drones.
 * Supports either explicit box colliders (`chassisColliders`) or per-piece `convexHull` meshes (`ownedPieceMeshes`).
 * Omits explicit `centerOfMass` / `inertiaDiagonal` / `inertiaOrientation` on `motion` so Rapier WASM computes
 * exact inertia tensors natively from colliders.
 */
export function buildKhrSpecsForVehicle(opts: BuildVehicleKhrSpecsOptions): VehicleExportNode[] {
  const {
    root,
    chassisName,
    chassisMassKg,
    totalMassKg,
    joints,
    jointBounds,
    wheels,
    thrusters,
    maxSteerAngle,
  } = opts;
  const colProps = opts.colliderProps ?? { friction: 0.6, restitution: 0.08 };

  // Remove any previously attached temporary collider nodes so repeated calls never accumulate duplicates.
  cleanupKhrSpecTempNodes(root);
  const addedTempNodes: THREE.Object3D[] = [];

  let chassisObj: THREE.Object3D | null = null;
  const objByName = new Map<string, THREE.Object3D>();
  root.traverse((obj) => {
    if (obj.name && !objByName.has(obj.name)) objByName.set(obj.name, obj);
    if (obj.name === chassisName && !chassisObj) chassisObj = obj;
  });
  const chassisTarget: THREE.Object3D = chassisObj ?? root;
  if (!chassisTarget.name) chassisTarget.name = chassisName;

  const claimed = new Set<string>([chassisTarget.name]);
  const specs: VehicleExportNode[] = [
    {
      nodeName: chassisTarget.name,
      motion: { mass: chassisMassKg },
      extras: { role: 'chassis' },
    },
  ];

  const bodyNames = new Set([chassisTarget.name, ...joints.map((j) => j.nodeName), ...wheels.keys(), ...thrusters.keys()]);
  const pieceSpecs = (body: THREE.Object3D): VehicleExportNode[] => {
    if (!opts.ownedPieceMeshes) return [];
    return opts.ownedPieceMeshes(body, (o) => bodyNames.has(o.name)).map((mesh) => {
      let name = mesh.name || `${body.name}_Piece`;
      for (let n = 2; claimed.has(name) || (objByName.get(name) ?? mesh) !== mesh; n++) {
        name = `${mesh.name || `${body.name}_Piece`}_${n}`;
      }
      mesh.name = name;
      claimed.add(name);
      return { nodeName: name, collider: { meshNodeName: name, convexHull: true, ...colProps } };
    });
  };

  if (opts.chassisColliders) {
    for (let i = 0; i < opts.chassisColliders.length; i++) {
      const col = opts.chassisColliders[i]!;
      let colName = col.name || `${chassisTarget.name}_Col_${i}`;
      while (claimed.has(colName) || objByName.has(colName)) colName += `_${i}`;
      claimed.add(colName);
      const colNode = new THREE.Object3D();
      colNode.name = colName;
      colNode.position.set(col.center[0], col.center[1], col.center[2]);
      if (col.rotation) colNode.rotation.set(col.rotation[0], col.rotation[1], col.rotation[2]);
      chassisTarget.add(colNode);
      addedTempNodes.push(colNode);
      specs.push({ nodeName: colName, collider: { shape: { type: 'box', size: [col.size[0], col.size[1], col.size[2]] }, ...colProps } });
    }
  } else {
    specs.push(...pieceSpecs(chassisTarget));
  }

  for (const j of joints) {
    const jObj = objByName.get(j.nodeName);
    if (!jObj || claimed.has(j.nodeName)) continue;
    claimed.add(j.nodeName);

    const bounds = jointBounds.get(j.nodeName);
    const center = bounds?.center ?? [0, 0, 0];
    const jointSpec: NonNullable<VehicleExportNode['joint']> =
      j.kind === 'fixed'
        ? { connectedNodeName: j.connectedNodeName, kind: 'fixed' }
        : {
            connectedNodeName: j.connectedNodeName,
            kind: j.kind,
            axis: j.axis,
            limits: j.limits,
            drive: {
              mode: j.driveMode ?? 'acceleration',
              positionTarget: 0,
              velocityTarget: 0,
              stiffness: j.stiffness,
              damping: j.damping,
            },
          };

    if (opts.ownedPieceMeshes) {
      const pieces = pieceSpecs(jObj);
      if (!pieces.length) continue;
      specs.push(
        {
          nodeName: j.nodeName,
          motion: { mass: j.massKg },
          joint: jointSpec,
          extras: {
            role: j.role,
            ...(j.breakawayImpulseNs > 0 ? { breakaway: { breakImpulseNs: j.breakawayImpulseNs } } : {}),
          },
        },
        ...pieces,
      );
    } else {
      const size = j.colliderSize ?? bounds?.size;
      if (!size) continue;
      let colName = `${j.nodeName}_Col`;
      for (let n = 2; claimed.has(colName) || objByName.has(colName); n++) {
        colName = `${j.nodeName}_Col_${n}`;
      }
      const colNode = new THREE.Object3D();
      colNode.name = colName;
      colNode.position.set(center[0], center[1], center[2]);
      jObj.add(colNode);
      addedTempNodes.push(colNode);
      claimed.add(colName);
      specs.push(
        {
          nodeName: j.nodeName,
          motion: { mass: j.massKg },
          joint: jointSpec,
          extras: {
            role: j.role,
            ...(j.breakawayImpulseNs > 0 ? { breakaway: { breakImpulseNs: j.breakawayImpulseNs } } : {}),
          },
        },
        { nodeName: colName, collider: { shape: { type: 'box', size }, ...colProps } },
      );
    }
  }

  if (addedTempNodes.length > 0) {
    tempColliderNodesByRoot.set(root, addedTempNodes);
  }

  const activeWheelTags: EcctrlWheelTag[] = [];
  for (const [name, wheel] of wheels) {
    const wObj = objByName.get(name);
    if (!wObj || claimed.has(name)) continue;
    claimed.add(name);
    activeWheelTags.push({
      nodeName: name,
      object: wObj,
      position: wheel.position,
      radius: wheel.radius,
      width: wheel.width,
      steer: wheel.steer,
      drive: wheel.drive,
      brake: wheel.brake,
      travel: wheel.travel,
      driveTorqueWeight: wheel.driveTorqueWeight,
      tireGripFactor: wheel.tireGripFactor,
    });
  }

  const r2 = (n: number) => Math.round(n * 100) / 100;
  for (const { tag, cornerMassKg, springK, dampingC } of solveWheelLoads(activeWheelTags, totalMassKg)) {
    const wheel = wheels.get(tag.nodeName)!;
    const sk = r2(springK);
    const dampC = r2(dampingC);
    const maxForce = r2(cornerMassKg * 9.81);
    const steerAngle = wheel.steer && maxSteerAngle !== undefined ? maxSteerAngle : undefined;
    specs.push({
      nodeName: tag.nodeName,
      wheel: {
        radius: wheel.radius,
        width: wheel.width,
        steering: wheel.steer,
        propulsion: wheel.drive,
        ...(wheel.steer && wheel.steerInvert ? { currentSteeringRatio: -1 } : {}),
        suspensionTravel: wheel.travel,
        suspensionStiffness: sk,
        suspensionDampingCompression: dampC,
        suspensionDampingRebound: dampC,
        maxForce: wheel.brake ? maxForce : 0,
        ...(steerAngle !== undefined ? { maxSteeringAngle: steerAngle } : {}),
      },
      extras: {
        role: 'wheel',
        ecctrl: opts.includeRollingResistance ? { rollingResistanceCoef: wheel.drive ? 0.004 : 0.0002 } : {},
      },
    });
  }

  for (const [name, thruster] of thrusters) {
    if (!objByName.has(name) || claimed.has(name)) continue;
    claimed.add(name);
    specs.push({
      nodeName: name,
      ...(opts.emitThrusterForce
        ? {
            thruster: {
              maxForce: thruster.maxThrust,
              ...(thruster.maxGimbalAngle !== undefined ? { maxGimbalAngle: thruster.maxGimbalAngle } : {}),
            },
          }
        : {}),
      extras: {
        role: opts.emitThrusterForce ? (thruster.spinVisual ? 'propeller' : 'booster') : 'thruster',
        ecctrl: {
          ...(thruster.torqueRatio !== undefined ? { torqueRatio: thruster.torqueRatio } : {}),
          ...(thruster.invertThrust !== undefined ? { invertThrust: thruster.invertThrust } : {}),
          ...(thruster.invertTorque !== undefined ? { invertTorque: thruster.invertTorque } : {}),
          ...(thruster.spinVisual !== undefined ? { spinVisual: thruster.spinVisual } : {}),
          ...(thruster.boostMultiplier !== undefined ? { boostMultiplier: thruster.boostMultiplier } : {}),
          ...(thruster.idleSpin !== undefined ? { idleSpin: thruster.idleSpin } : {}),
        },
      },
    });
  }

  return specs;
}

export function validateLoadedKhrRigBodies(
  bundle: KolmoAssetBundle,
  expectedJointCount: number,
  expectedChassisMassKg: number,
  expectedCenterOfMass: readonly [number, number, number],
  requireConvexHullColliders: boolean,
  errors: string[],
): {
  bodyByName: Map<string, KolmoAssetBundle['bodies'][number]>;
  chassis: KolmoAssetBundle['bodies'][number] | undefined;
} {
  const bodyByName = new Map(bundle.bodies.map((body) => [body.nodeName, body]));
  const chassis = bodyByName.get('Chassis') ?? bundle.bodies.find((body) => body.role === 'chassis');
  if (!chassis) errors.push('Missing KHR_physics_rigid_bodies chassis body');
  if (bundle.bodies.length !== expectedJointCount + 1) {
    errors.push(`Body count expected ${expectedJointCount + 1}, got ${bundle.bodies.length}`);
  }

  for (const body of bundle.bodies) {
    const label = `Body "${body.nodeName}"`;
    if (body.mass !== undefined && (!Number.isFinite(body.mass) || body.mass <= 0)) errors.push(`${label} has invalid mass ${String(body.mass)}`);
    if (body.centerOfMass !== undefined && !finiteNumberArray(body.centerOfMass, 3)) errors.push(`${label} has non-finite center of mass`);
    if (!finiteNumberArray(body.localPosition, 3)) errors.push(`${label} has non-finite transform position`);
    if (!finiteNumberArray(body.localQuaternion, 4) || !nearScalar(Math.hypot(...body.localQuaternion), 1)) {
      errors.push(`${label} has an invalid transform quaternion`);
    }
    if (body.colliders.length === 0) errors.push(`${label} has no collider`);
    for (let i = 0; i < body.colliders.length; i++) {
      const collider = body.colliders[i]!;
      if (!finiteNumberArray(collider.localPosition, 3) || !finiteNumberArray(collider.localQuaternion, 4)) {
        errors.push(`${label} collider ${i} has a non-finite transform`);
      }
      if (requireConvexHullColliders && collider.shape.type !== 'convexHull') {
        errors.push(`${label} collider ${i} expected convexHull, got ${collider.shape.type}`);
      } else if (
        collider.shape.type === 'box' &&
        (!finiteNumberArray(collider.shape.size, 3) || collider.shape.size.some((n) => n <= 0))
      ) {
        errors.push(`${label} collider ${i} has invalid box dimensions`);
      }
    }
  }

  if (chassis) {
    if (chassis.mass === undefined || !nearScalar(chassis.mass, expectedChassisMassKg)) {
      errors.push(`Chassis mass expected ${expectedChassisMassKg}, got ${chassis.mass}`);
    }
    if (chassis.centerOfMass !== undefined) {
      for (let i = 0; i < 3; i++) {
        if (!nearScalar(chassis.centerOfMass[i]!, expectedCenterOfMass[i]!)) {
          errors.push(`Chassis centerOfMass[${i}] does not match source`);
        }
      }
    }
  }

  return { bodyByName, chassis };
}

export interface ValidateVehicleContractOptions {
  joints: readonly VehicleJointInput[];
  wheels: readonly VehicleWheelInput[];
  thrusters: readonly VehicleThrusterInput[];
  tune?: unknown;
  droneTune?: unknown;
  flightTune?: unknown;
  normalizeJointAxis?: boolean;
  checkWorldAnchorCoincidence?: boolean;
  checkSpinVisual?: boolean;
  wheelLabel?: string;
}

export function validateLoadedVehicleContract(
  bundle: KolmoAssetBundle,
  bodyByName: ReadonlyMap<string, KolmoAssetBundle['bodies'][number]>,
  opts: ValidateVehicleContractOptions,
  errors: string[],
): {
  wheelByName: Map<string, KolmoAssetBundle['wheels'][number]>;
  thrusterByName: Map<string, KolmoAssetBundle['propellers'][number]>;
} {
  const wheelLabel = opts.wheelLabel ?? 'Wheel';
  for (const expected of opts.joints) {
    const body = bodyByName.get(expected.nodeName);
    if (!body) {
      errors.push(`Missing joint body "${expected.nodeName}"`);
      continue;
    }
    if (!body.joint) {
      errors.push(`Joint body "${expected.nodeName}" has no connected joint`);
      continue;
    }
    if (body.joint.kind !== expected.kind) errors.push(`Joint "${expected.nodeName}" kind does not match source`);
    if (body.joint.connectedNodeName !== expected.connectedNodeName) {
      errors.push(
        `Joint "${expected.nodeName}" expected connected node "${expected.connectedNodeName}", got "${body.joint.connectedNodeName}"`,
      );
    }
    if (body.mass === undefined || !nearScalar(body.mass, expected.massKg)) errors.push(`Joint "${expected.nodeName}" mass does not match source`);
    const axisLen = opts.normalizeJointAxis ? Math.hypot(...expected.axis) : 1;
    if (opts.normalizeJointAxis && axisLen <= 1e-8) {
      errors.push(`Joint "${expected.nodeName}" source axis is degenerate`);
    } else {
      for (let i = 0; i < 3; i++) {
        const expAxis = expected.axis[i]! / axisLen;
        if (!nearScalar(body.joint.axis[i]!, expAxis)) {
          errors.push(`Joint "${expected.nodeName}" axis[${i}] does not match source`);
        }
      }
    }
    if (opts.checkWorldAnchorCoincidence) {
      const connected = bodyByName.get(body.joint.connectedNodeName);
      if (connected) {
        connected.object.updateWorldMatrix(true, false);
        body.object.updateWorldMatrix(true, false);
        const a1 = new THREE.Vector3(...body.joint.anchor1).applyMatrix4(connected.object.matrixWorld);
        const a2 = new THREE.Vector3(...body.joint.anchor2).applyMatrix4(body.object.matrixWorld);
        if (a1.distanceTo(a2) > 1e-5) errors.push(`Joint "${expected.nodeName}" exported anchors are not coincident`);
      }
    }
    if (expected.kind !== 'fixed') {
      if (
        !body.joint.limits ||
        !nearScalar(body.joint.limits[0], expected.limits[0]) ||
        !nearScalar(body.joint.limits[1], expected.limits[1])
      ) {
        errors.push(`Joint "${expected.nodeName}" limits do not match source`);
      }
      const modeMatches = !opts.normalizeJointAxis || body.joint.drive?.mode === (expected.driveMode ?? 'acceleration');
      if (
        !body.joint.drive ||
        !modeMatches ||
        !nearScalar(body.joint.drive.stiffness ?? 0, expected.stiffness) ||
        !nearScalar(body.joint.drive.damping ?? 0, expected.damping)
      ) {
        errors.push(`Joint "${expected.nodeName}" drive tuning does not match source`);
      }
    }
  }

  const wheelByName = new Map(bundle.wheels.map((w) => [w.nodeName, w]));
  if (bundle.wheels.length !== opts.wheels.length) {
    errors.push(`${wheelLabel} count expected ${opts.wheels.length}, got ${bundle.wheels.length}`);
  }
  for (const expected of opts.wheels) {
    const actual = wheelByName.get(expected.name);
    if (!actual) {
      errors.push(`Missing ${wheelLabel.toLowerCase()} "${expected.name}"`);
      continue;
    }
    for (const key of ['radius', 'width', 'travel'] as const) {
      if (!nearScalar(actual[key], expected[key])) errors.push(`Wheel "${expected.name}" ${key} does not match source`);
    }
    if (actual.steer !== expected.steer || actual.drive !== expected.drive || actual.brake !== expected.brake) {
      errors.push(`Wheel "${expected.name}" steering/drive/brake roles do not match source`);
    }
  }

  const thrusterByName = new Map(bundle.propellers.map((t) => [t.nodeName, t]));
  if (bundle.propellers.length !== opts.thrusters.length) {
    errors.push(`Thruster count expected ${opts.thrusters.length}, got ${bundle.propellers.length}`);
  }
  for (const expected of opts.thrusters) {
    const actual = thrusterByName.get(expected.name);
    if (!actual) {
      errors.push(`Missing thruster "${expected.name}"`);
      continue;
    }
    if (!nearScalar(actual.maxThrust, expected.maxThrust) || actual.maxThrust <= 0) {
      errors.push(`Thruster "${expected.name}" maxForce does not match source`);
    }
    if (!finiteNumberArray(actual.position, 3)) errors.push(`Thruster "${expected.name}" has a non-finite position`);
    const ud = (actual.object?.userData ?? {}) as Record<string, unknown>;
    if (expected.torqueRatio !== undefined) {
      const actualTorqueRatio = typeof ud.torqueRatio === 'number' ? ud.torqueRatio : actual.torqueRatio;
      if (actualTorqueRatio === undefined || !nearScalar(actualTorqueRatio, expected.torqueRatio)) {
        errors.push(`Thruster "${expected.name}" torqueRatio does not match source`);
      }
    }
    if (expected.invertThrust !== undefined) {
      const actualInvertThrust = typeof ud.invertThrust === 'boolean' ? ud.invertThrust : actual.invertThrust;
      if (actualInvertThrust !== expected.invertThrust) {
        errors.push(`Thruster "${expected.name}" invertThrust does not match source`);
      }
    }
    if (expected.invertTorque !== undefined) {
      const actualInvertTorque = typeof ud.invertTorque === 'boolean' ? ud.invertTorque : actual.invertTorque;
      if (actualInvertTorque !== expected.invertTorque) {
        errors.push(`Thruster "${expected.name}" invertTorque does not match source`);
      }
    }
    if (opts.checkSpinVisual && expected.spinVisual !== undefined) {
      const actualSpinVisual = typeof ud.spinVisual === 'boolean' ? ud.spinVisual : actual.spinVisual;
      if (actualSpinVisual !== expected.spinVisual) {
        errors.push(`Thruster "${expected.name}" spinVisual does not match source`);
      }
    }
    if (expected.boostMultiplier !== undefined) {
      const actualBoost = typeof ud.boostMultiplier === 'number' ? ud.boostMultiplier : actual.boostMultiplier;
      if (actualBoost === undefined || !nearScalar(actualBoost, expected.boostMultiplier)) {
        errors.push(`Thruster "${expected.name}" boostMultiplier does not match source`);
      }
    }
    if (expected.idleSpin !== undefined) {
      const actualIdleSpin = typeof ud.idleSpin === 'number' ? ud.idleSpin : actual.idleSpin;
      if (actualIdleSpin === undefined || !nearScalar(actualIdleSpin, expected.idleSpin)) {
        errors.push(`Thruster "${expected.name}" idleSpin does not match source`);
      }
    }
  }

  if (opts.tune) validateExpectedPayload(bundle.tune, opts.tune, 'scene.extras.tune', errors);
  if (opts.droneTune) validateExpectedPayload(bundle.droneTune, opts.droneTune, 'scene.extras.droneTune', errors);
  if (opts.flightTune) validateExpectedPayload(bundle.flightTune, opts.flightTune, 'scene.extras.flightTune', errors);
  if (!Number.isFinite(bundle.totalDynamicMass) || bundle.totalDynamicMass <= 0) {
    errors.push('Exported assembly has invalid total dynamic mass');
  }

  return { wheelByName, thrusterByName };
}

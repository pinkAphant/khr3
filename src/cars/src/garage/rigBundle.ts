import * as THREE from 'three';
import { computeAssemblyMassAndCom, assertSceneIdentityWorldScale, solveWheelLoads, type EcctrlPropellerTag, type EcctrlWheelTag, type KolmoAssetBundle, type KolmoBodySpec } from "../vehicle/bundle.js";
import {
  decodeMotion,
  computeRelativePose,
  extractMeshColliderShape,
  disposeKhrBundle,
  type KhrColliderSpec,
  type KhrJointDriveSpec,
} from '@khr3/cad/khr';
import { CarConfigType } from "../vehicle/ecctrlTypes.js";
import { clearSharedCachedTextures } from "@khr3/cad";
import { buildEcctrlVehicleTune, collectCanonicalSockets, prepareVehicleRig, normalizeJointAxis } from "../vehicle/vehicleKhrExport.js";
import type { BuiltVehicleRig } from './vehicleBuilder.js';

const VEHICLE_COL_PROPS = { friction: 0.6, restitution: 0.08 };

/** Meshes a body owns, stopping at nested bodies. Hull panels win, so cab trim stays non-solid. */
function ownedPieceMeshes(body: THREE.Object3D, isOtherBody: (o: THREE.Object3D) => boolean): THREE.Mesh[] {
  const owned: THREE.Mesh[] = [];
  const walk = (o: THREE.Object3D) => {
    if (o !== body && isOtherBody(o)) return;
    if (o instanceof THREE.Mesh) owned.push(o);
    o.children.forEach(walk);
  };
  walk(body);
  const panels = owned.filter((m) => m.userData.hullPanel !== undefined);
  return panels.length ? panels : owned;
}

function buildCarTune(rig: BuiltVehicleRig): Partial<CarConfigType> | undefined {
  const base =
    rig.wheels.length > 0
      ? buildEcctrlVehicleTune(rig.engineHp, {
        })
      : undefined;
  return base || rig.carConfig ? { ...base, ...rig.carConfig } : undefined;
}

export function rigToKhrBundle(rig: BuiltVehicleRig, consumeRigRoot = false): KolmoAssetBundle {
  const { scene, objByName, chassisTarget } = prepareVehicleRig(rig.root, consumeRigRoot);
  assertSceneIdentityWorldScale(scene);

  const tune = buildCarTune(rig);
  const maxSteerAngle = tune?.maxSteerAngle;

  const wp = new THREE.Vector3();
  const wq = new THREE.Quaternion();

  const claimed = new Set<string>([chassisTarget.name]);

  const bodyNames = new Set([chassisTarget.name, ...rig.joints.map((j) => j.nodeName), ...rig.wheels.map((w) => w.name), ...rig.thrusters.map((t) => t.name)]);
  const isOtherBody = (o: THREE.Object3D) => bodyNames.has(o.name);
  const pieceColliders = (body: THREE.Object3D): KhrColliderSpec[] =>
    ownedPieceMeshes(body, isOtherBody).map((mesh) => ({
      shape: extractMeshColliderShape(mesh, mesh.name, true),
      ...computeRelativePose(body, mesh),
      friction: VEHICLE_COL_PROPS.friction,
      staticFriction: VEHICLE_COL_PROPS.friction,
      dynamicFriction: VEHICLE_COL_PROPS.friction,
      restitution: VEHICLE_COL_PROPS.restitution,
    }));
  const chassisColliders = pieceColliders(chassisTarget);

  chassisTarget.getWorldPosition(wp);
  chassisTarget.getWorldQuaternion(wq);

  const bodies: KolmoBodySpec[] = [
    {
      nodeName: chassisTarget.name,
      ...decodeMotion({ mass: rig.mass.chassisMassKg }, true, chassisTarget.name),
      localPosition: [wp.x, wp.y, wp.z],
      localQuaternion: [wq.x, wq.y, wq.z, wq.w],
      colliders: chassisColliders,
      joint: null,
      object: chassisTarget,
      role: 'chassis',
    },
  ];

  const invConnQuat = new THREE.Quaternion();
  const connPos = new THREE.Vector3();
  const anchorVec = new THREE.Vector3();
  let jointIndex = 0;

  for (const j of rig.joints) {
    const jObj = objByName.get(j.nodeName);
    if (!jObj || claimed.has(j.nodeName)) continue;
    const colliders = pieceColliders(jObj);
    if (!colliders.length) continue;
    claimed.add(j.nodeName);

    const connObj = objByName.get(j.connectedNodeName) ?? chassisTarget;
    const connName = objByName.has(j.connectedNodeName) ? j.connectedNodeName : chassisTarget.name;
    jObj.getWorldPosition(wp);
    jObj.getWorldQuaternion(wq);
    anchorVec
      .copy(wp)
      .sub(connObj.getWorldPosition(connPos))
      .applyQuaternion(connObj.getWorldQuaternion(invConnQuat).invert());

    const { primary, unit } = normalizeJointAxis(j.axis);
    const isFixed = j.kind === 'fixed';
    const drive: KhrJointDriveSpec | null = isFixed
      ? null
      : {
          type: j.kind === 'revolute' ? 'angular' : 'linear',
          mode: 'acceleration',
          axis: primary,
          positionTarget: 0,
          velocityTarget: 0,
          stiffness: j.stiffness,
          damping: j.damping,
        };

    bodies.push({
      nodeName: j.nodeName,
      ...decodeMotion({ mass: j.massKg }, true, j.nodeName),
      localPosition: [wp.x, wp.y, wp.z],
      localQuaternion: [wq.x, wq.y, wq.z, wq.w],
      colliders,
      joint: {
        index: jointIndex++,
        nodeName: j.nodeName,
        connectedNodeName: connName,
        kind: j.kind,
        axis: unit,
        limits: isFixed ? null : [j.limits[0], j.limits[1]],
        enableCollision: false,
        drive,
        drives: drive ? [drive] : [],
        anchor1: [anchorVec.x, anchorVec.y, anchorVec.z],
        anchor2: [0, 0, 0],
        role: j.role,
      },
      ...(j.breakawayImpulseNs > 0
        ? {
            breakaway: {
              breakImpulseNs: j.breakawayImpulseNs,
              ...(j.kind !== 'fixed' && j.role?.startsWith('door_')
                ? { latchImpulseNs: Math.round(j.breakawayImpulseNs * 0.45) }
                : {}),
            },
          }
        : {}),
      object: jObj,
      role: j.role,
    });
  }

  const activeWheelTags: EcctrlWheelTag[] = [];
  for (const wheel of rig.wheels) {
    const wObj = objByName.get(wheel.name);
    if (!wObj || claimed.has(wheel.name)) continue;
    claimed.add(wheel.name);
    wObj.getWorldPosition(wp);
    wObj.getWorldQuaternion(wq);
    activeWheelTags.push({
      nodeName: wheel.name,
      object: wObj,
      position: [wp.x, wp.y, wp.z],
      quaternion: [wq.x, wq.y, wq.z, wq.w],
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

  const { sockets, socketPoses } = collectCanonicalSockets(scene, chassisTarget.name, new Set(bodies.map(b => b.object)));
  const { totalDynamicMass, centerOfMass } = computeAssemblyMassAndCom(bodies);

  const r2 = (n: number) => Math.round(n * 100) / 100;
  // Use the vehicle's geometric composite centroid for realistic front/rear static axle load distribution.
  const solvedWheels = solveWheelLoads(activeWheelTags, totalDynamicMass);
  const wheels: EcctrlWheelTag[] = solvedWheels.map(({ tag, cornerMassKg, springK, dampingC }) => {
    const sk = r2(springK);
    const dampC = r2(dampingC);
    const maxBrakeTorque = r2(cornerMassKg * 9.81 * tag.radius);
    const steerAngle = tag.steer && maxSteerAngle !== undefined ? maxSteerAngle : undefined;
    return {
      ...tag,
      springK: sk,
      dampingC: dampC,
      ...(tag.brake ? { maxBrakeTorque } : {}),
      ...(steerAngle !== undefined ? { maxSteeringAngle: steerAngle } : {}),
    };
  });

  const propellers: EcctrlPropellerTag[] = [];
  for (const thruster of rig.thrusters) {
    const tObj = objByName.get(thruster.name);
    if (!tObj || claimed.has(thruster.name)) continue;
    claimed.add(thruster.name);
    tObj.getWorldPosition(wp);
    tObj.getWorldQuaternion(wq);
    const propTag: EcctrlPropellerTag & { parentJointNode?: string } = {
      nodeName: thruster.name,
      object: tObj,
      position: [wp.x, wp.y, wp.z],
      quaternion: [wq.x, wq.y, wq.z, wq.w],
      maxThrust: thruster.maxThrust,
      torqueRatio: thruster.torqueRatio,
      invertThrust: thruster.invertThrust,
      invertTorque: thruster.invertTorque,
      ...(thruster.spinVisual !== undefined ? { spinVisual: thruster.spinVisual } : {}),
      ...(thruster.boostMultiplier !== undefined ? { boostMultiplier: thruster.boostMultiplier } : {}),
      ...(thruster.idleSpin !== undefined ? { idleSpin: thruster.idleSpin } : {}),
      ...(thruster.parentJointNode !== undefined ? { parentJointNode: thruster.parentJointNode } : {}),
    };
    propellers.push(propTag);
  }

  return {
    scene,
    bodies,
    wheels,
    propellers,
    sockets,
    socketPoses,
    totalDynamicMass,
    centerOfMass,
    ...(tune ? { tune } : {}),
  };
}

export function disposeRigBundle(bundle: KolmoAssetBundle): void {
  for (const root of [bundle.scene, ...bundle.wheels.map((w) => w.object), ...bundle.propellers.map((p) => p.object)]) {
    root.traverse((obj) => {
      if (!(obj instanceof THREE.Mesh) || !obj.material) return;
      for (const mat of Array.isArray(obj.material) ? obj.material : [obj.material]) {
        clearSharedCachedTextures(mat);
      }
    });
  }
  disposeKhrBundle(bundle);
}

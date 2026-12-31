import type { KhrParsedAsset } from "./types.js";
import { KhrScene } from "./KhrGlb.js";
import { useAfterPhysicsStep, useRapier } from "@pinkaphant/react-three-rapier";
import RAPIER from "@pinkaphant/rapier3d-simd-compat";
import { type ThreeElements, type ThreeEvent, useFrame, useThree } from "@react-three/fiber";
import { type ReactNode, useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  type BufferAttribute,
  type Group,
  type LineSegments,
  type Material,
  Matrix3,
  type Mesh,
  type Object3D,
  Plane,
  Quaternion,
  Vector3,
} from "three";
import {
  compileCadDocument,
  dragCadParam,
  isSharedCadMaterial,
  type CompiledCadDocument,
  type CompiledCadJointInfo,
  type KhrCadDocument,
  type ResolvedCadBreakaway,
  type ResolvedCadLandmark,
} from "@khr3/cad";

const _up = new Vector3(0, 1, 0);
const _p1 = new Vector3();
const _p2 = new Vector3();
const _q1 = new Quaternion();
const _q2 = new Quaternion();
const _qF1 = new Quaternion();
const _qF2 = new Quaternion();
const _qRel = new Quaternion();
const _qRestInv = new Quaternion();
const _qLive = new Quaternion();
const _pivot = new Vector3();
const _axis = new Vector3();
const _delta = new Vector3();
const _lever = new Vector3();
const _tangent = new Vector3();
const _hitPt = new Vector3();
const _fi = { x: 0, y: 0, z: 0 };
const _ti = { x: 0, y: 0, z: 0 };

/** Rapier poses are in world space; gizmos live inside the `<KhrCad />` group. Writes the body pose in group space. */
function bodyPoseInGroup(
  group: Object3D,
  rb: { translation(): { x: number; y: number; z: number }; rotation(): { x: number; y: number; z: number; w: number } },
  outPos: Vector3,
  outQuat: Quaternion,
): void {
  const t = rb.translation();
  const r = rb.rotation();
  group.getWorldQuaternion(outQuat).invert().multiply(_qLive.set(r.x, r.y, r.z, r.w));
  group.worldToLocal(outPos.set(t.x, t.y, t.z));
}

export type KhrCadProps = Omit<ThreeElements["group"], "onChange"> & {
  document: KhrCadDocument;
  values?: Readonly<Record<string, number>>;
  onChange?: (nextValues: Record<string, number>, patch: Record<string, number>) => void;
  /** Run live Rapier simulation (`true`, default) or static authoring preview (`false`). */
  simulate?: boolean;
  /** Render interactive 3D landmark drag pins and joint axis indicators (`true`, default). */
  handles?: boolean;
  /** Optional click-to-poke impulse (`N·s`) in `simulate` mode to test latches, lids, and breakaways live. */
  pokeImpulseNs?: number;
  /** Optional callback receiving the compiled CAD artifact and live `KhrParsedAsset` on mount/update. */
  onCompiled?: (compiled: CompiledCadDocument) => void;
  onAsset?: (asset: KhrParsedAsset) => void;
  onBreakaway?: (broken: ResolvedCadBreakaway, measuredForceN: number, measuredTorqueNm: number) => void;
  /** Optional callback invoked when compilation fails; retains the last valid compiled asset instead of throwing. */
  onDiagnostic?: (error: Error) => void;
  children?: ReactNode;
};

function bodyMatchesCadId(body: KhrParsedAsset["bodies"][number], bodyId: string): boolean {
  return body.object.name === bodyId || (!body.motion && Boolean(body.object.getObjectByName(bodyId)));
}

function findCadJointLink(
  asset: KhrParsedAsset,
  parentBodyId: string,
  childBodyId: string,
): KhrParsedAsset["joints"][number] | undefined {
  return asset.joints.find(
    (j) =>
      (j.second.object.name === childBodyId && bodyMatchesCadId(j.first, parentBodyId)) ||
      (j.first.object.name === childBodyId && bodyMatchesCadId(j.second, parentBodyId)),
  );
}

function disposeCompiledScene(root: Object3D): void {
  const mats = new Set<Material>();
  root.traverse((obj) => {
    const mesh = obj as Mesh;
    if (mesh.geometry) mesh.geometry.dispose();
    const raw = mesh.material;
    if (!raw) return;
    for (const m of Array.isArray(raw) ? raw : [raw]) {
      if (m && !isSharedCadMaterial(m)) mats.add(m);
    }
  });
  mats.forEach((m) => m.dispose());
}

function BreakawayMonitor({
  assetRef,
  breakaways,
  onBreakaway,
}: {
  assetRef: { current: KhrParsedAsset | null };
  breakaways: readonly ResolvedCadBreakaway[];
  onBreakaway?: (broken: ResolvedCadBreakaway, measuredForceN: number, measuredTorqueNm: number) => void;
}) {
  const { world } = useRapier();
  const cbRef = useRef(onBreakaway);
  cbRef.current = onBreakaway;

  useAfterPhysicsStep(() => {
    const asset = assetRef.current;
    if (!asset || breakaways.length === 0) return;
    const dt = world.timestep > 0 ? world.timestep : 1 / 60;
    for (const rule of breakaways) {
      const link = findCadJointLink(asset, rule.parentBodyId, rule.childBodyId);
      const joint = link?.ref.current;
      if (!joint || !joint.isEnabled()) continue;
      joint.forceImpulse(_fi);
      joint.torqueImpulse(_ti);
      const forceN = Math.hypot(_fi.x, _fi.y, _fi.z) / dt;
      const torqueNm = Math.hypot(_ti.x, _ti.y, _ti.z) / dt;
      if (
        (rule.maxForceN !== undefined && forceN > rule.maxForceN) ||
        (rule.maxTorqueNm !== undefined && torqueNm > rule.maxTorqueNm)
      ) {
        joint.setEnabled(false);
        cbRef.current?.(rule, forceN, torqueNm);
      }
    }
  });

  return null;
}

function JointGizmo({
  joint,
  assetRef,
  simulate,
}: {
  joint: CompiledCadJointInfo;
  assetRef: { current: KhrParsedAsset | null };
  simulate: boolean;
}) {
  const { camera } = useThree();
  const attrRef = useRef<BufferAttribute | null>(null);
  const linesRef = useRef<LineSegments | null>(null);
  const pts = useMemo(() => {
    const u = new Vector3(...joint.worldAxis).normalize().multiplyScalar(0.12);
    return new Float32Array([
      joint.worldPivot[0] - u.x,
      joint.worldPivot[1] - u.y,
      joint.worldPivot[2] - u.z,
      joint.worldPivot[0] + u.x,
      joint.worldPivot[1] + u.y,
      joint.worldPivot[2] + u.z,
    ]);
  }, [
    joint.worldPivot[0],
    joint.worldPivot[1],
    joint.worldPivot[2],
    joint.worldAxis[0],
    joint.worldAxis[1],
    joint.worldAxis[2],
  ]);

  useEffect(() => {
    if (attrRef.current) attrRef.current.needsUpdate = true;
  }, [pts]);

  useFrame(() => {
    const group = linesRef.current?.parent;
    if (!attrRef.current || !group) return;
    let halfLen = 0.12;
    if (simulate) {
      const asset = assetRef.current;
      const link = asset ? findCadJointLink(asset, joint.parentBodyId, joint.childBodyId) : undefined;
      const rb1 = link?.first.ref.current;
      if (!link || !rb1) return;
      bodyPoseInGroup(group, rb1, _p1, _q1);
      group.getWorldScale(_p2);
      _pivot.copy(link.a.position).multiply(_p2).applyQuaternion(_q1).add(_p1);
      _qLive.copy(_q1).multiply(link.a.quaternion);
      const primary: 0 | 1 | 2 =
        link.axis !== undefined && link.axis >= 3 && link.axis <= 5
          ? ((link.axis - 3) as 0 | 1 | 2)
          : link.axis !== undefined && link.axis >= 0 && link.axis <= 2
            ? (link.axis as 0 | 1 | 2)
            : 0;
      _axis.set(0, 0, 0).setComponent(primary, 1).applyQuaternion(_qLive).normalize();
    } else {
      _pivot.set(joint.worldPivot[0], joint.worldPivot[1], joint.worldPivot[2]);
      _axis.set(joint.worldAxis[0], joint.worldAxis[1], joint.worldAxis[2]).normalize();
    }
    _p2.copy(_pivot).applyMatrix4(group.matrixWorld);
    const camDist = camera.position.distanceTo(_p2);
    if (Number.isFinite(camDist) && camDist > 0) {
      halfLen = Math.max(0.04, Math.min(2.0, camDist * 0.05));
    }
    _axis.multiplyScalar(halfLen);
    const arr = attrRef.current.array as Float32Array;
    arr[0] = _pivot.x - _axis.x;
    arr[1] = _pivot.y - _axis.y;
    arr[2] = _pivot.z - _axis.z;
    arr[3] = _pivot.x + _axis.x;
    arr[4] = _pivot.y + _axis.y;
    arr[5] = _pivot.z + _axis.z;
    attrRef.current.needsUpdate = true;
  });

  return (
    <lineSegments ref={linesRef} renderOrder={10} frustumCulled={false}>
      <bufferGeometry>
        <bufferAttribute ref={attrRef} attach="attributes-position" args={[pts, 3]} />
      </bufferGeometry>
      <lineBasicMaterial color={0xf59e0b} depthTest={false} />
    </lineSegments>
  );
}

function LandmarkPin({
  landmark,
  assetRef,
  simulate,
  values,
  onChange,
  onDragStart,
  onDragEnd,
}: {
  landmark: ResolvedCadLandmark;
  assetRef: { current: KhrParsedAsset | null };
  simulate: boolean;
  values: Readonly<Record<string, number>>;
  onChange?: (nextValues: Record<string, number>, patch: Record<string, number>) => void;
  onDragStart?: () => void;
  onDragEnd?: () => void;
}) {
  const { camera } = useThree();
  const meshRef = useRef<Mesh | null>(null);
  const landmarkRef = useRef(landmark);
  landmarkRef.current = landmark;
  const valuesRef = useRef(values);
  valuesRef.current = values;
  const onDragStartRef = useRef(onDragStart);
  onDragStartRef.current = onDragStart;
  const onDragEndRef = useRef(onDragEnd);
  onDragEndRef.current = onDragEnd;
  const liveTangentRef = useRef(new Vector3(...landmark.worldTangent));
  const dragStateRef = useRef<{
    plane: Plane;
    startHit: Vector3;
    startVal: number;
  } | null>(null);

  useEffect(() => {
    if (typeof window === "undefined") return;
    const clearDrag = () => {
      if (!dragStateRef.current) return;
      dragStateRef.current = null;
      onDragEndRef.current?.();
    };
    window.addEventListener("pointerup", clearDrag);
    window.addEventListener("pointercancel", clearDrag);
    window.addEventListener("blur", clearDrag);
    return () => {
      window.removeEventListener("pointerup", clearDrag);
      window.removeEventListener("pointercancel", clearDrag);
      window.removeEventListener("blur", clearDrag);
    };
  }, []);

  const restPos = useMemo(
    () => new Vector3(...landmark.worldPosition),
    [landmark.worldPosition[0], landmark.worldPosition[1], landmark.worldPosition[2]],
  );
  const restTan = useMemo(
    () => new Vector3(...landmark.worldTangent),
    [landmark.worldTangent[0], landmark.worldTangent[1], landmark.worldTangent[2]],
  );
  useEffect(() => {
    liveTangentRef.current.copy(restTan);
  }, [restTan]);

  const quat = useMemo(() => {
    const dir = new Vector3(...landmark.worldTangent).normalize();
    return new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), dir).toArray() as [
      number,
      number,
      number,
      number,
    ];
  }, [landmark.worldTangent[0], landmark.worldTangent[1], landmark.worldTangent[2]]);

  useFrame(() => {
    const mesh = meshRef.current;
    const group = mesh?.parent;
    if (!mesh || !group) return;
    if (simulate && landmark.frame !== "asset") {
      const asset = assetRef.current;
      const body = asset?.bodies.find((b) => bodyMatchesCadId(b, landmark.frame));
      const rb = body?.ref.current;
      if (body && rb) {
        bodyPoseInGroup(group, rb, _p1, _q1);
        _qRestInv.copy(body.rotation).invert();
        _qLive.copy(_q1).multiply(_qRestInv);
        _delta.copy(restPos).sub(body.position).applyQuaternion(_qLive);
        mesh.position.copy(_p1).add(_delta);
        liveTangentRef.current.copy(restTan).applyQuaternion(_qLive);
        _axis.copy(liveTangentRef.current).normalize();
        mesh.quaternion.setFromUnitVectors(_up, _axis);
      }
    }
    mesh.getWorldPosition(_p2);
    const camDist = camera.position.distanceTo(_p2);
    if (Number.isFinite(camDist) && camDist > 0) {
      const s = Math.max(0.35, Math.min(12, camDist * 0.35));
      mesh.scale.setScalar(s);
    }
  });

  /** Live tangent in world meters per unit, matching pointer rays under any group transform. */
  const worldTangent = useCallback(() => {
    const out = liveTangentRef.current.clone();
    const group = meshRef.current?.parent;
    return group ? out.applyMatrix3(new Matrix3().setFromMatrix4(group.matrixWorld)) : out;
  }, []);

  const onPointerDown = useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      if (!onChange) return;
      e.stopPropagation();
      const lm = landmarkRef.current;
      const origin = meshRef.current ? meshRef.current.getWorldPosition(new Vector3()) : new Vector3(...lm.worldPosition);
      const tangent = worldTangent().normalize();
      const camDir = camera.getWorldDirection(new Vector3());
      // Construct drag plane containing `tangent` and facing the camera as squarely as possible
      const side = new Vector3().crossVectors(camDir, tangent);
      const normal =
        side.lengthSq() > 1e-8
          ? new Vector3().crossVectors(tangent, side).normalize()
          : camDir.clone().negate();
      const plane = new Plane().setFromNormalAndCoplanarPoint(normal, origin);
      const startHit = e.ray.intersectPlane(plane, new Vector3()) ?? origin.clone();
      dragStateRef.current = { plane, startHit, startVal: lm.value };
      onDragStartRef.current?.();
      (e.target as { setPointerCapture?: (id: number) => void })?.setPointerCapture?.(e.pointerId);
    },
    [camera, onChange, worldTangent],
  );

  const onPointerMove = useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      const st = dragStateRef.current;
      if (!st || !onChange) return;
      e.stopPropagation();
      const hit = e.ray.intersectPlane(st.plane, new Vector3());
      if (!hit) return;
      const delta = hit.sub(st.startHit);
      const tan = worldTangent();
      const lm = landmarkRef.current;
      const curValues = valuesRef.current;
      const nextVal = dragCadParam(
        { ...lm.descriptor, value: st.startVal, tangent: [tan.x, tan.y, tan.z] },
        [delta.x, delta.y, delta.z],
      );
      if (nextVal !== curValues[lm.id]) {
        const patch = { [lm.id]: nextVal };
        onChange({ ...curValues, ...patch }, patch);
      }
    },
    [onChange, worldTangent],
  );

  const onPointerUp = useCallback((e: ThreeEvent<PointerEvent>) => {
    if (!dragStateRef.current) return;
    e.stopPropagation();
    dragStateRef.current = null;
    onDragEndRef.current?.();
    (e.target as { releasePointerCapture?: (id: number) => void })?.releasePointerCapture?.(e.pointerId);
  }, []);

  const [hovered, setHovered] = useState(false);
  const { gl } = useThree();
  useEffect(() => {
    if (!hovered) return;
    const prev = gl.domElement.style.cursor;
    gl.domElement.style.cursor = "grab";
    return () => {
      gl.domElement.style.cursor = prev;
    };
  }, [hovered, gl]);

  return (
    <mesh
      ref={meshRef}
      name={`KhrCadHandle_${landmark.id}`}
      position={landmark.worldPosition}
      quaternion={quat}
      onPointerOver={(e) => {
        e.stopPropagation();
        setHovered(true);
      }}
      onPointerOut={(e) => {
        e.stopPropagation();
        setHovered(false);
      }}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
      onPointerCancel={onPointerUp}
    >
      <coneGeometry args={[0.032, 0.082, 16]} />
      <meshStandardMaterial
        color={hovered ? 0xfbbf24 : 0x38bdf8}
        emissive={hovered ? 0x78350f : 0x000000}
        roughness={0.25}
        metalness={0.1}
      />
    </mesh>
  );
}

type CadRapierBody = NonNullable<KhrParsedAsset["bodies"][number]["ref"]["current"]>;
type CadRapierJoint = NonNullable<KhrParsedAsset["joints"][number]["ref"]["current"]>;

/**
 * Domain-agnostic interactive CAD & Rapier physics component (`@khr3/r3f`).
 * Compiles any `KhrCadDocument` in memory, mounts `<KhrScene />` inside an active `<Physics>`
 * world when `simulate={true}` (or renders the pure Three.js assembly when `simulate={false}`),
 * enforces real-time `forceImpulse()` / `torqueImpulse()` breakaway thresholds, and projects 3D
 * landmark drag gestures onto parameter bounds.
 */
export function KhrCad({
  document,
  values: valueOverrides,
  onChange,
  simulate = true,
  handles = true,
  pokeImpulseNs,
  onCompiled,
  onAsset,
  onBreakaway,
  onDiagnostic,
  children,
  ...groupProps
}: KhrCadProps) {
  const rootGroupRef = useRef<Group | null>(null);
  const [dragging, setDragging] = useState(false);
  const handleDragStart = useCallback(() => setDragging(true), []);
  const handleDragEnd = useCallback(() => setDragging(false), []);
  const lastValidCompiledRef = useRef<CompiledCadDocument | null>(null);
  const onDiagnosticRef = useRef(onDiagnostic);
  onDiagnosticRef.current = onDiagnostic;

  const valuesKey = valueOverrides
    ? Object.keys(valueOverrides)
        .sort()
        .map((k) => `${k}=${valueOverrides[k]}`)
        .join("|")
    : "";
  const stableValuesRef = useRef<{ key: string; values: Readonly<Record<string, number>> | undefined }>({
    key: valuesKey,
    values: valueOverrides,
  });
  if (stableValuesRef.current.key !== valuesKey) {
    stableValuesRef.current = { key: valuesKey, values: valueOverrides };
  }
  const stableValues = stableValuesRef.current.values;

  const compileResult = useMemo(() => {
    try {
      const next = compileCadDocument(document, stableValues, { rapier: RAPIER });
      lastValidCompiledRef.current = next;
      return { compiled: next, error: null as Error | null };
    } catch (err) {
      const error = err instanceof Error ? err : new Error(String(err));
      if (lastValidCompiledRef.current) {
        return { compiled: lastValidCompiledRef.current, error };
      }
      if (onDiagnosticRef.current) {
        return { compiled: null, error };
      }
      throw error;
    }
  }, [document, stableValues]);

  useEffect(() => {
    if (compileResult.error) {
      onDiagnosticRef.current?.(compileResult.error);
    }
  }, [compileResult.error]);

  const compiled = compileResult.compiled;
  const [committedCompiled, setCommittedCompiled] = useState<CompiledCadDocument | null>(compiled);
  useEffect(() => {
    if (!dragging && compiled) setCommittedCompiled(compiled);
  }, [dragging, compiled]);

  const activeCompiled = dragging ? (committedCompiled ?? compiled) : (compiled ?? committedCompiled);
  const displayCompiled = compiled ?? committedCompiled;
  const parsedAsset = useMemo(
    () => (simulate && activeCompiled ? activeCompiled.compile<CadRapierBody, CadRapierJoint>() : null),
    [activeCompiled, simulate],
  );
  const committedScene = activeCompiled?.scene ?? null;
  const previewScene = dragging && compiled && compiled.scene !== committedScene ? compiled.scene : null;
  const liveAssetRef = useRef<KhrParsedAsset | null>(null);
  const pendingDisposalsRef = useRef(new Map<Object3D, { cancelled: boolean }>());

  const retainScene = useCallback((scene: Object3D | null) => {
    if (!scene) return undefined;
    const pending = pendingDisposalsRef.current;
    const existing = pending.get(scene);
    if (existing) {
      existing.cancelled = true;
      pending.delete(scene);
    }
    return () => {
      const token = { cancelled: false };
      pending.set(scene, token);
      queueMicrotask(() => {
        if (pending.get(scene) === token) pending.delete(scene);
        if (!token.cancelled) disposeCompiledScene(scene);
      });
    };
  }, []);

  useEffect(() => {
    if (compiled) onCompiled?.(compiled);
  }, [compiled, onCompiled]);

  useEffect(() => retainScene(committedScene), [committedScene, retainScene]);
  useEffect(() => retainScene(previewScene), [previewScene, retainScene]);

  const onAssetRef = useRef(onAsset);
  onAssetRef.current = onAsset;
  const handleAsset = useCallback((instance: KhrParsedAsset) => {
    liveAssetRef.current = instance;
    onAssetRef.current?.(instance);
  }, []);

  const handlePoke = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (!simulate || !pokeImpulseNs || !(pokeImpulseNs > 0) || !displayCompiled) return;
      const asset = liveAssetRef.current;
      if (!asset) return;
      const group = rootGroupRef.current;
      if (group) group.updateWorldMatrix(true, false);
      let cur: unknown = e.object;
      while (cur && typeof cur === "object") {
        const hitBody = asset.bodies.find((b) => b.object === cur);
        const rb = hitBody?.ref.current;
        if (hitBody && rb && rb.isDynamic()) {
          e.stopPropagation();
          const jointInfo = displayCompiled.joints.find((j) => j.childBodyId === hitBody.object.name);
          if (jointInfo && jointInfo.kind === "revolute") {
            const link = findCadJointLink(asset, jointInfo.parentBodyId, jointInfo.childBodyId);
            const pos = rb.translation();
            _pivot.set(jointInfo.worldPivot[0], jointInfo.worldPivot[1], jointInfo.worldPivot[2]);
            _axis.set(jointInfo.worldAxis[0], jointInfo.worldAxis[1], jointInfo.worldAxis[2]).normalize();
            if (group) {
              _pivot.applyMatrix4(group.matrixWorld);
              group.getWorldQuaternion(_qLive);
              _axis.applyQuaternion(_qLive).normalize();
            }
            let currentAngle = 0;

            if (link) {
              const rb1 = link.first.ref.current;
              const rb2 = link.second.ref.current;
              if (rb1) {
                const t1 = rb1.translation();
                const r1 = rb1.rotation();
                _p1.set(t1.x, t1.y, t1.z);
                _q1.set(r1.x, r1.y, r1.z, r1.w);
              } else if (group) {
                _p1.copy(link.first.position).applyMatrix4(group.matrixWorld);
                group.getWorldQuaternion(_q1).multiply(link.first.rotation);
              } else {
                _p1.copy(link.first.position);
                _q1.copy(link.first.rotation);
              }
              if (rb2) {
                const r2 = rb2.rotation();
                _q2.set(r2.x, r2.y, r2.z, r2.w);
              } else if (group) {
                group.getWorldQuaternion(_q2).multiply(link.second.rotation);
              } else {
                _q2.copy(link.second.rotation);
              }
              if (group) {
                group.getWorldScale(_p2);
                _pivot.copy(link.a.position).multiply(_p2).applyQuaternion(_q1).add(_p1);
              } else {
                _pivot.copy(link.a.position).applyQuaternion(_q1).add(_p1);
              }
              _qF1.copy(_q1).multiply(link.a.quaternion);
              _qF2.copy(_q2).multiply(link.b.quaternion);
              const primary: 0 | 1 | 2 =
                link.axis !== undefined && link.axis >= 3 && link.axis <= 5
                  ? ((link.axis - 3) as 0 | 1 | 2)
                  : 0;
              _axis.set(0, 0, 0).setComponent(primary, 1).applyQuaternion(_qF1).normalize();
              _qRel.copy(_qF1).invert().multiply(_qF2).normalize();
              if (_qRel.w < 0) _qRel.set(-_qRel.x, -_qRel.y, -_qRel.z, -_qRel.w);
              const twistComp = primary === 0 ? _qRel.x : primary === 1 ? _qRel.y : _qRel.z;
              currentAngle = 2 * Math.atan2(twistComp, _qRel.w);
            } else {
              const rot = rb.rotation();
              _q1.set(rot.x, rot.y, rot.z, rot.w);
              if (_q1.w < 0) _q1.set(-_q1.x, -_q1.y, -_q1.z, -_q1.w);
              const twistDot = _axis.x * _q1.x + _axis.y * _q1.y + _axis.z * _q1.z;
              currentAngle = 2 * Math.atan2(twistDot, _q1.w);
            }

            const hi = jointInfo.limitsRadOrM ? jointInfo.limitsRadOrM[1] : Math.PI * 0.5;
            const lo = jointInfo.limitsRadOrM ? jointInfo.limitsRadOrM[0] : 0;
            const sign = Math.abs(hi - currentAngle) >= Math.abs(currentAngle - lo) ? 1 : -1;
            _hitPt.set(e.point.x, e.point.y, e.point.z);
            _lever.copy(_hitPt).sub(_pivot);
            _lever.addScaledVector(_axis, -_lever.dot(_axis));
            if (_lever.lengthSq() < 1e-4) {
              _lever.set(pos.x, pos.y, pos.z).sub(_pivot);
              _lever.addScaledVector(_axis, -_lever.dot(_axis));
            }
            _tangent.crossVectors(_axis, _lever);
            if (_tangent.lengthSq() > 1e-8) {
              _tangent.normalize().multiplyScalar(sign * pokeImpulseNs);
              rb.applyImpulseAtPoint(
                { x: _tangent.x, y: _tangent.y, z: _tangent.z },
                { x: _hitPt.x, y: _hitPt.y, z: _hitPt.z },
                true,
              );
              return;
            }
          }
          _p2.copy(e.ray.direction).normalize().multiplyScalar(pokeImpulseNs);
          rb.applyImpulseAtPoint(
            { x: _p2.x, y: _p2.y, z: _p2.z },
            { x: e.point.x, y: e.point.y, z: e.point.z },
            true,
          );
          return;
        }
        cur = (cur as { parent?: unknown }).parent;
      }
    },
    [displayCompiled, pokeImpulseNs, simulate],
  );

  const handleGroupClick = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      groupProps.onClick?.(e);
      if (pokeImpulseNs) handlePoke(e);
    },
    [groupProps.onClick, pokeImpulseNs, handlePoke],
  );

  if (!displayCompiled) {
    return (
      <group ref={rootGroupRef} {...groupProps}>
        {children}
      </group>
    );
  }

  return (
    <group ref={rootGroupRef} {...groupProps} onClick={pokeImpulseNs ? handleGroupClick : groupProps.onClick}>
      {simulate && parsedAsset ? (
        <>
          <group visible={!dragging}>
            <KhrScene asset={parsedAsset} onAsset={handleAsset} />
          </group>
          {dragging && <primitive object={displayCompiled.scene} />}
          {displayCompiled.breakaways.length > 0 && (
            <BreakawayMonitor
              assetRef={liveAssetRef}
              breakaways={displayCompiled.breakaways}
              onBreakaway={onBreakaway}
            />
          )}
        </>
      ) : (
        <primitive object={displayCompiled.scene} />
      )}
      {children}
      {handles &&
        displayCompiled.landmarks.map((lm) => (
          <LandmarkPin
            key={lm.id}
            landmark={lm}
            assetRef={liveAssetRef}
            simulate={simulate && !dragging}
            values={displayCompiled.values}
            onChange={onChange}
            onDragStart={handleDragStart}
            onDragEnd={handleDragEnd}
          />
        ))}
      {handles &&
        displayCompiled.joints.map((j) => (
          <JointGizmo
            key={`${j.parentBodyId}->${j.childBodyId}`}
            joint={j}
            assetRef={liveAssetRef}
            simulate={simulate && !dragging}
          />
        ))}
    </group>
  );
}

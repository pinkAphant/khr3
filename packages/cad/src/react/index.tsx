import { KhrScene, type KhrParsedAsset } from "@khr3/r3f";
import { useAfterPhysicsStep, useRapier } from "@pinkaphant/react-three-rapier";
import { type ThreeElements, type ThreeEvent, useThree } from "@react-three/fiber";
import { useCallback, useEffect, useMemo, useRef } from "react";
import {
  BufferAttribute,
  BufferGeometry,
  Line as ThreeLine,
  LineBasicMaterial,
  Plane,
  Quaternion,
  Vector3,
} from "three";
import { dragCadParam } from "../authoring.js";
import { compileCadDocument, type CompiledCadDocument, type ResolvedCadBreakaway, type ResolvedCadLandmark } from "../compiler.js";
import type { KhrCadDocument } from "../schema.js";
import type { Vec3 } from "../types.js";

export type KhrCadProps = Omit<ThreeElements["group"], "children" | "onChange"> & {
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
};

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
      const link = asset.joints.find((j) => {
        const aName = j.first.object.name;
        const bName = j.second.object.name;
        return aName === rule.childBodyId || bName === rule.childBodyId;
      });
      const joint = link?.ref.current;
      if (!joint || !joint.isEnabled()) continue;
      const fi = joint.forceImpulse();
      const ti = joint.torqueImpulse();
      const forceN = Math.hypot(fi.x, fi.y, fi.z) / dt;
      const torqueNm = Math.hypot(ti.x, ti.y, ti.z) / dt;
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

function JointGizmo({ pivot, axis }: { pivot: Vec3; axis: Vec3 }) {
  const line = useMemo(() => {
    const u = new Vector3(...axis).normalize().multiplyScalar(0.12);
    const p = new Vector3(...pivot);
    const pts = new Float32Array([
      p.x - u.x,
      p.y - u.y,
      p.z - u.z,
      p.x + u.x,
      p.y + u.y,
      p.z + u.z,
    ]);
    const geo = new BufferGeometry();
    geo.setAttribute("position", new BufferAttribute(pts, 3));
    const mat = new LineBasicMaterial({ color: 0xf59e0b, depthTest: false });
    const obj = new ThreeLine(geo, mat);
    obj.renderOrder = 10;
    return obj;
  }, [pivot[0], pivot[1], pivot[2], axis[0], axis[1], axis[2]]);

  useEffect(
    () => () => {
      line.geometry.dispose();
      (line.material as LineBasicMaterial).dispose();
    },
    [line],
  );

  return <primitive object={line} />;
}

function LandmarkPin({
  landmark,
  values,
  onChange,
}: {
  landmark: ResolvedCadLandmark;
  values: Readonly<Record<string, number>>;
  onChange?: (nextValues: Record<string, number>, patch: Record<string, number>) => void;
}) {
  const { camera } = useThree();
  const dragStateRef = useRef<{
    plane: Plane;
    startHit: Vector3;
    startVal: number;
  } | null>(null);

  const quat = useMemo(() => {
    const dir = new Vector3(...landmark.worldTangent).normalize();
    return new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), dir).toArray() as [
      number,
      number,
      number,
      number,
    ];
  }, [landmark.worldTangent[0], landmark.worldTangent[1], landmark.worldTangent[2]]);

  const onPointerDown = useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      if (!onChange) return;
      e.stopPropagation();
      const origin = new Vector3(...landmark.worldPosition);
      const tangent = new Vector3(...landmark.worldTangent).normalize();
      const camDir = camera.getWorldDirection(new Vector3());
      // Construct drag plane containing `tangent` and facing the camera as squarely as possible
      const side = new Vector3().crossVectors(camDir, tangent);
      const normal =
        side.lengthSq() > 1e-8
          ? new Vector3().crossVectors(tangent, side).normalize()
          : camDir.clone().negate();
      const plane = new Plane().setFromNormalAndCoplanarPoint(normal, origin);
      const startHit = e.ray.intersectPlane(plane, new Vector3()) ?? origin.clone();
      dragStateRef.current = { plane, startHit, startVal: landmark.value };
      (e.target as { setPointerCapture?: (id: number) => void })?.setPointerCapture?.(e.pointerId);
    },
    [camera, landmark, onChange],
  );

  const onPointerMove = useCallback(
    (e: ThreeEvent<PointerEvent>) => {
      const st = dragStateRef.current;
      if (!st || !onChange) return;
      e.stopPropagation();
      const hit = e.ray.intersectPlane(st.plane, new Vector3());
      if (!hit) return;
      const delta = hit.sub(st.startHit);
      const nextVal = dragCadParam(
        { ...landmark.descriptor, value: st.startVal },
        [delta.x, delta.y, delta.z],
      );
      if (nextVal !== values[landmark.id]) {
        const patch = { [landmark.id]: nextVal };
        onChange({ ...values, ...patch }, patch);
      }
    },
    [landmark, onChange, values],
  );

  const onPointerUp = useCallback((e: ThreeEvent<PointerEvent>) => {
    if (!dragStateRef.current) return;
    e.stopPropagation();
    dragStateRef.current = null;
    (e.target as { releasePointerCapture?: (id: number) => void })?.releasePointerCapture?.(e.pointerId);
  }, []);

  return (
    <mesh
      name={`KhrCadHandle_${landmark.id}`}
      position={landmark.worldPosition}
      quaternion={quat}
      onPointerDown={onPointerDown}
      onPointerMove={onPointerMove}
      onPointerUp={onPointerUp}
    >
      <coneGeometry args={[0.028, 0.075, 16]} />
      <meshStandardMaterial color={0x38bdf8} roughness={0.25} metalness={0.1} />
    </mesh>
  );
}

/**
 * Domain-agnostic interactive CAD & Rapier physics component (`@khr3/cad/react`).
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
  ...groupProps
}: KhrCadProps) {
  const compiled = useMemo(
    () => compileCadDocument(document, valueOverrides),
    [document, valueOverrides],
  );
  const parsedAsset = useMemo(
    () => (simulate ? compiled.compile< Parameters<NonNullable<typeof onAsset>>[0]["bodies"][number]["ref"]["current"] extends infer B ? NonNullable<B> : never, Parameters<NonNullable<typeof onAsset>>[0]["joints"][number]["ref"]["current"] extends infer J ? NonNullable<J> : never >() : null),
    [compiled, simulate],
  );
  const liveAssetRef = useRef<KhrParsedAsset | null>(null);

  useEffect(() => {
    onCompiled?.(compiled);
  }, [compiled, onCompiled]);

  const handleAsset = useCallback(
    (instance: KhrParsedAsset) => {
      liveAssetRef.current = instance;
      onAsset?.(instance);
    },
    [onAsset],
  );

  const handlePoke = useCallback(
    (e: ThreeEvent<MouseEvent>) => {
      if (!simulate || !pokeImpulseNs || !(pokeImpulseNs > 0)) return;
      const asset = liveAssetRef.current;
      if (!asset) return;
      let cur: unknown = e.object;
      while (cur && typeof cur === "object") {
        const hitBody = asset.bodies.find((b) => b.object === cur);
        const rb = hitBody?.ref.current;
        if (hitBody && rb && rb.isDynamic()) {
          e.stopPropagation();
          const jointInfo = compiled.joints.find((j) => j.childBodyId === hitBody.object.name);
          if (jointInfo && jointInfo.kind === "revolute") {
            const rot = rb.rotation();
            const bodyQuat = new Quaternion(rot.x, rot.y, rot.z, rot.w);
            const pos = rb.translation();
            const pivotWorld = new Vector3(...jointInfo.worldPivot);
            const axisWorld = new Vector3(...jointInfo.worldAxis).normalize();
            // Estimate current joint angle around axisWorld to toggle open vs close
            const twistDot = axisWorld.x * bodyQuat.x + axisWorld.y * bodyQuat.y + axisWorld.z * bodyQuat.z;
            const currentAngle = 2 * Math.atan2(twistDot, bodyQuat.w);
            const hi = jointInfo.limitsRadOrM ? jointInfo.limitsRadOrM[1] : Math.PI * 0.5;
            const lo = jointInfo.limitsRadOrM ? jointInfo.limitsRadOrM[0] : 0;
            const sign = Math.abs(hi - currentAngle) >= Math.abs(currentAngle - lo) ? 1 : -1;
            const hitPt = new Vector3(e.point.x, e.point.y, e.point.z);
            let lever = hitPt.clone().sub(pivotWorld);
            lever.addScaledVector(axisWorld, -lever.dot(axisWorld));
            if (lever.lengthSq() < 1e-4) {
              lever = new Vector3(pos.x, pos.y, pos.z).sub(pivotWorld);
              lever.addScaledVector(axisWorld, -lever.dot(axisWorld));
            }
            const tangent = new Vector3().crossVectors(axisWorld, lever);
            if (tangent.lengthSq() > 1e-8) {
              tangent.normalize().multiplyScalar(sign * pokeImpulseNs);
              rb.applyImpulseAtPoint(
                { x: tangent.x, y: tangent.y, z: tangent.z },
                { x: hitPt.x, y: hitPt.y, z: hitPt.z },
                true,
              );
              return;
            }
          }
          const dir = e.ray.direction.clone().normalize().multiplyScalar(pokeImpulseNs);
          rb.applyImpulseAtPoint(
            { x: dir.x, y: dir.y, z: dir.z },
            { x: e.point.x, y: e.point.y, z: e.point.z },
            true,
          );
          return;
        }
        cur = (cur as { parent?: unknown }).parent;
      }
    },
    [compiled.joints, pokeImpulseNs, simulate],
  );

  return (
    <group {...groupProps} onClick={pokeImpulseNs ? handlePoke : groupProps.onClick}>
      {simulate && parsedAsset ? (
        <>
          <KhrScene asset={parsedAsset} onAsset={handleAsset} />
          {compiled.breakaways.length > 0 && (
            <BreakawayMonitor
              assetRef={liveAssetRef}
              breakaways={compiled.breakaways}
              onBreakaway={onBreakaway}
            />
          )}
        </>
      ) : (
        <primitive object={compiled.scene} />
      )}
      {handles &&
        compiled.landmarks.map((lm) => (
          <LandmarkPin
            key={lm.id}
            landmark={lm}
            values={compiled.values}
            onChange={onChange}
          />
        ))}
      {handles &&
        compiled.joints.map((j) => (
          <JointGizmo
            key={`${j.parentBodyId}->${j.childBodyId}`}
            pivot={j.worldPivot}
            axis={j.worldAxis}
          />
        ))}
    </group>
  );
}

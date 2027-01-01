import type { KhrJointDriveSpec } from "@khr3/core";
import { Vector3 } from "three";
import type { Vec3 } from "./types.js";

export type CadLengthUnit = "m" | "mm" | "cm" | "in" | "ft";

export type CadParamUnit =
  | "m"
  | "mm"
  | "cm"
  | "in"
  | "ft"
  | "kg"
  | "g"
  | "lb"
  | "s"
  | "ms"
  | "rad"
  | "deg"
  | "kg/m3"
  | "kg/m³"
  | "g/cm3"
  | "kg*m2"
  | "kg*mm2"
  | "m/s"
  | "mm/s"
  | "rad/s"
  | "deg/s"
  | "N"
  | "Nm"
  | "Ns"
  | "hp"
  | "W"
  | "N/m"
  | "Ns/m"
  | "Nm/rad"
  | "Nms/rad"
  | "Hz"
  | "1/m"
  | "ratio"
  | "count";

export interface LandmarkHandle {
  id: string;
  value: number;
  min: number;
  max: number;
  tangent: Vec3;
}

export interface CadParamDescriptor extends LandmarkHandle {
  unit: CadParamUnit;
  step: number;
}

export function normalizeJointAxis(
  axis: Vec3,
  label = "joint",
): { primary: 0 | 1 | 2; unit: Vec3 } {
  if (!Array.isArray(axis) || axis.length !== 3 || !axis.every(Number.isFinite)) {
    throw new RangeError(`Invalid ${label} axis`);
  }
  const len = Math.hypot(axis[0], axis[1], axis[2]);
  if (!(len > 1e-8)) throw new RangeError(`Zero-length ${label} axis`);
  const unit: Vec3 = [axis[0] / len, axis[1] / len, axis[2] / len];
  const ax = Math.abs(unit[0]),
    ay = Math.abs(unit[1]),
    az = Math.abs(unit[2]);
  const primary: 0 | 1 | 2 = ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2;
  return { primary, unit };
}

/** Project a 3D world/asset drag delta onto a landmark handle's meters-per-unit tangent vector. */
export function dragLandmark(handle: LandmarkHandle, delta: Vec3): number {
  const t = new Vector3(...handle.tangent);
  const tLenSq = t.lengthSq();
  if (!(tLenSq > 1e-16)) throw new RangeError(`Zero tangent on landmark ${handle.id}`);
  const value = handle.value + t.dot(new Vector3(...delta)) / tLenSq;
  if (![value, handle.min, handle.max].every(Number.isFinite) || handle.min > handle.max) {
    throw new RangeError(`Invalid landmark ${handle.id}`);
  }
  return Math.max(handle.min, Math.min(handle.max, value));
}

export interface DrivenAxisInput {
  kind: "revolute" | "prismatic";
  axis: Vec3;
  limits?: [number, number] | null;
  stiffness: number;
  damping: number;
  mode?: "force" | "acceleration";
  maxForce?: number;
  positionTarget?: number;
  velocityTarget?: number;
}

export interface DrivenAxisResult {
  kind: "revolute" | "prismatic";
  axis: Vec3;
  limits: [number, number] | null;
  drive: KhrJointDriveSpec;
  drives: [KhrJointDriveSpec];
}

/** Author a hard-stopped or continuous driven joint axis in SI meters or radians. */
export function drivenAxis(spec: DrivenAxisInput): DrivenAxisResult {
  const {
    kind,
    limits: rawLimits,
    stiffness,
    damping,
    mode = "acceleration",
    maxForce,
    positionTarget = 0,
    velocityTarget = 0,
  } = spec;
  const [ax, ay, az] = spec.axis;
  const axisLen = Math.hypot(ax, ay, az);
  const hasLimits = rawLimits !== undefined && rawLimits !== null;
  const lo = hasLimits ? rawLimits[0] : -Infinity;
  const hi = hasLimits ? rawLimits[1] : Infinity;
  if (
    ![stiffness, damping, positionTarget, velocityTarget, ax, ay, az, axisLen].every(Number.isFinite) ||
    (hasLimits && (!Number.isFinite(lo) || !Number.isFinite(hi) || lo > hi)) ||
    (maxForce !== undefined && (!Number.isFinite(maxForce) || maxForce < 0)) ||
    (mode !== "force" && mode !== "acceleration") ||
    stiffness < 0 ||
    damping < 0 ||
    axisLen <= 1e-8
  ) {
    throw new RangeError("Invalid driven axis, limits or gains");
  }
  const { primary, unit: axis } = normalizeJointAxis(spec.axis, "drivenAxis");
  const clampedPosition = hasLimits ? Math.max(lo, Math.min(hi, positionTarget)) : positionTarget;
  const drive: KhrJointDriveSpec = {
    type: kind === "prismatic" ? "linear" : "angular",
    mode,
    axis: primary,
    positionTarget: clampedPosition,
    velocityTarget,
    stiffness,
    damping,
    ...(maxForce !== undefined ? { maxForce } : {}),
  };
  const limits: [number, number] | null = hasLimits ? [lo, hi] : null;
  return { kind, axis, limits, drive, drives: [drive] };
}

/** Validate a typed parameter edit without silently rounding or clamping out-of-range inputs. */
export function cadValue(p: Pick<CadParamDescriptor, "id" | "unit" | "min" | "max" | "step">, value: number): number {
  if (
    ![value, p.min, p.max, p.step].every(Number.isFinite) ||
    p.step <= 0 ||
    value < p.min ||
    value > p.max ||
    (p.unit === "count" && !Number.isSafeInteger(value))
  ) {
    throw new RangeError(`Invalid ${p.id} (${p.unit})`);
  }
  return value;
}

/** Continuous 3D handle drags snap to `p.step` and pass through `cadValue`. */
export function dragCadParam(p: CadParamDescriptor, delta: Vec3): number {
  const snapped = Math.round(dragLandmark(p, delta) / p.step) * p.step;
  return cadValue(p, Math.max(p.min, Math.min(p.max, snapped)));
}

import { normalizeJointAxis, type KhrJointDriveSpec } from '@khr3/core';
import { Vector3, type Vector3Tuple } from 'three';

export interface Landmark {
  id: string;
  label: string;
  position: Vector3Tuple;
  /** Local displacement in meters per unit of the edited parameter. */
  tangent: Vector3Tuple;
  value: number;
  min: number;
  max: number;
}

/** Project a drag measured from gesture start onto the parameter direction. */
export function dragLandmark(handle: Landmark, delta: Vector3Tuple): number {
  const t = new Vector3(...handle.tangent);
  const value = handle.value + t.dot(new Vector3(...delta)) / t.lengthSq();
  if (![value, handle.min, handle.max].every(Number.isFinite) || handle.min > handle.max)
    throw new RangeError('Invalid landmark ' + handle.id);
  return Math.max(handle.min, Math.min(handle.max, value));
}

export interface DrivenAxis {
  kind: 'prismatic' | 'revolute';
  axis: Vector3Tuple;
  /** Optional `[lo, hi]` hard stops (`lo <= hi`). Omit or pass `null` for continuous/unbounded motors (e.g. wheels, fans). */
  limits?: [number, number] | null;
  stiffness: number;
  damping: number;
  mode?: 'force' | 'acceleration';
  maxForce?: number;
  positionTarget?: number;
  velocityTarget?: number;
}

/** A hard stop and a motor are independent. Targets use meters or radians. */
export function drivenAxis(spec: DrivenAxis) {
  const {
    kind,
    limits: rawLimits,
    stiffness,
    damping,
    mode = 'acceleration',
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
    (hasLimits && (!Number.isFinite(lo) || !Number.isFinite(hi) || lo >= hi)) ||
    (maxForce !== undefined && (!Number.isFinite(maxForce) || maxForce < 0)) ||
    (mode !== 'force' && mode !== 'acceleration') ||
    stiffness < 0 ||
    damping < 0 ||
    axisLen <= 1e-8
  )
    throw new RangeError('Invalid driven axis, limits or gains');
  const { primary, unit: axis } = normalizeJointAxis(spec.axis, kind, 'drivenAxis');
  const clampedPosition = hasLimits ? Math.max(lo, Math.min(hi, positionTarget)) : positionTarget;
  const drive: KhrJointDriveSpec = {
    type: kind === 'prismatic' ? 'linear' : 'angular',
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

export type CadParamUnit = 'm' | 'rad' | 'ratio' | 'count' | 'kg' | 'W' | 'N' | 'kg/m3';

/** All lengths and displacements are in meters; all angles are in radians. */
export interface CadParamDescriptor extends Landmark {
  quantity: 'length' | 'angle' | 'ratio' | 'count' | 'mass' | 'power' | 'force' | 'density';
  unit: CadParamUnit;
  default: number;
  step: number;
  frame: 'asset' | 'body';
  datum?: string;
}

export interface CadRecipeSchema {
  key: string;
  parameters: readonly CadParamDescriptor[];
}

/** Validate a typed edit without silently rounding user input or clamping invalid documents. */
export function cadValue(p: CadParamDescriptor, value: number): number {
  if (
    ![value, p.min, p.max, p.step].every(Number.isFinite) ||
    p.step <= 0 ||
    value < p.min ||
    value > p.max ||
    (p.unit === 'count' && !Number.isSafeInteger(value))
  )
    throw new RangeError('Invalid ' + p.id + ' (' + p.unit + ')');
  return value;
}

/** Only continuous gestures snap. The result follows the same validation path as typing. */
export function dragCadParam(p: CadParamDescriptor, delta: Vector3Tuple): number {
  const snapped = Math.round(dragLandmark(p, delta) / p.step) * p.step;
  return cadValue(p, Math.max(p.min, Math.min(p.max, snapped)));
}

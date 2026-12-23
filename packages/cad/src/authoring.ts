import type { KhrJointDriveSpec } from '@khr3/core';
import { Vector3, type Vector3Tuple } from 'three';

export interface Landmark {
  id: string;
  label: string;
  position: Vector3Tuple;
  /** Local displacement in metres per unit of the edited parameter. */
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

/** Mass and principal moments of a uniform box in its own frame, in SI units. */
export function boxMassProperties(size: Vector3Tuple, density: number) {
  if (![...size, density].every(n => Number.isFinite(n) && n > 0))
    throw new RangeError('Dimensions and density must be finite and positive');
  const [x, y, z] = size;
  const mass = x * y * z * density;
  const moment = (a: number, b: number) => mass * (a*a + b*b) / 12;
  const inertiaDiagonal: Vector3Tuple = [moment(y,z), moment(x,z), moment(x,y)];
  return { mass, inertiaDiagonal };
}

export interface DrivenAxis {
  kind: 'prismatic' | 'revolute';
  axis: Vector3Tuple;
  limits: [number, number];
  stiffness: number;
  damping: number;
  positionTarget?: number;
  velocityTarget?: number;
}

/** A hard stop and a motor are independent. Targets use metres or radians. */
export function drivenAxis(spec: DrivenAxis) {
  const {kind, limits: [lo, hi], stiffness, damping, positionTarget = 0, velocityTarget = 0} = spec;
  const v = new Vector3(...spec.axis);
  if (![lo, hi, stiffness, damping, positionTarget, velocityTarget, v.length()].every(Number.isFinite)
      || lo >= hi || stiffness < 0 || damping < 0 || !v.length())
    throw new RangeError('Invalid driven axis, limits or gains');
  const axis = v.normalize().toArray();
  const largest = Math.max(...axis.map(Math.abs));
  const drive: KhrJointDriveSpec = {
    type: kind === 'prismatic' ? 'linear' : 'angular',
    mode: 'acceleration', axis: axis.findIndex(n => Math.abs(n) === largest) as 0 | 1 | 2,
    positionTarget: Math.max(lo, Math.min(hi, positionTarget)), velocityTarget, stiffness, damping,
  };
  const limits: [number, number] = [lo, hi];
  return { kind, axis, limits, drive, drives: [drive] };
}

/** Data-only workstation contract. Extras survive edits without reinterpretation. */
export interface WorkstationSchema<Extras extends Record<string, unknown> = Record<string, unknown>> {
  domain: string;
  archetypes: readonly string[];
  extras?: Extras;
}

/** Return an independent schema with verified keys, safe to persist with the recipe. */
export function workstationSchema<T extends WorkstationSchema>(schema: T, registry: Iterable<string>): T {
  const known = new Set(registry);
  if (!schema.domain.trim() || !schema.archetypes.length || new Set(schema.archetypes).size !== schema.archetypes.length)
    throw new RangeError('Expected a domain and distinct archetypes');
  for (const key of schema.archetypes)
    if (!known.has(key)) throw new RangeError('Unknown archetype ' + key);
  return structuredClone(schema);
}

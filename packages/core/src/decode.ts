import type { GltfJson } from "./glb.js";
import {
  isObj,
  KhrValidationError,
  type KhrCombineMode,
  type KhrJointDesc,
  type KhrPhysicsMaterial,
  type KhrRootPhysicsExt,
  type KhrSchemaCollisionFilter,
  type KhrSchemaShape,
} from "./schema.js";

/**
 * The one decoder for KHR_physics_rigid_bodies and KHR_implicit_shapes. The GLTFLoader plugin runs it
 * on the document: defaults are filled in, and a value or reference the mount could not use throws.
 * Schema validation beyond that belongs to the glTF validator.
 */

const COMBINE_MODES = new Set<unknown>(["average", "minimum", "maximum", "multiply"] satisfies KhrCombineMode[]);
const isNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
const isSize = (v: unknown) => isNum(v) && v >= 0;

function check(ok: boolean, label: string): asserts ok {
  if (!ok) throw new KhrValidationError(`Invalid ${label}`);
}

function table(value: unknown, label: string): Record<string, unknown>[] {
  check(value === undefined || (Array.isArray(value) && value.every(isObj)), label);
  return (value ?? []) as Record<string, unknown>[];
}

function numbers(raw: Record<string, unknown>, keys: string[], label: string, test: (v: unknown) => boolean = isNum): void {
  for (const key of keys) check(raw[key] === undefined || test(raw[key]), `${label}.${key}`);
}

function vectors(raw: Record<string, unknown>, keys: string[], size: number, label: string): void {
  const test = (v: unknown) => Array.isArray(v) && v.length === size && v.every(isNum);
  for (const key of keys) check(raw[key] === undefined || test(raw[key]), `${label}.${key}`);
}

const SHAPE_DEFAULTS = {
  box: {},
  sphere: { radius: 0.5 },
  capsule: { height: 0.5, radiusTop: 0.25, radiusBottom: 0.25 },
  cylinder: { height: 0.5, radiusTop: 0.25, radiusBottom: 0.25 },
  plane: { doubleSided: false },
} as const;

function decodeShape(raw: Record<string, unknown>, i: number): KhrSchemaShape {
  const label = `shapes[${i}]`, type = raw.type as keyof typeof SHAPE_DEFAULTS;
  check(typeof type === "string", `${label}.type`);
  // Another extension may define further types. The mount reports those it cannot build.
  if (!Object.hasOwn(SHAPE_DEFAULTS, type)) return raw as KhrSchemaShape;
  check(raw[type] === undefined || isObj(raw[type]), `${label}.${type}`);
  const body: Record<string, unknown> = { ...SHAPE_DEFAULTS[type], ...(raw[type] as object) };
  if (type === "box") {
    if (body.size === undefined) body.size = [1, 1, 1];
    check(Array.isArray(body.size) && body.size.length === 3 && body.size.every((v) => isNum(v) && v > 0), `${label}.box.size`);
  } else if (type === "sphere") check(isNum(body.radius) && body.radius > 0, `${label}.sphere.radius`);
  else if (type === "plane") {
    numbers(body, ["sizeX", "sizeZ"], `${label}.plane`, v => isNum(v) && v > 0);
    check(typeof body.doubleSided === "boolean", `${label}.plane.doubleSided`);
    check(!body.sizeX === !body.sizeZ, `${label}.plane: give both sizes or neither`);
  } else {
    numbers(body, ["height", "radiusTop", "radiusBottom"], `${label}.${type}`, isSize);
    check(body.height !== 0 && Boolean(body.radiusTop || body.radiusBottom), `${label}.${type}`);
  }
  return { ...raw, [type]: body } as KhrSchemaShape;
}

function decodeMaterial(raw: Record<string, unknown>, i: number): KhrPhysicsMaterial {
  const label = `physicsMaterials[${i}]`;
  numbers(raw, ["staticFriction", "dynamicFriction", "restitution"], label, isSize);
  for (const key of ["frictionCombine", "restitutionCombine"]) check(raw[key] === undefined || COMBINE_MODES.has(raw[key]), `${label}.${key}`);
  return { staticFriction: 0.6, dynamicFriction: 0.6, restitution: 0, ...raw };
}

function decodeFilter(raw: Record<string, unknown>, i: number): KhrSchemaCollisionFilter {
  const label = `collisionFilters[${i}]`;
  for (const key of ["collisionSystems", "collideWithSystems", "notCollideWithSystems"]) {
    const names = raw[key];
    check(names === undefined || (Array.isArray(names) && names.every((n) => typeof n === "string")), `${label}.${key}`);
  }
  check(!(raw.collideWithSystems && raw.notCollideWithSystems), `${label}: collideWithSystems excludes notCollideWithSystems`);
  return raw;
}

function decodeJoint(raw: Record<string, unknown>, i: number): KhrJointDesc {
  const isAxis = (v: unknown) => v === 0 || v === 1 || v === 2;
  table(raw.limits, `physicsJoints[${i}].limits`).forEach((limit, k) => {
    const label = `physicsJoints[${i}].limits[${k}]`;
    check((limit.linearAxes === undefined) !== (limit.angularAxes === undefined), `${label}: needs linearAxes or angularAxes`);
    const axes = limit.linearAxes ?? limit.angularAxes;
    check(Array.isArray(axes) && axes.length > 0 && axes.every(isAxis) && new Set(axes).size === axes.length, `${label} axes`);
    numbers(limit, ["min", "max"], label);
    numbers(limit, ["stiffness", "damping"], label, isSize);
    check(!(isNum(limit.min) && isNum(limit.max) && limit.min > limit.max), `${label}: min exceeds max`);
  });
  table(raw.drives, `physicsJoints[${i}].drives`).forEach((drive, k) => {
    const label = `physicsJoints[${i}].drives[${k}]`;
    check(drive.type === "linear" || drive.type === "angular", `${label}.type`);
    check(drive.mode === "force" || drive.mode === "acceleration", `${label}.mode`);
    check(isAxis(drive.axis), `${label}.axis`);
    numbers(drive, ["positionTarget", "velocityTarget"], label);
    numbers(drive, ["stiffness", "damping", "maxForce"], label, isSize);
  });
  if (raw.extras !== undefined) {
    check(isObj(raw.extras), `physicsJoints[${i}].extras`);
    const extras = raw.extras as Record<string, unknown>;
    const khr3 = extras.khr3;
    if (khr3 !== undefined) check(isObj(khr3), `physicsJoints[${i}].extras.khr3`);
    const brk = (khr3 as Record<string, unknown> | undefined)?.breakaway ?? extras.breakaway;
    if (brk !== undefined) {
      check(isObj(brk), `physicsJoints[${i}].extras.breakaway`);
      numbers(brk, ["maxForceN", "maxTorqueNm"], `physicsJoints[${i}].extras.breakaway`, (v) => isNum(v) && v > 0);
    }
  }
  return raw;
}

export function decodePhysics(json: GltfJson): { physics: KhrRootPhysicsExt; shapes: KhrSchemaShape[] | undefined } {
  const extensions = json.extensions ?? {};
  check(isObj(extensions), "extensions");
  const rawPhysics: unknown = extensions.KHR_physics_rigid_bodies ?? {}, rawShapes: unknown = extensions.KHR_implicit_shapes;
  check(isObj(rawPhysics), "KHR_physics_rigid_bodies");
  check(rawShapes === undefined || isObj(rawShapes), "KHR_implicit_shapes");
  const shapes = rawShapes && table(rawShapes.shapes, "shapes").map(decodeShape);
  const physicsMaterials = table(rawPhysics.physicsMaterials, "physicsMaterials").map(decodeMaterial);
  const collisionFilters = table(rawPhysics.collisionFilters, "collisionFilters").map(decodeFilter);
  const physicsJoints = table(rawPhysics.physicsJoints, "physicsJoints").map(decodeJoint);

  const nodes = json.nodes ?? [];
  const index = (value: unknown, list: readonly unknown[] | undefined, label: string) =>
    check(Number.isInteger(value) && (value as number) >= 0 && (value as number) < (list?.length ?? 0), `${label} ${String(value)}`);
  const geometry = (raw: unknown, label: string) => {
    check(isObj(raw), label);
    check((raw.shape !== undefined) !== (raw.mesh !== undefined || raw.node !== undefined), `${label}: needs a shape or a mesh`);
    if (raw.shape !== undefined) index(raw.shape, shapes, `${label}.shape`);
    if (raw.mesh !== undefined) index(raw.mesh, json.meshes, `${label}.mesh`);
    if (raw.node !== undefined) index(raw.node, nodes, `${label}.node`);
    check(raw.convexHull === undefined || typeof raw.convexHull === "boolean", `${label}.convexHull`);
  };
  nodes.forEach((node, i) => {
    const raw: unknown = node?.extensions?.KHR_physics_rigid_bodies;
    if (raw === undefined) return;
    const at = node.name ? `"${node.name}"` : `node ${i}`;
    check(isObj(raw), `physics on ${at}`);
    const { motion, collider, trigger, joint } = raw;
    if (motion !== undefined) {
      check(isObj(motion), `motion on ${at}`);
      check(motion.isKinematic === undefined || typeof motion.isKinematic === "boolean", `isKinematic on ${at}`);
      numbers(motion, ["mass"], `motion on ${at}`, isSize);
      numbers(motion, ["gravityFactor"], `motion on ${at}`);
      vectors(motion, ["centerOfMass", "inertiaDiagonal", "linearVelocity", "angularVelocity"], 3, `motion on ${at}`);
      vectors(motion, ["inertiaOrientation"], 4, `motion on ${at}`);
      check(!(motion.inertiaDiagonal as number[] | undefined)?.some((v) => v < 0), `inertiaDiagonal on ${at}`);
    }
    if (collider !== undefined) {
      check(isObj(collider), `collider on ${at}`);
      geometry(collider.geometry, `collider.geometry on ${at}`);
      if (collider.physicsMaterial !== undefined) index(collider.physicsMaterial, physicsMaterials, `physicsMaterial on ${at}`);
      if (collider.collisionFilter !== undefined) index(collider.collisionFilter, collisionFilters, `collisionFilter on ${at}`);
    }
    if (trigger !== undefined) {
      check(isObj(trigger) && (trigger.geometry === undefined) !== (trigger.nodes === undefined), `trigger on ${at}: needs geometry or nodes`);
      if (trigger.geometry !== undefined) geometry(trigger.geometry, `trigger.geometry on ${at}`);
      else {
        check(Array.isArray(trigger.nodes) && trigger.nodes.length > 0, `trigger.nodes on ${at}`);
        for (const child of trigger.nodes) index(child, nodes, `trigger.nodes on ${at}`);
      }
      if (trigger.collisionFilter !== undefined) index(trigger.collisionFilter, collisionFilters, `collisionFilter on ${at}`);
    }
    if (joint !== undefined) {
      check(isObj(joint), `joint on ${at}`);
      index(joint.joint, physicsJoints, `joint on ${at}`);
      index(joint.connectedNode, nodes, `connectedNode on ${at}`);
      check(joint.enableCollision === undefined || typeof joint.enableCollision === "boolean", `enableCollision on ${at}`);
    }
  });
  return { physics: { physicsMaterials, collisionFilters, physicsJoints }, shapes };
}

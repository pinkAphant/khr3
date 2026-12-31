import { snapshotSceneWithMountedSubtrees } from "./resources.js";
import { registerHeadlessDataTexturePlugin, isolateUnloadedTextures } from "./textures.js";
import { packJsonToGlb } from "./glb.js";
import { ensureHeadlessFileReader } from "./fileReader.js";
import * as THREE from "three";
import * as WebGLTextureUtils from "three/addons/utils/WebGLTextureUtils.js";
import { GLTFExporter, type GLTFExporterOptions, type GLTFExporterPlugin, type GLTFWriter } from "three/addons/exporters/GLTFExporter.js";
import {
  type KhrAttachmentFrame,
  type KhrCombineMode,
  type KhrExportNodeSpec,
  type KhrImplicitShape,
  type KhrJointDriveSpec,
  type KhrJointLimit,
  type KhrMotion,
  type KhrSchemaShape,
  type KhrShapeExtras,
  KhrValidationError,
  type QuatTuple,
  type Vec3Tuple,
} from "./schema.js";

const COMBINE_MODES = new Set<KhrCombineMode>(["average", "minimum", "maximum", "multiply"]);
export const isObj = (v: unknown): v is Record<string, unknown> => typeof v === "object" && v !== null && !Array.isArray(v);
const isFiniteNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v);
const isPosNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v > 0;
const isNonNegNum = (v: unknown): v is number => typeof v === "number" && Number.isFinite(v) && v >= 0;

export const isObject3D = (v: unknown): v is THREE.Object3D => isObj(v) && (v as { isObject3D?: boolean }).isObject3D === true;

function optNum(v: unknown, label: string, nonNeg = false): number | undefined {
  if (v === undefined) return undefined;
  if (!isFiniteNum(v) || (nonNeg && v < 0)) throw new KhrValidationError(`Invalid ${label}`);
  return v;
}

function readVec3(val: unknown, label: string): Vec3Tuple {
  if (!Array.isArray(val) || val.length !== 3 || !val.every(isFiniteNum)) throw new KhrValidationError(`Invalid ${label}`);
  return [val[0], val[1], val[2]];
}

function readQuat(val: unknown, label: string): QuatTuple {
  if (!Array.isArray(val) || val.length !== 4 || !val.every(isFiniteNum)) throw new KhrValidationError(`Invalid ${label}`);
  const n = Math.hypot(val[0], val[1], val[2], val[3]);
  if (!(n > 1e-6)) throw new KhrValidationError(`Zero-norm quaternion in ${label}`);
  return [val[0] / n, val[1] / n, val[2] / n, val[3] / n];
}

export interface MutableGltfJson {
  scene?: number;
  scenes?: Array<{ nodes?: number[]; extras?: Record<string, unknown>; extensions?: Record<string, unknown> }>;
  extras?: Record<string, unknown>;
  extensionsUsed?: string[];
  extensions?: Record<string, unknown>;
  nodes?: Array<{
    name?: string;
    mesh?: number;
    children?: number[];
    translation?: number[];
    rotation?: number[];
    extras?: Record<string, unknown>;
    extensions?: Record<string, unknown>;
  }>;
}

function encodeShape(shape: KhrImplicitShape, nodeName: string): KhrSchemaShape {
  if (shape.type === "box") {
    if (!Array.isArray(shape.size) || shape.size.length !== 3 || !shape.size.every(isPosNum)) {
      throw new KhrValidationError(`Invalid box.size on "${nodeName}"`);
    }
    return withBorder({ type: "box", box: { size: shape.size } }, shape.borderRadius, nodeName);
  }
  if (shape.type === "sphere") {
    if (!isPosNum(shape.radius)) throw new KhrValidationError(`Invalid sphere.radius on "${nodeName}"`);
    return { type: "sphere", sphere: { radius: shape.radius } };
  }
  if (shape.type === "plane") {
    if (!isNonNegNum(shape.sizeX) || !isNonNegNum(shape.sizeZ) || (shape.sizeX === 0) !== (shape.sizeZ === 0) || typeof shape.doubleSided !== "boolean") {
      throw new KhrValidationError(`Invalid plane on "${nodeName}"`);
    }
    return { type: "plane", plane: { sizeX: shape.sizeX, sizeZ: shape.sizeZ, doubleSided: shape.doubleSided } };
  }
  if (!isPosNum(shape.height) || !isNonNegNum(shape.radiusTop) || !isNonNegNum(shape.radiusBottom) || !(shape.radiusTop || shape.radiusBottom)) {
    throw new KhrValidationError(`Invalid ${shape.type} on "${nodeName}"`);
  }
  const round = { height: shape.height, radiusTop: shape.radiusTop, radiusBottom: shape.radiusBottom };
  return shape.type === "capsule"
    ? { type: "capsule", capsule: round }
    : withBorder({ type: "cylinder", cylinder: round }, shape.borderRadius, nodeName);
}

function withBorder<T extends KhrSchemaShape>(out: T, borderRadius: number | undefined, nodeName: string): T {
  if (borderRadius === undefined || borderRadius === 0) return out;
  if (!isPosNum(borderRadius)) throw new KhrValidationError(`Invalid borderRadius on "${nodeName}"`);
  if (out.type === "box" && out.box?.size && borderRadius >= Math.min(...out.box.size) / 2) {
    throw new KhrValidationError(`Invalid box borderRadius on "${nodeName}"`);
  }
  if (out.type === "cylinder") {
    const { height = 0, radiusTop = 0, radiusBottom = 0 } = out.cylinder ?? {};
    if ((radiusTop && radiusBottom && radiusTop !== radiusBottom) ||
        borderRadius >= Math.min(height / 2, Math.max(radiusTop, radiusBottom))) {
      throw new KhrValidationError(`Invalid cylinder or cone borderRadius on "${nodeName}"`);
    }
  }
  return { ...out, extras: { khr3: { borderRadius } } };
}

function encodeMotion(m: KhrMotion, name: string): Record<string, unknown> {
  if (!isObj(m) || (m.isKinematic !== undefined && typeof m.isKinematic !== "boolean")) {
    throw new KhrValidationError(`Invalid motion on "${name}"`);
  }
  const out: Record<string, unknown> = { ...(m.isKinematic === undefined ? {} : { isKinematic: m.isKinematic }) };
  if (m.mass !== undefined) out.mass = optNum(m.mass, `${name}.motion.mass`, true);
  if (m.gravityFactor !== undefined) out.gravityFactor = optNum(m.gravityFactor, `${name}.motion.gravityFactor`);
  for (const k of ["centerOfMass", "linearVelocity", "angularVelocity", "inertiaDiagonal"] as const) {
    if (m[k] !== undefined) out[k] = readVec3(m[k], `${name}.motion.${k}`);
  }
  if ((out.inertiaDiagonal as Vec3Tuple | undefined)?.some((n) => n < 0)) {
    throw new KhrValidationError(`Negative inertiaDiagonal on "${name}"`);
  }
  if (m.inertiaOrientation !== undefined) out.inertiaOrientation = readQuat(m.inertiaOrientation, `${name}.motion.inertiaOrientation`);
  return out;
}

function normalizeAxis(axis: unknown, nodeName: string): { primary: 0 | 1 | 2; unit: Vec3Tuple } {
  const [x, y, z] = readVec3(axis, `joint.axis on "${nodeName}"`);
  const len = Math.hypot(x, y, z);
  if (len <= 1e-8) throw new KhrValidationError(`Zero joint.axis on "${nodeName}"`);
  const ux = x / len, uy = y / len, uz = z / len;
  const ax = Math.abs(ux), ay = Math.abs(uy), az = Math.abs(uz);
  return { primary: ax >= ay && ax >= az ? 0 : ay >= az ? 1 : 2, unit: [ux, uy, uz] };
}

function validateLimit(lim: KhrJointLimit, label: string): KhrJointLimit {
  if (!isObj(lim) || (lim.linearAxes === undefined) === (lim.angularAxes === undefined)) {
    throw new KhrValidationError(`${label} needs linearAxes XOR angularAxes`);
  }
  const isAng = lim.angularAxes !== undefined;
  const raw = (isAng ? lim.angularAxes : lim.linearAxes)!;
  if (!Array.isArray(raw) || !raw.length || raw.length > 3 || new Set(raw).size !== raw.length) {
    throw new KhrValidationError(`${label} invalid axes`);
  }
  const axes = raw.map((ax) => {
    if (ax !== 0 && ax !== 1 && ax !== 2) throw new KhrValidationError(`${label} invalid axis ${String(ax)}`);
    return ax;
  });
  const min = optNum(lim.min, `${label}.min`);
  const max = optNum(lim.max, `${label}.max`);
  if (min !== undefined && max !== undefined && min > max) throw new KhrValidationError(`${label} min > max`);
  const stiffness = lim.stiffness === Infinity ? undefined : optNum(lim.stiffness, `${label}.stiffness`, true);
  const damping = optNum(lim.damping, `${label}.damping`, true);
  return {
    ...(isAng ? { angularAxes: axes } : { linearAxes: axes }),
    ...(min === undefined ? {} : { min }),
    ...(max === undefined ? {} : { max }),
    ...(stiffness === undefined ? {} : { stiffness }),
    ...(damping === undefined ? {} : { damping }),
  };
}

function encodeDrive(d: KhrJointDriveSpec, defType: "linear" | "angular", defAxis: 0 | 1 | 2, name: string): Record<string, unknown> {
  if (!isObj(d) || (d.mode !== "force" && d.mode !== "acceleration")) throw new KhrValidationError(`Invalid drive.mode on "${name}"`);
  if (d.type !== undefined && d.type !== "linear" && d.type !== "angular") throw new KhrValidationError(`Invalid drive.type on "${name}"`);
  if (d.axis !== undefined && d.axis !== 0 && d.axis !== 1 && d.axis !== 2) throw new KhrValidationError(`Invalid drive.axis on "${name}"`);
  const positionTarget = optNum(d.positionTarget, `drive.positionTarget on "${name}"`);
  const velocityTarget = optNum(d.velocityTarget, `drive.velocityTarget on "${name}"`);
  if (positionTarget === undefined && velocityTarget === undefined) throw new KhrValidationError(`Drive on "${name}" needs target`);
  const stiffness = optNum(d.stiffness, `drive.stiffness on "${name}"`, true);
  const damping = optNum(d.damping, `drive.damping on "${name}"`, true);
  const maxForce = optNum(d.maxForce, `drive.maxForce on "${name}"`, true);
  return {
    type: d.type ?? defType,
    mode: d.mode,
    axis: d.axis ?? defAxis,
    ...(positionTarget === undefined ? {} : { positionTarget }),
    ...(velocityTarget === undefined ? {} : { velocityTarget }),
    ...(stiffness === undefined ? {} : { stiffness }),
    ...(damping === undefined ? {} : { damping }),
    ...(maxForce === undefined ? {} : { maxForce }),
  };
}

function isKhrLimitArray(limits: NonNullable<KhrExportNodeSpec["joint"]>["limits"]): limits is readonly KhrJointLimit[] {
  if (!Array.isArray(limits)) return false;
  const arr = limits as readonly unknown[];
  return arr.length === 0 || isObj(arr[0]);
}

function encodeJoint(j: NonNullable<KhrExportNodeSpec["joint"]>, name: string): Record<string, unknown> {
  const kind = j.kind ?? "generic";
  if (kind !== "fixed" && kind !== "spherical" && kind !== "revolute" && kind !== "prismatic" && kind !== "generic") {
    throw new KhrValidationError(`Invalid joint.kind "${String(j.kind)}" on "${name}"`);
  }
  const drives = j.drives ?? (j.drive ? [j.drive] : []);
  if (kind === "fixed") {
    if (drives.length || j.limits || j.limitStiffness !== undefined || j.limitDamping !== undefined) {
      throw new KhrValidationError(`Fixed joint on "${name}" cannot define limits or drives`);
    }
    return { limits: [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: [0, 1, 2], min: 0, max: 0 }] };
  }
  if (kind === "generic" || kind === "spherical") {
    if (j.limits && !isKhrLimitArray(j.limits)) throw new KhrValidationError(`${kind} joint on "${name}" needs KHR limits[]`);
    const raw = (j.limits ?? []).map((lim) => validateLimit(lim, `joint.limits on "${name}"`));
    const limits = kind === "spherical" ? [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, ...raw] : raw;
    const encodedDrives = drives.map((d) => {
      if (kind === "spherical" && d.type !== undefined && d.type !== "angular") throw new KhrValidationError(`Spherical drive on "${name}" must be angular`);
      const type = kind === "spherical" ? "angular" : d.type;
      if (type !== "linear" && type !== "angular") throw new KhrValidationError(`Drive on "${name}" requires type`);
      if (d.axis !== 0 && d.axis !== 1 && d.axis !== 2) throw new KhrValidationError(`Drive on "${name}" requires axis`);
      return encodeDrive(d, type, d.axis, name);
    });
    return { ...(limits.length ? { limits } : {}), ...(encodedDrives.length ? { drives: encodedDrives } : {}) };
  }
  if (isKhrLimitArray(j.limits)) {
    throw new KhrValidationError(`${kind} joint on "${name}" expects [min, max] tuple limits, not KHR limits[]`);
  }

  const { primary: ax } = normalizeAxis(j.axis ?? [1, 0, 0], name);
  const locked = ([0, 1, 2] as const).filter((i) => i !== ax);
  const tuple = j.limits as [number, number] | null | undefined;
  if (tuple && (!isFiniteNum(tuple[0]) || !isFiniteNum(tuple[1]) || tuple[0] > tuple[1])) {
    throw new KhrValidationError(`Invalid joint.limits on "${name}"`);
  }
  const stiffness = optNum(j.limitStiffness, `joint.limitStiffness on "${name}"`, true);
  const damping = optNum(j.limitDamping, `joint.limitDamping on "${name}"`, true);
  const freeKey = kind === "revolute" ? "angularAxes" : "linearAxes";
  const free =
    tuple || stiffness !== undefined || damping !== undefined
      ? [{ [freeKey]: [ax], ...(tuple ? { min: tuple[0], max: tuple[1] } : {}), ...(stiffness === undefined ? {} : { stiffness }), ...(damping === undefined ? {} : { damping }) }]
      : [];
  const expType = kind === "revolute" ? "angular" : "linear";
  for (const d of drives) {
    if ((d.type !== undefined && d.type !== expType) || (d.axis !== undefined && d.axis !== ax)) {
      throw new KhrValidationError(`Mismatched drive axis/type on "${name}"`);
    }
  }
  return {
    limits: kind === "revolute"
      ? [{ linearAxes: [0, 1, 2], min: 0, max: 0 }, { angularAxes: locked, min: 0, max: 0 }, ...free]
      : [{ angularAxes: [0, 1, 2], min: 0, max: 0 }, { linearAxes: locked, min: 0, max: 0 }, ...free],
    ...(drives.length ? { drives: drives.map((d) => encodeDrive(d, expType, ax, name)) } : {}),
  };
}

function encodeMaterial(col: NonNullable<KhrExportNodeSpec["collider"]>, name: string): Record<string, unknown> | null {
  const f = optNum(col.friction, `friction on "${name}"`, true);
  const sf = optNum(col.staticFriction, `staticFriction on "${name}"`, true) ?? f;
  const df = optNum(col.dynamicFriction, `dynamicFriction on "${name}"`, true) ?? f;
  const rest = optNum(col.restitution, `restitution on "${name}"`, true);
  for (const v of [col.frictionCombine, col.restitutionCombine]) {
    if (v !== undefined && !COMBINE_MODES.has(v)) throw new KhrValidationError(`Invalid combine mode on "${name}"`);
  }
  if (sf === undefined && df === undefined && rest === undefined && !col.frictionCombine && !col.restitutionCombine) return null;
  return {
    ...(sf === undefined ? {} : { staticFriction: sf }),
    ...(df === undefined ? {} : { dynamicFriction: df }),
    ...(rest === undefined ? {} : { restitution: rest }),
    ...(col.frictionCombine ? { frictionCombine: col.frictionCombine } : {}),
    ...(col.restitutionCombine ? { restitutionCombine: col.restitutionCombine } : {}),
  };
}

function encodeFilter(
  col: { collisionSystems?: string[]; collideWithSystems?: string[]; notCollideWithSystems?: string[] },
  name: string,
): Record<string, unknown> | null {
  if (col.collideWithSystems !== undefined && col.notCollideWithSystems !== undefined) {
    throw new KhrValidationError(`"${name}" cannot specify both collideWithSystems and notCollideWithSystems`);
  }
  if (!col.collisionSystems && !col.collideWithSystems && !col.notCollideWithSystems) return null;
  const sys = (arr: string[]) => {
    if (!Array.isArray(arr) || arr.some((s) => typeof s !== "string" || !s)) throw new KhrValidationError(`Invalid collision filter on "${name}"`);
    return [...new Set(arr)];
  };
  return {
    ...(col.collisionSystems ? { collisionSystems: sys(col.collisionSystems) } : {}),
    ...(col.collideWithSystems ? { collideWithSystems: sys(col.collideWithSystems) } : {}),
    ...(col.notCollideWithSystems ? { notCollideWithSystems: sys(col.notCollideWithSystems) } : {}),
  };
}

function intern(table: Record<string, unknown>[], map: Map<string, number>, item: Record<string, unknown>): number {
  const key = JSON.stringify(item);
  let idx = map.get(key);
  if (idx === undefined) map.set(key, (idx = table.push(item) - 1));
  return idx;
}

function attachmentFrames(
  child: THREE.Object3D,
  parent: THREE.Object3D,
  label: string,
  joint: NonNullable<KhrExportNodeSpec["joint"]>,
): [{ translation: number[]; rotation: number[] }, { translation: number[]; rotation: number[] }] {
  const pose = (frame?: KhrAttachmentFrame) => ({
    p: new THREE.Vector3(...readVec3(frame?.translation ?? [0, 0, 0], "frame.translation")),
    q: new THREE.Quaternion(...readQuat(frame?.rotation ?? [0, 0, 0, 1], "frame.rotation")),
  });
  const b = pose(joint.frame);
  const a = joint.connectedFrame
    ? pose(joint.connectedFrame)
    : {
        p: parent.worldToLocal(child.localToWorld(b.p.clone())),
        q: parent.getWorldQuaternion(new THREE.Quaternion()).invert().multiply(child.getWorldQuaternion(new THREE.Quaternion())).multiply(b.q),
      };
  if ((joint.kind === "revolute" || joint.kind === "prismatic") && !isKhrLimitArray(joint.limits)) {
    const { primary, unit } = normalizeAxis(joint.axis ?? [1, 0, 0], label);
    const turn = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3().setComponent(primary, 1), new THREE.Vector3(...unit));
    a.q.multiply(turn);
    b.q.multiply(turn);
  }
  return [
    { translation: a.p.toArray(), rotation: a.q.normalize().toArray() },
    { translation: b.p.toArray(), rotation: b.q.normalize().toArray() },
  ];
}

export interface KhrSpecPatchContext {
  gltf: MutableGltfJson;
  specs: readonly KhrExportNodeSpec[];
  sceneExtras?: Record<string, unknown>;
  objectToNodeIdx: ReadonlyMap<THREE.Object3D, number>;
  visibleByName: ReadonlyMap<string, readonly THREE.Object3D[]>;
  nodeIdxToObject?: ReadonlyMap<number, THREE.Object3D>;
  onNodeExtras?: (nodeIdx: number, extras: Record<string, unknown>) => void;
  onNodeExtensions?: (nodeIdx: number, extensions: Record<string, unknown>) => void;
  onJointAttachmentNodes?: (
    connIdx: number,
    firstIdx: number,
    firstPose: { translation: number[]; rotation: number[] },
    targetIdx: number,
    connectedIdx: number,
    connectedPose: { translation: number[]; rotation: number[] },
  ) => void;
}

export function applyKhrSpecsToGltf(ctx: KhrSpecPatchContext): void {
  const { gltf, specs, sceneExtras, objectToNodeIdx, visibleByName, nodeIdxToObject } = ctx;
  const nodes = (gltf.nodes ??= []);
  const nameToIndices = new Map<string, number[]>();
  nodes.forEach((n, idx) => {
    if (n.name) nameToIndices.set(n.name, [...(nameToIndices.get(n.name) ?? []), idx]);
  });

  const resolveTarget = (obj: unknown, name: string | undefined, role: string) => {
    if (obj !== undefined) {
      if (!isObject3D(obj)) throw new KhrValidationError(`exportKhrGlb: ${role} must be a THREE.Object3D`);
      const label = name || obj.name || "<unnamed>";
      const idx = objectToNodeIdx.get(obj);
      if (idx === undefined) throw new KhrValidationError(`exportKhrGlb: missing scene node "${label}"`);
      return { idx, object: obj, label };
    }
    if (name === undefined) throw new KhrValidationError(`exportKhrGlb: ${role} requires node or nodeName`);
    const list = nameToIndices.get(name);
    if (!list?.length) throw new KhrValidationError(`exportKhrGlb: missing scene node "${name}"`);
    if (list.length > 1) throw new KhrValidationError(`exportKhrGlb: ambiguous duplicate scene node "${name}" (${list.length} matches)`);
    const idx = list[0]!;
    const foundObj = nodeIdxToObject?.get(idx) ?? visibleByName.get(name)?.[0];
    if (!foundObj) throw new KhrValidationError(`exportKhrGlb: missing scene node "${name}"`);
    return { idx, object: foundObj, label: name };
  };

  const seenNodes = new Set<number>();
  const used = new Set(gltf.extensionsUsed ?? []);
  const sceneDef = gltf.scenes?.[gltf.scene ?? 0];
  if (sceneDef?.extensions) {
    for (const rootExt of ["KHR_physics_rigid_bodies", "KHR_implicit_shapes"] as const) {
      if (sceneDef.extensions[rootExt] !== undefined) {
        gltf.extensions ??= {};
        gltf.extensions[rootExt] ??= sceneDef.extensions[rootExt];
        delete sceneDef.extensions[rootExt];
        used.add(rootExt);
      }
    }
    if (Object.keys(sceneDef.extensions).length === 0) delete sceneDef.extensions;
  }
  // Spec entries append after raw root tables so indices already authored on raw nodes stay valid.
  const rawShapes = gltf.extensions?.KHR_implicit_shapes as { shapes?: Record<string, unknown>[] } | undefined;
  const rawPhysics = gltf.extensions?.KHR_physics_rigid_bodies as
    | Partial<Record<"physicsMaterials" | "collisionFilters" | "physicsJoints", Record<string, unknown>[]>>
    | undefined;
  const shapes = [...(rawShapes?.shapes ?? [])], shapeMap = new Map<string, number>();
  const materials = [...(rawPhysics?.physicsMaterials ?? [])], matMap = new Map<string, number>();
  const filters = [...(rawPhysics?.collisionFilters ?? [])], filterMap = new Map<string, number>();
  const joints = [...(rawPhysics?.physicsJoints ?? [])], jointMap = new Map<string, number>();
  let hasPhysics = false;

  const encodeGeoRef = (
    item: KhrShapeExtras & { shape?: KhrImplicitShape; meshNode?: THREE.Object3D; meshNodeName?: string; convexHull?: boolean },
    label: string,
  ): Record<string, unknown> => {
    const hasMesh = item.meshNode !== undefined || item.meshNodeName !== undefined;
    if (Number(item.shape !== undefined) + Number(hasMesh) !== 1 || (item.shape && item.convexHull !== undefined)) {
      throw new KhrValidationError(`exportKhrGlb: ${label} requires shape XOR meshNode`);
    }
    const { meshMode, compound, heightfield, voxelSize, borderRadius } = item;
    const modes = [meshMode !== undefined, !!compound, !!heightfield, voxelSize !== undefined].filter(Boolean).length;
    if (item.shape) {
      if (modes || borderRadius !== undefined) throw new KhrValidationError(`${label} cannot mix mesh options with an implicit shape`);
      return { shape: intern(shapes, shapeMap, encodeShape(item.shape, label)) };
    }
    if (typeof item.convexHull !== "boolean") throw new KhrValidationError(`exportKhrGlb: ${label} requires boolean convexHull`);
    if (modes > 1 || (meshMode !== undefined && meshMode !== "convexMesh" && meshMode !== "convexDecomposition") ||
        ((compound || meshMode === "convexMesh") && !item.convexHull) ||
        ((heightfield || voxelSize !== undefined || meshMode === "convexDecomposition") && item.convexHull)) {
      throw new KhrValidationError(`${label} has incompatible mesh options or convexHull flag`);
    }
    const geo: Record<string, unknown> = { node: resolveTarget(item.meshNode, item.meshNodeName, label).idx, convexHull: item.convexHull };
    const khr3: KhrShapeExtras = {};
    if (borderRadius !== undefined && borderRadius !== 0) {
      if (!isPosNum(borderRadius) || heightfield || voxelSize !== undefined || meshMode === "convexDecomposition") {
        throw new KhrValidationError(`exportKhrGlb: ${label} invalid borderRadius`);
      }
      khr3.borderRadius = borderRadius;
    }
    if (voxelSize !== undefined) {
      const vs = typeof voxelSize === "number" ? [voxelSize, voxelSize, voxelSize] : voxelSize;
      if (!Array.isArray(vs) || vs.length !== 3 || !vs.every(isPosNum)) throw new KhrValidationError(`exportKhrGlb: ${label} invalid voxelSize`);
      khr3.voxelSize = voxelSize;
    }
    if (meshMode) khr3.meshMode = meshMode;
    if (compound) khr3.compound = true;
    if (heightfield) khr3.heightfield = true;
    if (Object.keys(khr3).length) geo.extras = { khr3 };
    return geo;
  };

  for (const spec of specs) {
    if (!isObj(spec)) throw new KhrValidationError("exportKhrGlb: spec must be an object");
    const target = resolveTarget(spec.node, spec.nodeName, "spec");
    if (seenNodes.has(target.idx)) throw new KhrValidationError(`exportKhrGlb: duplicate spec for node "${target.label}"`);
    seenNodes.add(target.idx);
    const node = nodes[target.idx]!;

    if (spec.extras) {
      node.extras = { ...node.extras, ...spec.extras };
      ctx.onNodeExtras?.(target.idx, spec.extras);
    }
    if (spec.extensions !== undefined) {
      if (!isObj(spec.extensions)) throw new KhrValidationError(`exportKhrGlb: extensions on "${target.label}" must be an object`);
      if (
        Object.hasOwn(spec.extensions, "KHR_physics_rigid_bodies") &&
        spec.extensions.KHR_physics_rigid_bodies !== undefined &&
        (spec.motion || spec.collider || spec.trigger || spec.joint)
      ) {
        throw new KhrValidationError(`exportKhrGlb: "${target.label}" mixes raw KHR_physics_rigid_bodies with spec fields`);
      }
      node.extensions = { ...node.extensions, ...spec.extensions };
      for (const extName of Object.keys(spec.extensions)) used.add(extName);
      ctx.onNodeExtensions?.(target.idx, spec.extensions);
    }

    const khr: Record<string, unknown> = {};
    if (spec.motion) {
      hasPhysics = true;
      khr.motion = encodeMotion(spec.motion, spec.nodeName ?? target.label);
    }
    if (spec.collider) {
      hasPhysics = true;
      const mat = encodeMaterial(spec.collider, target.label);
      const filter = encodeFilter(spec.collider, target.label);
      khr.collider = {
        geometry: encodeGeoRef(spec.collider, target.label),
        ...(mat ? { physicsMaterial: intern(materials, matMap, mat) } : {}),
        ...(filter ? { collisionFilter: intern(filters, filterMap, filter) } : {}),
      };
    }
    if (spec.trigger) {
      hasPhysics = true;
      const filter = encodeFilter(spec.trigger, target.label);
      khr.trigger = {
        geometry: encodeGeoRef(spec.trigger, target.label),
        ...(filter ? { collisionFilter: intern(filters, filterMap, filter) } : {}),
      };
    }
    if (spec.joint) {
      hasPhysics = true;
      const connTarget = resolveTarget(spec.joint.connectedNode, spec.joint.connectedNodeName, `joint on "${target.label}"`);
      if (connTarget.idx === target.idx) throw new KhrValidationError(`exportKhrGlb: joint on "${target.label}" cannot connect to itself`);
      const jIdx = intern(joints, jointMap, encodeJoint(spec.joint, target.label));
      const [a, b] = attachmentFrames(target.object, connTarget.object, target.label, spec.joint);
      const connectedNode = nodes.push(b) - 1;
      const joint = { joint: jIdx, connectedNode, enableCollision: spec.joint.enableCollision ?? false };
      const first = nodes.push({ ...a, extensions: { KHR_physics_rigid_bodies: { joint } } }) - 1;
      (nodes[connTarget.idx]!.children ??= []).push(first);
      (node.children ??= []).push(connectedNode);
      ctx.onJointAttachmentNodes?.(connTarget.idx, first, a, target.idx, connectedNode, b);
    }
    if (Object.keys(khr).length > 0) node.extensions = { ...node.extensions, KHR_physics_rigid_bodies: khr };
  }

  if (sceneExtras) {
    const holder = sceneDef ?? gltf;
    holder.extras = { ...holder.extras, ...sceneExtras };
  }
  if (shapes.length > 0) {
    used.add("KHR_implicit_shapes");
    gltf.extensions ??= {};
    gltf.extensions.KHR_implicit_shapes = { ...rawShapes, shapes };
  }
  if (hasPhysics) {
    used.add("KHR_physics_rigid_bodies");
    gltf.extensions ??= {};
    gltf.extensions.KHR_physics_rigid_bodies = {
      ...rawPhysics,
      ...(materials.length > 0 ? { physicsMaterials: materials } : {}),
      ...(filters.length > 0 ? { collisionFilters: filters } : {}),
      ...(joints.length > 0 ? { physicsJoints: joints } : {}),
    };
  }
  if (used.size > 0) gltf.extensionsUsed = [...used];
}

function collectVisibleByName(root: THREE.Object3D): Map<string, THREE.Object3D[]> {
  const byName = new Map<string, THREE.Object3D[]>();
  const visit = (obj: THREE.Object3D): void => {
    if (!obj.visible) return;
    if (obj.name) byName.set(obj.name, [...(byName.get(obj.name) ?? []), obj]);
    for (const child of obj.children) visit(child);
  };
  if (root instanceof THREE.Scene) for (const child of root.children) visit(child);
  else visit(root);
  return byName;
}

interface KhrGLTFWriter extends GLTFWriter {
  json: MutableGltfJson;
  nodeMap: Map<THREE.Object3D, number>;
  extensionsUsed: Record<string, boolean>;
}

export function createKhrExporterPlugin(
  root: THREE.Object3D,
  specs: readonly KhrExportNodeSpec[] = [],
  sceneExtras?: Record<string, unknown>,
): (writer: GLTFWriter) => GLTFExporterPlugin {
  for (const spec of specs) {
    if (!isObj(spec)) throw new KhrValidationError("exportKhrGlb: spec must be an object");
    for (const [obj, role] of [
      [spec.node, "spec.node"],
      [spec.collider?.meshNode, "collider.meshNode"],
      [spec.trigger?.meshNode, "trigger.meshNode"],
      [spec.joint?.connectedNode, "joint.connectedNode"],
    ] as const) {
      if (obj !== undefined && !isObject3D(obj)) throw new KhrValidationError(`exportKhrGlb: ${role} must be a THREE.Object3D`);
    }
  }
  const visibleByName = collectVisibleByName(root);
  return (rawWriter: GLTFWriter): GLTFExporterPlugin => {
    const writer = rawWriter as KhrGLTFWriter;
    return {
      afterParse() {
        applyKhrSpecsToGltf({ gltf: writer.json, specs, sceneExtras, objectToNodeIdx: writer.nodeMap, visibleByName });
        for (const ext of writer.json.extensionsUsed ?? []) writer.extensionsUsed[ext] = true;
      },
    };
  };
}

export async function exportKhrGlb(
  root: THREE.Object3D,
  specs: readonly KhrExportNodeSpec[] = [],
  sceneExtras?: Record<string, unknown>,
  options: Omit<GLTFExporterOptions, "binary"> = {},
): Promise<ArrayBuffer> {
  if (!isObject3D(root)) throw new KhrValidationError("exportKhrGlb: root must be a THREE.Object3D");
  return writeGlb(root, options, specs, sceneExtras);
}

export function exportSceneToRawGlb(
  root: THREE.Object3D,
  options: Omit<GLTFExporterOptions, "binary"> = {},
): Promise<ArrayBuffer> {
  return writeGlb(root, options);
}

async function writeGlb(
  source: THREE.Object3D,
  options: Omit<GLTFExporterOptions, "binary">,
  specs?: readonly KhrExportNodeSpec[],
  sceneExtras?: Record<string, unknown>,
): Promise<ArrayBuffer> {
  ensureHeadlessFileReader();
  const root = snapshotSceneWithMountedSubtrees(source);
  root.updateMatrixWorld(true);
  const exporter = new GLTFExporter();
  registerHeadlessDataTexturePlugin(exporter);
  if (typeof document !== "undefined") exporter.setTextureUtils(WebGLTextureUtils);
  if (specs) exporter.register(createKhrExporterPlugin(root, specs, sceneExtras));
  const swaps = isolateUnloadedTextures(root);
  try {
    const res = await exporter.parseAsync(root, {
      ...(specs ? { animations: source.animations ?? [], includeCustomExtensions: true } : {}),
      ...options,
      binary: true,
    });
    return res instanceof ArrayBuffer ? res : packJsonToGlb(res);
  } finally {
    for (const { mesh, origMat, clones } of swaps) {
      mesh.material = origMat;
      for (const clone of clones) clone.dispose();
    }
  }
}

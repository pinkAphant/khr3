import { compileKhrBundle, type KhrAssetBundle } from "@khr3/core/bundle";
import type { KhrExportNodeFields, KhrExportNodeSpec, KhrImplicitShape, KhrJointDriveSpec, KhrParsedAsset } from "@khr3/core";
import { Box3, MeshStandardMaterial, type Object3D, Quaternion, type Scene, Vector3 } from "three";
import { createKhrAsset, type KhrAssetOptions, type KhrAssetPartSpec } from "./assembly.js";
import { cadValue, type CadParamDescriptor, normalizeJointAxis } from "./authoring.js";
import { displaceGeometry, gearProfile, twistGeometryRad } from "./deform.js";
import { hollowBoxSolid } from "./hollowBox.js";
import { computeSurfaceOffsets, type ControlSurface, panelPayload, panelSolid } from "./panels.js";
import { profileSolid, type SolidProfile } from "./profileSolid.js";
import { buildLoftedSolid } from "./mesh.js";
import { geometryVolumeAndCom, revolveSolid } from "./revolveSolid.js";
import {
  sampleSplinePath,
  sampleTorusKnotPath,
  sectionCircle,
  sectionRect,
  sectionSuperellipse,
  sweepSolid,
} from "./sweepSolid.js";
import type {
  KhrCadDeformExpr,
  KhrCadDocument,
  KhrCadExpr,
  KhrCadJointAnchor,
  KhrCadJointSpec,
  KhrCadSolid,
  KhrCadSweepPathExpr,
  KhrCadSweepSectionExpr,
  KhrCadVec2Expr,
  KhrCadVec3Expr,
  KhrCadVisualStyle,
  SolidProfileExpr,
} from "./schema.js";
import { faceDirVector, type FaceDir, type KhrCadColliderMaterial, type KhrCadSolidPayload, type Quat, type Vec2, type Vec3 } from "./types.js";

import { cadEnvironment, measure, resolveCadMeasurements, resolveCadExtras, type CadEnv } from "./expressions.js";
import { cadUnit, same, radiansPerDegree } from "./units.js";
import type { CadParamUnit } from "./authoring.js";
import type { KhrCadMotion } from "./schema.js";
import type { KhrMotion } from "@khr3/core";
export { evalCadExpr } from "./expressions.js";

function resolveMotion(m: KhrCadMotion, env: CadEnv): KhrMotion {
  const vector = (v: KhrCadVec3Expr, name: CadParamUnit, factor?: number) =>
    v.map(x => measure(x, env, name, factor)) as Vec3;
  const { mass, centerOfMass, inertiaDiagonal, linearVelocity, angularVelocity, gravityFactor, ...rest } = m;
  return {
    ...rest,
    ...(mass !== undefined && {mass: measure(mass,env,"kg")}),
    ...(centerOfMass && {centerOfMass: vector(centerOfMass,"m")}),
    ...(inertiaDiagonal && {inertiaDiagonal: vector(inertiaDiagonal,"kg*m2",env.lengthFactor ** 2)}),
    ...(linearVelocity && {linearVelocity: vector(linearVelocity,"m/s",env.lengthFactor)}),
    ...(angularVelocity && {angularVelocity: vector(angularVelocity,"rad/s")}),
    ...(gravityFactor !== undefined && {gravityFactor: measure(gravityFactor,env,"ratio")}),
  };
}

function evalVec2(v: KhrCadVec2Expr, env: CadEnv): Vec2 {
  return [measure(v[0], env), measure(v[1], env)];
}

function evalVec3(v: KhrCadVec3Expr | undefined, env: CadEnv, fallback: Vec3 = [0, 0, 0]): Vec3 {
  return v ? [measure(v[0], env), measure(v[1], env), measure(v[2], env)] : [...fallback];
}

export interface ResolvedCadLandmark {
  id: string;
  label: string;
  unit: CadParamDescriptor["unit"];
  value: number;
  min: number;
  max: number;
  step: number;
  frame: "asset" | string;
  /** Handle position in asset space at rest. */
  worldPosition: Vec3;
  /** Handle tangent in asset space (`meters per unit`). */
  worldTangent: Vec3;
  descriptor: CadParamDescriptor;
}

export interface ResolvedCadBreakaway {
  childBodyId: string;
  parentBodyId: string;
  maxForceN?: number;
  maxTorqueNm?: number;
}

export interface CompiledCadJointInfo {
  childBodyId: string;
  parentBodyId: string;
  kind: KhrCadJointSpec["kind"];
  worldPivot: Vec3;
  worldAxis: Vec3;
  limitsRadOrM: [number, number] | null;
  breakaway?: ResolvedCadBreakaway;
}

export interface CompiledCadDocument {
  document: KhrCadDocument;
  /** Editable values in the declared parameter units. */
  values: Record<string, number>;
  /** Physical values used for compilation. */
  siValues: Record<string, number>;
  scene: Scene;
  specs: KhrExportNodeSpec[];
  landmarks: ResolvedCadLandmark[];
  joints: CompiledCadJointInfo[];
  breakaways: ResolvedCadBreakaway[];
  compile<TBody = unknown, TJoint = unknown>(): KhrParsedAsset<TBody, TJoint>;
  /** Fresh runtime graph including resolved metadata, without GLB serialization. */
  toBundle(embedDocument?: boolean): KhrAssetBundle;
  toGlb(embedDocument?: boolean): Promise<ArrayBuffer>;
}

export type CadOverrides = Readonly<Record<string, KhrCadExpr>>;

/** Evaluate a document expression with the same units and overrides as compilation. */
export function evalCadMeasurement(document: KhrCadDocument, expr: KhrCadExpr, unit: CadParamUnit, overrides: CadOverrides = {}): number {
  return measure(expr, cadEnvironment(document, resolveCadParams(document, overrides)), unit);
}

/** Validates and resolves `document.params` defaults merged with `overrides`. */
export function resolveCadParams(
  document: KhrCadDocument,
  overrides: CadOverrides = {},
): Record<string, number> {
  const out: Record<string, number> = Object.create(null);
  const seen = new Set<string>();
  for (const p of document.params ?? []) {
    if (!p.id || seen.has(p.id)) throw new RangeError(`Duplicate or empty CAD param id "${p.id}"`);
    seen.add(p.id);
    const unit = cadUnit(p.unit);
    if (p.displayUnit !== undefined && !same(unit.dim, cadUnit(p.displayUnit).dim))
      throw new RangeError(`Incompatible display unit for ${p.id}`);
  }
  const measurements = resolveCadMeasurements(Object.fromEntries((document.params ?? []).map(p => [
    p.id, { unit: p.unit, input: Object.hasOwn(overrides, p.id) ? overrides[p.id] : p.expression ?? p.default },
  ])));
  for (const p of document.params ?? []) {
    const step = p.step ?? (p.unit === "count" ? 1 : (p.max - p.min) / 100 || 0.01);
    out[p.id] = cadValue({ id: p.id, unit: p.unit, min: p.min, max: p.max, step }, measurements[p.id]);
  }
  for (const key of Object.keys(overrides)) {
    if (!seen.has(key)) throw new RangeError(`Unknown CAD parameter override "${key}"`);
  }
  return { ...out };
}

function makeStyleMaterial(style: KhrCadVisualStyle, fallback?: MeshStandardMaterial): MeshStandardMaterial | undefined {
  if (
    style.color === undefined &&
    style.roughness === undefined &&
    style.metalness === undefined &&
    style.opacity === undefined
  ) {
    return fallback;
  }
  const opacity = style.opacity ?? 1;
  return new MeshStandardMaterial({
    color: style.color ?? fallback?.color ?? 0xd4d8de,
    roughness: style.roughness ?? fallback?.roughness ?? 0.55,
    metalness: style.metalness ?? fallback?.metalness ?? 0.1,
    opacity,
    transparent: opacity < 1,
  });
}

interface PlacedPartBounds {
  bodyId: string;
  partName: string;
  /** Center of the part's oriented bounding box in asset/world space. */
  worldCenter: Vector3;
  /** Orientation of the part's local axes in asset/world space. */
  worldQuat: Quaternion;
  /** Half-extents `(hx, hy, hz)` in the part's local frame. */
  halfExtents: Vector3;
}

function oppositeFaceDir(dir: FaceDir): FaceDir {
  switch (dir) {
    case "+x":
      return "-x";
    case "-x":
      return "+x";
    case "+y":
      return "-y";
    case "-y":
      return "+y";
    case "+z":
      return "-z";
    case "-z":
      return "+z";
  }
}

function evalProfile(profile: SolidProfileExpr, env: CadEnv): SolidProfile {
  switch (profile.kind) {
    case "annulus":
    case "arch":
      return {
        kind: profile.kind,
        diameterM: measure(profile.diameterM, env),
        boreM: measure(profile.boreM, env),
        segments: Math.round(measure(profile.segments, env, "ratio")),
      };
    case "door":
      return {
        kind: "door",
        widthM: measure(profile.widthM, env),
        heightM: measure(profile.heightM, env),
        openingWidthM: measure(profile.openingWidthM, env),
        openingHeightM: measure(profile.openingHeightM, env),
      };
    case "polygon":
      return {
        kind: "polygon",
        outline: profile.outline.map((pt) => evalVec2(pt, env)),
      };
    case "perforated":
      return {
        kind: "perforated",
        outline: profile.outline.map((pt) => evalVec2(pt, env)),
        holes: profile.holes.map((h) => h.map((pt) => evalVec2(pt, env))),
      };
    case "gear": {
      const g = gearProfile({
        teeth: Math.round(measure(profile.teeth, env, "ratio")),
        moduleM: measure(profile.moduleM, env),
        boreM: profile.boreM !== undefined ? measure(profile.boreM, env) : 0,
        pressureAngleRad: profile.pressureAngleDeg !== undefined ? measure(profile.pressureAngleDeg, env, "deg") : undefined,
      });
      return g.holes.length > 0 ? { kind: "perforated", outline: g.outline, holes: g.holes } : { kind: "polygon", outline: g.outline };
    }
  }
}

function loftPayload(
  name: string,
  rings: Vec3[][],
  density: number,
  mode: "trimesh" | "convexHull" = "convexHull",
  colliderMaterial?: KhrCadColliderMaterial,
  material?: KhrCadSolidPayload["material"],
): KhrCadSolidPayload {
  if (mode !== "trimesh" && mode !== "convexHull") throw new RangeError("Invalid loft collider mode");
  const geometry = buildLoftedSolid(rings, { snapToLattice: false });
  const { volume, centerOfMass } = geometryVolumeAndCom(geometry);
  if (!(volume > 0 && Number.isFinite(volume))) {
    geometry.dispose();
    throw new RangeError("Loft requires a finite, nonzero enclosed volume");
  }
  const position = geometry.getAttribute("position");
  if (!geometry.index) geometry.setIndex(Array.from({ length: position.count }, (_, i) => i));
  const vertices = new Float32Array(position.array);
  const shape = mode === "trimesh"
    ? { type: mode, vertices, indices: new Uint32Array(geometry.index!.array), meshNodeName: name + "_Trimesh" }
    : { type: mode, vertices, meshNodeName: name + "_Hull" };
  return {
    name, geometry, material, volume, centerOfMass, mass: volume * density,
    colliders: [{ ...colliderMaterial, density, shape, localPosition: [0, 0, 0], localQuaternion: [0, 0, 0, 1] }],
  };
}

/**
 * Finishes a payload built around its own origin: twists it in place, then reflects and poses it into the
 * body frame, then displaces its surface. A deformed solid collides as its final triangle mesh.
 */
function placeSolid(
  payload: KhrCadSolidPayload,
  at: Vec3,
  quat: Quat,
  sign: MirrorSign,
  env: CadEnv,
  deform?: KhrCadDeformExpr,
  density = 0,
  colliderMaterial?: KhrCadColliderMaterial,
): KhrCadSolidPayload {
  const { geometry } = payload;
  if (deform?.twistDeg !== undefined) {
    twistGeometryRad(geometry, measure(deform.twistDeg, env, "deg"), deform.twistAxis ?? "z");
  }

  const rot = new Quaternion(...quat).normalize();
  const offset = new Vector3(...at);
  const placePoint = (p: Vec3): Vec3 => {
    const v = new Vector3(...mirrorVec3(p, sign)).applyQuaternion(rot).add(offset);
    return [v.x, v.y, v.z];
  };
  const placeVertices = (src: ArrayLike<number>): Float32Array => {
    const out = new Float32Array(src.length);
    for (let i = 0; i < src.length; i += 3) out.set(placePoint([src[i]!, src[i + 1]!, src[i + 2]!]), i);
    return out;
  };
  const reflected = sign[0] * sign[1] * sign[2] < 0;
  const placeIndices = (src: Uint32Array): Uint32Array => {
    const out = new Uint32Array(src);
    if (reflected) for (let i = 0; i + 2 < out.length; i += 3) [out[i + 1], out[i + 2]] = [out[i + 2]!, out[i + 1]!];
    return out;
  };

  if (deform?.displace) {
    const d = deform.displace;
    displaceGeometry(geometry, {
      amount: measure(d.amount, env),
      frequency: d.frequency !== undefined ? measure(d.frequency, env, "1/m", 1 / env.lengthFactor) : undefined,
      octaves: d.octaves !== undefined ? Math.round(measure(d.octaves, env, "ratio")) : undefined,
      seed: d.seed !== undefined ? Math.round(measure(d.seed, env, "ratio")) : undefined,
    });
  }

  const position = geometry.getAttribute("position");
  position.array.set(placeVertices(position.array));
  position.needsUpdate = true;
  if (geometry.index) {
    geometry.index.array.set(placeIndices(new Uint32Array(geometry.index.array)));
    geometry.index.needsUpdate = true;
  }
  if (geometry.getAttribute("normal")) geometry.computeVertexNormals();
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();

  if (deform?.twistDeg !== undefined || deform?.displace) {
    const { volume, centerOfMass } = geometryVolumeAndCom(geometry);
    const preferTrimesh = Boolean(geometry.index) && payload.colliders.some((c) => c.shape.type === "trimesh");
    const deformedCollider = preferTrimesh
      ? {
          shape: {
            type: "trimesh" as const,
            vertices: new Float32Array(position.array),
            indices: new Uint32Array(geometry.index!.array),
            meshNodeName: `${payload.name ?? "Deformed"}_Trimesh`,
          },
          localPosition: [0, 0, 0] as Vec3,
          localQuaternion: [0, 0, 0, 1] as Quat,
          density,
          ...colliderMaterial,
        }
      : {
          shape: {
            type: "convexHull" as const,
            vertices: new Float32Array(position.array),
            meshNodeName: `${payload.name ?? "Deformed"}_Hull`,
          },
          localPosition: [0, 0, 0] as Vec3,
          localQuaternion: [0, 0, 0, 1] as Quat,
          density,
          ...colliderMaterial,
        };
    return { ...payload, colliders: [deformedCollider], volume, centerOfMass, mass: volume * density };
  }

  const colliders = payload.colliders.map((col) => {
    const { shape } = col;
    // Solid builders bake mesh colliders into the solid's own frame; analytic boxes and cylinders carry a pose.
    if (shape.type === "convexHull") return { ...col, shape: { ...shape, vertices: placeVertices(shape.vertices) } };
    if ("indices" in shape) {
      return { ...col, shape: { ...shape, vertices: placeVertices(shape.vertices), indices: placeIndices(shape.indices) } };
    }
    const q = rot.clone().multiply(new Quaternion(...mirrorQuat(col.localQuaternion ?? [0, 0, 0, 1], sign))).normalize();
    return {
      ...col,
      localPosition: placePoint(col.localPosition ?? [0, 0, 0]),
      localQuaternion: [q.x, q.y, q.z, q.w] as Quat,
    };
  });
  return { ...payload, colliders, centerOfMass: placePoint(payload.centerOfMass) };
}

function evalSweepSection(section: KhrCadSweepSectionExpr, env: CadEnv): Vec2[] {
  switch (section.kind) {
    case "circle":
      return sectionCircle(
        measure(section.radius, env),
        section.segments !== undefined ? Math.round(measure(section.segments, env, "ratio")) : 16,
      );
    case "rect":
      return sectionRect(
        measure(section.width, env),
        measure(section.height, env),
        section.cornerRadius !== undefined ? measure(section.cornerRadius, env) : 0,
        section.cornerSegments !== undefined ? Math.round(measure(section.cornerSegments, env, "ratio")) : 3,
      );
    case "superellipse":
      return sectionSuperellipse(
        measure(section.width, env),
        measure(section.height, env),
        section.exponent !== undefined ? measure(section.exponent, env, "ratio") : 2.4,
        section.segments !== undefined ? Math.round(measure(section.segments, env, "ratio")) : 24,
      );
    case "polygon":
      return section.points.map((pt) => evalVec2(pt, env));
  }
}

function evalSweepPath(
  path: KhrCadSweepPathExpr,
  env: CadEnv,
): { points: Vec3[]; closed: boolean } {
  switch (path.kind) {
    case "points":
      return { points: path.points.map((pt) => evalVec3(pt, env)), closed: path.closed ?? false };
    case "spline": {
      const closed = path.closed ?? false;
      const segments = path.segments !== undefined ? Math.round(measure(path.segments, env, "ratio")) : 48;
      return { points: sampleSplinePath(path.controlPoints.map((pt) => evalVec3(pt, env)), segments, closed), closed };
    }
    case "circle": {
      const r = measure(path.radius, env);
      const segments = path.segments !== undefined ? Math.round(measure(path.segments, env, "ratio")) : 48;
      const axis = path.axis ?? "y";
      if (!Number.isFinite(r) || r <= 0) throw new RangeError("sweep circle path requires positive radius");
      if (!Number.isInteger(segments) || segments < 3 || segments > 512) {
        throw new RangeError("sweep circle path segments must be an integer in [3, 512]");
      }
      const pts: Vec3[] = [];
      for (let i = 0; i < segments; i++) {
        const a = (2 * Math.PI * i) / segments;
        const c = r * Math.cos(a);
        const s = r * Math.sin(a);
        pts.push(axis === "x" ? [0, c, s] : axis === "z" ? [c, s, 0] : [c, 0, -s]);
      }
      return { points: pts, closed: true };
    }
    case "torusKnot":
      return {
        points: sampleTorusKnotPath({
          p: path.p !== undefined ? Math.round(measure(path.p, env, "ratio")) : 2,
          q: path.q !== undefined ? Math.round(measure(path.q, env, "ratio")) : 3,
          majorRadius: measure(path.majorRadius, env),
          minorRadius: measure(path.minorRadius, env),
          segments: path.segments !== undefined ? Math.round(measure(path.segments, env, "ratio")) : 96,
        }),
        closed: true,
      };
  }
}

type MirrorSign = readonly [1 | -1, 1 | -1, 1 | -1];

function mirrorVec3(pos: Vec3, sign: MirrorSign): Vec3 {
  return [pos[0] * sign[0], pos[1] * sign[1], pos[2] * sign[2]];
}

function mirrorQuat(quat: Quat, sign: MirrorSign): Quat {
  return [
    quat[0] * sign[1] * sign[2],
    quat[1] * sign[0] * sign[2],
    quat[2] * sign[0] * sign[1],
    quat[3],
  ];
}

function flipMirrorSign(sign: MirrorSign, axis: "x" | "y" | "z"): MirrorSign {
  switch (axis) {
    case "x":
      return [sign[0] === 1 ? -1 : 1, sign[1], sign[2]];
    case "y":
      return [sign[0], sign[1] === 1 ? -1 : 1, sign[2]];
    case "z":
      return [sign[0], sign[1], sign[2] === 1 ? -1 : 1];
  }
}

function axisUnitVec(axis: "x" | "y" | "z"): Vector3 {
  return axis === "x" ? new Vector3(1, 0, 0) : axis === "z" ? new Vector3(0, 0, 1) : new Vector3(0, 1, 0);
}

function radialOffset(axis: "x" | "y" | "z", r: number, theta: number): Vector3 {
  const c = r * Math.cos(theta);
  const s = r * Math.sin(theta);
  return axis === "x" ? new Vector3(0, c, s) : axis === "z" ? new Vector3(c, s, 0) : new Vector3(c, 0, -s);
}

function transformSolidPose(
  pos: Vec3,
  quat: Quat,
  xfPos: Vector3,
  xfQuat: Quaternion,
  mirrorSign: MirrorSign = [1, 1, 1],
): { at: Vec3; quat: Quat } {
  const mPos = mirrorVec3(pos, mirrorSign);
  const mQuat = mirrorQuat(quat, mirrorSign);
  const p = new Vector3(...mPos).applyQuaternion(xfQuat).add(xfPos);
  const q = xfQuat.clone().multiply(new Quaternion(...mQuat).normalize()).normalize();
  return { at: [p.x, p.y, p.z], quat: [q.x, q.y, q.z, q.w] };
}

function resolveJointAnchor(
  childBodyId: string,
  joint: KhrCadJointSpec,
  env: CadEnv,
  partRegistry: ReadonlyMap<string, PlacedPartBounds>,
  bodyBoundsRegistry: ReadonlyMap<string, PlacedPartBounds>,
): { worldPivot: Vector3; worldAxis: Vector3 } {
  const anchor: KhrCadJointAnchor | undefined = joint.anchor;
  if (!anchor) {
    const fallback = bodyBoundsRegistry.get(childBodyId);
    return {
      worldPivot: fallback ? fallback.worldCenter.clone() : new Vector3(0, 0, 0),
      worldAxis: new Vector3(1, 0, 0),
    };
  }
  if ("worldPivot" in anchor) {
    const p = evalVec3(anchor.worldPivot, env);
    const { unit } = normalizeJointAxis(anchor.worldAxis, `joint on ${childBodyId}`);
    return { worldPivot: new Vector3(...p), worldAxis: new Vector3(...unit) };
  }

  const ref = anchor.on;
  const targetBounds = ref.part
    ? partRegistry.get(`${ref.body}::${ref.part}`)
    : bodyBoundsRegistry.get(ref.body);
  if (!targetBounds) {
    throw new RangeError(
      `Joint on "${childBodyId}" references unknown anchor target "${ref.body}${ref.part ? `/${ref.part}` : ""}"`,
    );
  }
  const [f1, f2] = ref.edge;
  const n1Local = new Vector3(...faceDirVector(f1));
  const n2Local = new Vector3(...faceDirVector(f2));
  if (Math.abs(n1Local.dot(n2Local)) > 1e-6) {
    throw new RangeError(`Joint seam edge ["${f1}", "${f2}"] on "${childBodyId}" must name two orthogonal faces`);
  }

  const h1 = Math.abs(n1Local.dot(targetBounds.halfExtents));
  const h2 = Math.abs(n2Local.dot(targetBounds.halfExtents));
  const offsetLocal = n1Local.clone().multiplyScalar(h1).addScaledVector(n2Local, h2);
  const worldPivot = targetBounds.worldCenter
    .clone()
    .add(offsetLocal.applyQuaternion(targetBounds.worldQuat));

  const eLocal = new Vector3().crossVectors(n1Local, n2Local).normalize();
  const worldAxis = eLocal.applyQuaternion(targetBounds.worldQuat).normalize();

  if (joint.kind === "revolute") {
    const childBounds =
      (ref.body === childBodyId ? targetBounds : bodyBoundsRegistry.get(childBodyId)) ?? targetBounds;
    const lever = childBounds.worldCenter.clone().sub(worldPivot);
    const towardsDir = anchor.towards ?? oppositeFaceDir(f2);
    const towardsWorld = new Vector3(...faceDirVector(towardsDir)).applyQuaternion(targetBounds.worldQuat);
    const initialVel = new Vector3().crossVectors(worldAxis, lever);
    const triple = initialVel.dot(towardsWorld);
    if (Math.abs(triple) <= 1e-9 && anchor.towards !== undefined) {
      throw new RangeError(
        `Joint "towards: ${anchor.towards}" on "${childBodyId}" has zero projection onto seam rotation tangent`,
      );
    }
    if (triple < 0) {
      worldAxis.negate();
    }
  } else if (joint.kind === "prismatic" && anchor.towards) {
    const towardsWorld = new Vector3(...faceDirVector(anchor.towards)).applyQuaternion(targetBounds.worldQuat);
    if (worldAxis.dot(towardsWorld) < 0) worldAxis.negate();
  }

  return { worldPivot, worldAxis };
}

/**
 * Deterministically compiles a JSON-serializable `KhrCadDocument` + optional parameter overrides
 * into Three.js geometry, `KHR_physics_rigid_bodies` + `KHR_implicit_shapes` specs, 3D landmark
 * handles, and breakaway joint metadata.
 */
export function compileCadDocument(
  document: KhrCadDocument,
  overrides: CadOverrides = {},
  assetOptions: KhrAssetOptions = {},
): CompiledCadDocument {
  if (!document || typeof document.name !== "string" || !document.name.trim()) {
    throw new RangeError("KhrCadDocument requires a non-empty name");
  }
  const values = resolveCadParams(document, overrides);
  const env = cadEnvironment(document, values);
  const builder = createKhrAsset(document.name, assetOptions);

  // Precompute shared mitered control surfaces
  const surfaces = new Map<string, ControlSurface>();
  for (const [surfId, spec] of Object.entries(document.surfaces ?? {})) {
    const positions = spec.positions.map((pt) => evalVec3(pt, env));
    const triangles = spec.triangles.map(([a, b, c]): [number, number, number] => [a, b, c]);
    const offsets = computeSurfaceOffsets(positions, triangles, spec.minCos ?? 0.25);
    surfaces.set(surfId, {
      positions,
      offsets,
      triangles,
      faceTags: [...spec.faceTags],
    });
  }

  const bodyNodes = new Map<string, Object3D>();
  const bodyTransforms = new Map<string, { pos: Vector3; quat: Quaternion }>();
  const partRegistry = new Map<string, PlacedPartBounds>();
  const bodyBoundsRegistry = new Map<string, PlacedPartBounds>();

  // Pass 1: evaluate solids and local/world part bounds for all bodies so joints can reference any body/part
  interface StagedBody {
    spec: (typeof document.bodies)[number];
    bodyPos: Vec3;
    bodyQuat: Quat;
    bodyDensity: number | undefined;
    bodyMat: MeshStandardMaterial | undefined;
    parts: KhrAssetPartSpec[];
    solids: KhrCadSolidPayload[];
  }
  const stagedBodies: StagedBody[] = [];

  for (const b of document.bodies) {
    if (!b.id || bodyTransforms.has(b.id)) {
      throw new RangeError(`Duplicate or empty CAD body id "${b.id}"`);
    }
    const bodyPos = evalVec3(b.at, env, [0, 0, 0]);
    const bodyQuat: Quat = b.quat ? ([...b.quat] as Quat) : [0, 0, 0, 1];
    const bodyPosVec = new Vector3(...bodyPos);
    const bodyQuatObj = new Quaternion(...bodyQuat).normalize();
    bodyTransforms.set(b.id, { pos: bodyPosVec, quat: bodyQuatObj });

    const bodyDensity = b.density !== undefined ? measure(b.density, env, "kg/m3") : undefined;
    const bodyMat = makeStyleMaterial(b);

    const parts: KhrAssetPartSpec[] = [];
    const solids: KhrCadSolidPayload[] = [];
    const bodyUnionBox = new Box3();

    const recordPart = (partName: string | undefined, localCenter: Vector3, localQuat: Quaternion, halfExt: Vector3) => {
      const worldCenter = localCenter.clone().applyQuaternion(bodyQuatObj).add(bodyPosVec);
      const worldQuat = bodyQuatObj.clone().multiply(localQuat).normalize();
      const entry: PlacedPartBounds = {
        bodyId: b.id,
        partName: partName ?? b.id,
        worldCenter,
        worldQuat,
        halfExtents: halfExt.clone(),
      };
      if (partName) partRegistry.set(`${b.id}::${partName}`, entry);
      for (const sx of [-1, 1]) {
        for (const sy of [-1, 1]) {
          for (const sz of [-1, 1]) {
            const corner = new Vector3(sx * halfExt.x, sy * halfExt.y, sz * halfExt.z)
              .applyQuaternion(worldQuat)
              .add(worldCenter);
            bodyUnionBox.expandByPoint(corner);
          }
        }
      }
    };

    const compileSolid = (
      s: KhrCadSolid,
      idx: number,
      xfPos: Vector3,
      xfQuat: Quaternion,
      nameSuffix = "",
      mirrorSign: MirrorSign = [1, 1, 1],
    ): void => {
      if (s.kind === "repeat") {
        const count = Math.round(measure(s.count, env, "ratio"));
        if (!Number.isInteger(count) || count < 0) {
          throw new RangeError(`Body "${b.id}" repeat count must be a non-negative integer (got ${count})`);
        }
        if (count === 0) return;
        const axis = s.axis ?? "y";
        const baseAt = new Vector3(...evalVec3(s.at, env, [0, 0, 0]));
        if (s.mode === "linear") {
          const start = evalVec3(s.start, env, [0, 0, 0]);
          const step = evalVec3(s.step, env, [0, 0, 0]);
          const rotStep = (s.rotateStepDeg ?? [0, 0, 0]).map(x => measure(x, env, "deg"));
          for (let i = 0; i < count; i++) {
            const rawLocalPos: Vec3 = [
              start[0] + step[0] * i + baseAt.x,
              start[1] + step[1] * i + baseAt.y,
              start[2] + step[2] * i + baseAt.z,
            ];
            const rawLocalQuatObj = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), rotStep[0] * i)
              .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), rotStep[1] * i))
              .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), rotStep[2] * i));
            const rawLocalQuat: Quat = [rawLocalQuatObj.x, rawLocalQuatObj.y, rawLocalQuatObj.z, rawLocalQuatObj.w];
            const localPos = new Vector3(...mirrorVec3(rawLocalPos, mirrorSign));
            const localQuat = new Quaternion(...mirrorQuat(rawLocalQuat, mirrorSign)).normalize();
            const nextPos = localPos.applyQuaternion(xfQuat).add(xfPos);
            const nextQuat = xfQuat.clone().multiply(localQuat).normalize();
            compileSolid(s.solid, idx, nextPos, nextQuat, `${nameSuffix}_${i}`, mirrorSign);
          }
        } else if (s.mode === "radial") {
          const r = measure(s.radius ?? 0, env);
          const startRad = (s.startAngleDeg !== undefined ? measure(s.startAngleDeg, env, "deg") : 0);
          const sweepRad = s.sweepAngleDeg !== undefined ? measure(s.sweepAngleDeg, env, "deg") : 2 * Math.PI;
          const full = Math.abs(sweepRad - 2 * Math.PI) <= 1e-7;
          const denom = full ? count : Math.max(1, count - 1);
          const align = s.alignToAngle ?? true;
          const axisVec = axisUnitVec(axis);
          for (let i = 0; i < count; i++) {
            const theta = startRad + (sweepRad * i) / denom;
            const rawLocalPosVec = radialOffset(axis, r, theta).add(baseAt);
            const rawLocalQuatObj = align ? new Quaternion().setFromAxisAngle(axisVec, theta) : new Quaternion(0, 0, 0, 1);
            const localPos = new Vector3(...mirrorVec3([rawLocalPosVec.x, rawLocalPosVec.y, rawLocalPosVec.z], mirrorSign));
            const localQuat = new Quaternion(...mirrorQuat([rawLocalQuatObj.x, rawLocalQuatObj.y, rawLocalQuatObj.z, rawLocalQuatObj.w], mirrorSign)).normalize();
            const nextPos = localPos.applyQuaternion(xfQuat).add(xfPos);
            const nextQuat = xfQuat.clone().multiply(localQuat).normalize();
            compileSolid(s.solid, idx, nextPos, nextQuat, `${nameSuffix}_${i}`, mirrorSign);
          }
        } else {
          // phyllotaxis (golden-angle spiral packing)
          const outerR = measure(s.radius ?? 0, env);
          const angleRad = (s.angleDeg !== undefined ? measure(s.angleDeg, env, "deg") : 137.508 * radiansPerDegree);
          for (let i = 0; i < count; i++) {
            const r = outerR * Math.sqrt((i + 0.5) / count);
            const theta = i * angleRad;
            const rawLocalPosVec = radialOffset(axis, r, theta).add(baseAt);
            const localPos = new Vector3(...mirrorVec3([rawLocalPosVec.x, rawLocalPosVec.y, rawLocalPosVec.z], mirrorSign));
            const nextPos = localPos.applyQuaternion(xfQuat).add(xfPos);
            compileSolid(s.solid, idx, nextPos, xfQuat.clone(), `${nameSuffix}_${i}`, mirrorSign);
          }
        }
        return;
      }

      if (s.kind === "mirror") {
        if (s.keepOriginal ?? true) {
          compileSolid(s.solid, idx, xfPos, xfQuat, nameSuffix, mirrorSign);
        }
        compileSolid(
          s.solid,
          idx,
          xfPos.clone(),
          xfQuat.clone(),
          `${nameSuffix}_M${s.axis}`,
          flipMirrorSign(mirrorSign, s.axis),
        );
        return;
      }

      const partName = s.name ? `${s.name}${nameSuffix}` : undefined;
      const partMat = makeStyleMaterial(s, bodyMat);
      if (s.kind === "box" || s.kind === "sphere" || s.kind === "cylinder" || s.kind === "capsule") {
        const rawAt = evalVec3(s.at, env, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        let shape: KhrImplicitShape;
        let halfExt: Vector3;
        if (s.kind === "box") {
          const size = evalVec3(s.size, env);
          shape = { type: "box", size };
          halfExt = new Vector3(size[0] * 0.5, size[1] * 0.5, size[2] * 0.5);
        } else if (s.kind === "sphere") {
          const r = measure(s.radius, env);
          shape = { type: "sphere", radius: r };
          halfExt = new Vector3(r, r, r);
        } else if (s.kind === "cylinder") {
          const h = measure(s.height, env);
          const rb = measure(s.radiusBottom, env);
          const rt = s.radiusTop !== undefined ? measure(s.radiusTop, env) : rb;
          shape = mirrorSign[1] < 0
            ? { type: "cylinder", height: h, radiusBottom: rt, radiusTop: rb }
            : { type: "cylinder", height: h, radiusBottom: rb, radiusTop: rt };
          const rm = Math.max(rb, rt);
          halfExt = new Vector3(rm, h * 0.5, rm);
        } else {
          const h = measure(s.height, env);
          const rb = measure(s.radiusBottom, env);
          const rt = s.radiusTop !== undefined ? measure(s.radiusTop, env) : rb;
          shape = mirrorSign[1] < 0
            ? { type: "capsule", height: h, radiusBottom: rt, radiusTop: rb }
            : { type: "capsule", height: h, radiusBottom: rb, radiusTop: rt };
          const rm = Math.max(rb, rt);
          halfExt = new Vector3(rm, h * 0.5 + rm, rm);
        }
        if ((shape.type === "box" || shape.type === "cylinder") && "borderRadius" in s && s.borderRadius !== undefined) {
          shape.borderRadius = measure(s.borderRadius, env);
        }
        const radialSegments =
          s.kind !== "box" && s.segments !== undefined && Number.isFinite(s.segments)
            ? Math.max(3, Math.round(s.segments))
            : undefined;
        const capSegments =
          s.kind === "sphere" || s.kind === "capsule"
            ? s.capSegments !== undefined && Number.isFinite(s.capSegments)
              ? Math.max(2, Math.round(s.capSegments))
              : radialSegments !== undefined
                ? Math.max(2, Math.round(radialSegments * 0.5))
                : undefined
            : undefined;
        parts.push({
          ...(partName ? { name: partName } : {}),
          shape,
          position: at,
          quaternion: quat,
          ...(radialSegments !== undefined ? { radialSegments } : {}),
          ...(capSegments !== undefined ? { capSegments } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.collider !== undefined ? { collider: s.collider } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        recordPart(partName, new Vector3(...at), new Quaternion(...quat).normalize(), halfExt);
      } else if (s.kind === "hollowBox") {
        const size = evalVec3(s.size, env);
        const thickness = measure(s.thickness, env);
        const rawAt = evalVec3(s.at, env, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? measure(s.density, env, "kg/m3") : bodyDensity;
        const rawPayload = hollowBoxSolid({
          name: partName ?? `${b.id}_Hollow_${idx}${nameSuffix}`,
          size,
          thickness,
          open: s.open,
          ...(density !== undefined ? { densityKgM3: density } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, env);
        solids.push(payload);
        recordPart(
          partName,
          new Vector3(...at),
          new Quaternion(...quat).normalize(),
          new Vector3(size[0] * 0.5, size[1] * 0.5, size[2] * 0.5),
        );
      } else if (s.kind === "profile") {
        const depthM = measure(s.depth, env);
        const rawAt = evalVec3(s.at, env, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? measure(s.density, env, "kg/m3") : (bodyDensity ?? 1000);
        const rawPayload = profileSolid({
          name: partName ?? `${b.id}_Profile_${idx}${nameSuffix}`,
          depthM,
          densityKgM3: density,
          profile: evalProfile(s.profile, env),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, env, s.deform, density, s.colliderMaterial);
        solids.push(payload);
        const posAttr = payload.geometry.getAttribute("position");
        const localQuat = new Quaternion(...quat).normalize();
        const invLocalQuat = localQuat.clone().invert();
        const atVec = new Vector3(...at);
        const localBox = new Box3();
        const tmp = new Vector3();
        for (let vi = 0; vi < posAttr.count; vi++) {
          tmp.fromBufferAttribute(posAttr, vi).sub(atVec).applyQuaternion(invLocalQuat);
          localBox.expandByPoint(tmp);
        }
        const localCenter = localBox.getCenter(new Vector3()).applyQuaternion(localQuat).add(atVec);
        const hs = localBox.getSize(new Vector3()).multiplyScalar(0.5);
        recordPart(partName, localCenter, localQuat, hs);
      } else if (s.kind === "loft" || s.kind === "revolve") {
        const rawAt = evalVec3(s.at, env, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? measure(s.density, env, "kg/m3") : (bodyDensity ?? 1000);
        const rawPayload = s.kind === "loft" ? loftPayload(
          partName ?? `${b.id}_Loft_${idx}${nameSuffix}`,
          s.rings.map(ring => ring.map(point => evalVec3(point, env, [0, 0, 0]))),
          density, s.colliderMode, s.colliderMaterial, partMat,
        ) : revolveSolid({
          name: partName ?? `${b.id}_Revolve_${idx}${nameSuffix}`,
          profile: s.profile.map((pt) => evalVec2(pt, env)),
          segments: s.segments !== undefined ? Math.round(measure(s.segments, env, "ratio")) : undefined,
          angleRad: s.angleDeg !== undefined ? measure(s.angleDeg, env, "deg") : undefined,
          densityKgM3: density,
          ...(s.colliderMode ? { colliderMode: s.colliderMode } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, env, s.deform, density, s.colliderMaterial);
        solids.push(payload);
        const bb = payload.geometry.boundingBox!;
        recordPart(partName, bb.getCenter(new Vector3()), new Quaternion(0, 0, 0, 1), bb.getSize(new Vector3()).multiplyScalar(0.5));
      } else if (s.kind === "sweep") {
        const rawAt = evalVec3(s.at, env, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? measure(s.density, env, "kg/m3") : (bodyDensity ?? 1000);
        const pathData = evalSweepPath(s.path, env);
        const rawPayload = sweepSolid({
          name: partName ?? `${b.id}_Sweep_${idx}${nameSuffix}`,
          section: evalSweepSection(s.section, env),
          path: pathData.points,
          closed: s.closed ?? pathData.closed,
          frame: s.frame,
          twistRad: s.twistDeg !== undefined ? measure(s.twistDeg, env, "deg") : undefined,
          densityKgM3: density,
          ...(s.colliderMode ? { colliderMode: s.colliderMode } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, env, s.deform, density, s.colliderMaterial);
        solids.push(payload);
        const bb = payload.geometry.boundingBox!;
        recordPart(partName, bb.getCenter(new Vector3()), new Quaternion(0, 0, 0, 1), bb.getSize(new Vector3()).multiplyScalar(0.5));
      } else if (s.kind === "panel") {
        const surf = surfaces.get(s.surface);
        if (!surf) throw new RangeError(`Body "${b.id}" panel references unknown surface "${s.surface}"`);
        const thicknessM = measure(s.thickness, env);
        const density = s.density !== undefined ? measure(s.density, env, "kg/m3") : (bodyDensity ?? 1000);
        const pSolid = panelSolid(surf, s.tag, thicknessM);
        const { at, quat } = transformSolidPose([0, 0, 0], [0, 0, 0, 1], xfPos, xfQuat, mirrorSign);
        const rawPayload = panelPayload(pSolid, {
          name: partName ?? `${b.id}_${s.tag}${nameSuffix}`,
          pivot: bodyPos,
          densityKgM3: density,
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, env);
        solids.push(payload);
        const bb = payload.geometry.boundingBox!;
        const c = bb.getCenter(new Vector3());
        const hs = bb.getSize(new Vector3()).multiplyScalar(0.5);
        recordPart(partName, c, new Quaternion(0, 0, 0, 1), hs);
      }
    };

    b.solids.forEach((s: KhrCadSolid, idx: number) => {
      compileSolid(s, idx, new Vector3(0, 0, 0), new Quaternion(0, 0, 0, 1));
    });

    if (!bodyUnionBox.isEmpty()) {
      bodyBoundsRegistry.set(b.id, {
        bodyId: b.id,
        partName: b.id,
        worldCenter: bodyUnionBox.getCenter(new Vector3()),
        worldQuat: new Quaternion(0, 0, 0, 1),
        halfExtents: bodyUnionBox.getSize(new Vector3()).multiplyScalar(0.5),
      });
    } else {
      bodyBoundsRegistry.set(b.id, {
        bodyId: b.id,
        partName: b.id,
        worldCenter: bodyPosVec.clone(),
        worldQuat: bodyQuatObj.clone(),
        halfExtents: new Vector3(0, 0, 0),
      });
    }

    stagedBodies.push({
      spec: b,
      bodyPos,
      bodyQuat,
      bodyDensity,
      bodyMat,
      parts,
      solids,
    });
  }

  // Pass 2: mount bodies, resolve seam/world joints, drives, two-stage latches, breakaways, sockets, and triggers
  const compiledJoints: CompiledCadJointInfo[] = [];
  const breakaways: ResolvedCadBreakaway[] = [];

  for (const staged of stagedBodies) {
    const b = staged.spec;
    let khrJoint: KhrExportNodeFields["joint"] | undefined;
    let bodyExtras: Record<string, unknown> | undefined = b.extras ? resolveCadExtras(b.extras, env) : undefined;

    if (b.joint) {
      const j = b.joint;
      if (!bodyTransforms.has(j.parent)) {
        throw new RangeError(`Body "${b.id}" joint references unknown parent body "${j.parent}"`);
      }
      const { worldPivot, worldAxis } = resolveJointAnchor(
        b.id,
        j,
        env,
        partRegistry,
        bodyBoundsRegistry,
      );
      const childTf = bodyTransforms.get(b.id)!;
      const invChildQuat = childTf.quat.clone().invert();
      const localPivot = worldPivot.clone().sub(childTf.pos).applyQuaternion(invChildQuat);
      const localAxis = worldAxis.clone().applyQuaternion(invChildQuat).normalize();
      const { primary, unit: localAxisTuple } = normalizeJointAxis(
        [localAxis.x, localAxis.y, localAxis.z],
        `joint on ${b.id}`,
      );

      const linear = j.kind === "prismatic";
      if ((j.rangeDeg !== undefined && (j.kind !== "revolute" || j.range !== undefined)) ||
          (j.drive?.positionTargetDeg !== undefined && (j.kind !== "revolute" || j.drive.positionTarget !== undefined)) ||
          (j.latchForceN !== undefined && !linear) || (j.latchTorqueNm !== undefined && j.kind !== "revolute")) {
        throw new RangeError(`Incompatible or conflicting joint measurements on "${b.id}"`);
      }
      const positionUnit = linear ? "m" : "rad";
      const stiffnessUnit = linear ? "N/m" : "Nm/rad";
      const dampingUnit = linear ? "Ns/m" : "Nms/rad";
      let limits: [number, number] | null | undefined;
      if (j.rangeDeg !== undefined) {
        limits =
          j.rangeDeg === null
            ? null
            : [measure(j.rangeDeg[0], env, "deg"), measure(j.rangeDeg[1], env, "deg")];
      } else if (j.range !== undefined) {
        limits = j.range === null ? null : [measure(j.range[0], env, positionUnit), measure(j.range[1], env, positionUnit)];
      }
      if (limits && limits[0] > limits[1]) {
        throw new RangeError(`Joint on "${b.id}" has min > max ([${limits[0]}, ${limits[1]}])`);
      }

      const drives: KhrJointDriveSpec[] = [];
      const expDriveType: "linear" | "angular" = j.kind === "prismatic" ? "linear" : "angular";
      const dampingVal = j.damping !== undefined ? measure(j.damping, env, dampingUnit) : undefined;

      if (j.drive) {
        const d = j.drive;
        const posTarget =
          d.positionTargetDeg !== undefined
            ? measure(d.positionTargetDeg, env, "deg")
            : d.positionTarget !== undefined
              ? measure(d.positionTarget, env, positionUnit)
              : undefined;
        const velTarget = d.velocityTarget !== undefined ? measure(d.velocityTarget, env, linear ? "m/s" : "rad/s", linear ? env.lengthFactor : 1) : undefined;
        drives.push({
          type: expDriveType,
          axis: primary,
          mode: d.mode ?? "acceleration",
          ...(posTarget !== undefined ? { positionTarget: posTarget } : velTarget === undefined ? { positionTarget: 0 } : {}),
          ...(velTarget !== undefined ? { velocityTarget: velTarget } : {}),
          ...(d.stiffness !== undefined ? { stiffness: measure(d.stiffness, env, stiffnessUnit) } : {}),
          ...(d.damping !== undefined
            ? { damping: measure(d.damping, env, dampingUnit) }
            : dampingVal !== undefined
              ? { damping: dampingVal }
              : {}),
          ...(d.maxForce !== undefined ? { maxForce: measure(d.maxForce, env, linear ? "N" : "Nm") } : {}),
        });
      } else if (
        (j.kind === "revolute" && j.latchTorqueNm !== undefined) ||
        (j.kind === "prismatic" && j.latchForceN !== undefined)
      ) {
        const maxHold =
          j.kind === "revolute"
            ? measure(j.latchTorqueNm!, env, "Nm")
            : measure(j.latchForceN!, env, "N");
        if (!(maxHold >= 0)) throw new RangeError(`Negative latch threshold on "${b.id}"`);
        const closedTarget = limits ? Math.max(limits[0], Math.min(limits[1], 0)) : 0;
        const stiffness =
          j.latchStiffness !== undefined ? measure(j.latchStiffness, env, stiffnessUnit) : Math.max(40, maxHold * 200);
        drives.push({
          type: expDriveType,
          axis: primary,
          mode: "force",
          positionTarget: closedTarget,
          velocityTarget: 0,
          stiffness,
          damping: dampingVal ?? Math.max(0.2, maxHold * 0.25),
          maxForce: maxHold,
        });
      } else if (dampingVal !== undefined && dampingVal > 0 && (j.kind === "revolute" || j.kind === "prismatic")) {
        drives.push({
          type: expDriveType,
          axis: primary,
          mode: "force",
          velocityTarget: 0,
          stiffness: 0,
          damping: dampingVal,
        });
      }

      let resolvedBreakaway: ResolvedCadBreakaway | undefined;
      if (j.breakaway) {
        const maxForceN = j.breakaway.maxForceN !== undefined ? measure(j.breakaway.maxForceN, env, "N") : undefined;
        const maxTorqueNm =
          j.breakaway.maxTorqueNm !== undefined ? measure(j.breakaway.maxTorqueNm, env, "Nm") : undefined;
        if (
          (maxForceN !== undefined && !(maxForceN > 0)) ||
          (maxTorqueNm !== undefined && !(maxTorqueNm > 0))
        ) {
          throw new RangeError(`Joint breakaway thresholds on "${b.id}" must be positive`);
        }
        resolvedBreakaway = {
          childBodyId: b.id,
          parentBodyId: j.parent,
          ...(maxForceN !== undefined ? { maxForceN } : {}),
          ...(maxTorqueNm !== undefined ? { maxTorqueNm } : {}),
        };
        breakaways.push(resolvedBreakaway);
        bodyExtras = {
          ...bodyExtras,
          breakaway: {
            ...(maxForceN !== undefined ? { maxForceN } : {}),
            ...(maxTorqueNm !== undefined ? { maxTorqueNm } : {}),
          },
        };
      }

      khrJoint = {
        connectedNodeName: j.parent,
        kind: j.kind,
        frame: { translation: [localPivot.x, localPivot.y, localPivot.z], rotation: [0, 0, 0, 1] },
        ...(j.kind === "revolute" || j.kind === "prismatic" ? { axis: localAxisTuple } : {}),
        ...(limits !== undefined && (j.kind === "revolute" || j.kind === "prismatic") ? { limits } : {}),
        enableCollision: j.enableCollision ?? true,
        ...(drives.length > 0 ? { drives } : {}),
      };

      compiledJoints.push({
        childBodyId: b.id,
        parentBodyId: j.parent,
        kind: j.kind,
        worldPivot: [worldPivot.x, worldPivot.y, worldPivot.z],
        worldAxis: [worldAxis.x, worldAxis.y, worldAxis.z],
        limitsRadOrM: limits ?? null,
        ...(resolvedBreakaway ? { breakaway: resolvedBreakaway } : {}),
      });
    }

    const bodyNode = builder.addBody(b.id, {
      position: staged.bodyPos,
      quaternion: staged.bodyQuat,
      motion: typeof b.motion === "object" ? resolveMotion(b.motion, env) : b.motion ?? (b.joint ? "dynamic" : "fixed"),
      ...(staged.bodyDensity !== undefined ? { density: staged.bodyDensity } : {}),
      ...(staged.bodyMat ? { material: staged.bodyMat } : {}),
      ...(b.colliderMaterial ? { colliderMaterial: b.colliderMaterial } : {}),
      ...(staged.parts.length > 0 ? { parts: staged.parts } : {}),
      ...(staged.solids.length > 0 ? { solid: staged.solids } : {}),
      ...(khrJoint ? { joint: khrJoint } : {}),
      ...(bodyExtras ? { extras: bodyExtras } : {}),
    });
    bodyNodes.set(b.id, bodyNode);

    for (const sock of b.sockets ?? []) {
      builder.addSocket(sock.id, {
        parent: bodyNode,
        position: evalVec3(sock.at, env, [0, 0, 0]),
        ...(sock.quat ? { quaternion: sock.quat } : {}),
        ...(sock.extras ? { extras: resolveCadExtras(sock.extras, env) } : {}),
      });
    }
    for (const trig of b.triggers ?? []) {
      builder.addTrigger(trig.id, {
        parent: bodyNode,
        position: evalVec3(trig.at, env, [0, 0, 0]),
        ...(trig.quat ? { quaternion: trig.quat } : {}),
        shape: evalTriggerShape(trig.shape, env),
        ...(trig.collisionSystems ? { collisionSystems: [...trig.collisionSystems] } : {}),
        ...(trig.collideWithSystems ? { collideWithSystems: [...trig.collideWithSystems] } : {}),
        ...(trig.notCollideWithSystems ? { notCollideWithSystems: [...trig.notCollideWithSystems] } : {}),
        ...(trig.extras ? { extras: resolveCadExtras(trig.extras, env) } : {}),
      });
    }
  }

  for (const sock of document.sockets ?? []) {
    builder.addSocket(sock.id, {
      position: evalVec3(sock.at, env, [0, 0, 0]),
      ...(sock.quat ? { quaternion: sock.quat } : {}),
      ...(sock.extras ? { extras: resolveCadExtras(sock.extras, env) } : {}),
    });
  }
  for (const trig of document.triggers ?? []) {
    builder.addTrigger(trig.id, {
      position: evalVec3(trig.at, env, [0, 0, 0]),
      ...(trig.quat ? { quaternion: trig.quat } : {}),
      shape: evalTriggerShape(trig.shape, env),
      ...(trig.collisionSystems ? { collisionSystems: [...trig.collisionSystems] } : {}),
      ...(trig.collideWithSystems ? { collideWithSystems: [...trig.collideWithSystems] } : {}),
      ...(trig.notCollideWithSystems ? { notCollideWithSystems: [...trig.notCollideWithSystems] } : {}),
      ...(trig.extras ? { extras: resolveCadExtras(trig.extras, env) } : {}),
    });
  }

  // Resolve 3D landmark handles
  const landmarks: ResolvedCadLandmark[] = [];
  for (const p of document.params ?? []) {
    if (!p.handle) continue;
    const frame = p.handle.frame ?? "asset";
    const localPos = new Vector3(...evalVec3(p.handle.position, env));
    const localTan = new Vector3(...p.handle.tangent).multiplyScalar(env.lengthFactor);
    if (!Number.isFinite(localTan.lengthSq()) || !(localTan.lengthSq() > 1e-16)) {
      throw new RangeError(`Zero handle tangent on CAD parameter "${p.id}"`);
    }
    if (frame !== "asset") {
      const tf = bodyTransforms.get(frame);
      if (!tf) throw new RangeError(`Handle on param "${p.id}" references unknown body "${frame}"`);
      localPos.applyQuaternion(tf.quat).add(tf.pos);
      localTan.applyQuaternion(tf.quat);
    }
    const step = p.step ?? (p.unit === "count" ? 1 : (p.max - p.min) / 100 || 0.01);
    const worldPosition: Vec3 = [localPos.x, localPos.y, localPos.z];
    const worldTangent: Vec3 = [localTan.x, localTan.y, localTan.z];
    const value = values[p.id]!;
    landmarks.push({
      id: p.id,
      label: p.label,
      unit: p.unit,
      value,
      min: p.min,
      max: p.max,
      step,
      frame,
      worldPosition,
      worldTangent,
      descriptor: {
        id: p.id,
        unit: p.unit,
        value,
        min: p.min,
        max: p.max,
        step,
        tangent: worldTangent,
      },
    });
  }

  // The editor renders this scene directly. Three.js carries userData into glTF extras.
  if (document.extras) builder.scene.userData = resolveCadExtras(document.extras, env);

  const buildSceneExtras = (embedDocument: boolean): Record<string, unknown> | undefined => {
    if (!embedDocument) return undefined;
    // Display preferences belong to the author's editor. Equivalent measurements
    // must have identical physical interchange, including the editable defaults.
    const source = structuredClone(document);
    for (const param of source.params ?? []) delete param.displayUnit;
    const inputs = Object.fromEntries(Object.entries(overrides).map(([id, input]) => [
      id, typeof input === "object" && "value" in input ? values[id] : structuredClone(input),
    ]));
    return {
      khrCad: { document: source, values: { ...values },
        ...(Object.keys(inputs).length ? { overrides: inputs } : {}) },
    };
  };

  return {
    document,
    values,
    siValues: Object.fromEntries(Array.from(env.params, ([id,q]) => [id,q.n])),
    scene: builder.scene,
    specs: builder.specs,
    landmarks,
    joints: compiledJoints,
    breakaways,
    compile<TBody = unknown, TJoint = unknown>() {
      return builder.compile<TBody, TJoint>(buildSceneExtras(true));
    },
    toBundle(embedDocument = true) {
      return compileKhrBundle(builder.scene, builder.specs, buildSceneExtras(embedDocument));
    },
    toGlb(embedDocument = true) {
      return builder.toGlb(buildSceneExtras(embedDocument));
    },
  };
}

function evalTriggerShape(
  shape: NonNullable<KhrCadDocument["triggers"]>[number]["shape"],
  env: CadEnv,
): KhrImplicitShape {
  switch (shape.kind) {
    case "box":
      return { type: "box", size: evalVec3(shape.size, env), borderRadius: shape.borderRadius === undefined ? undefined : measure(shape.borderRadius, env) };
    case "sphere":
      return { type: "sphere", radius: measure(shape.radius, env) };
    case "cylinder": {
      const rb = measure(shape.radiusBottom, env);
      const rt = shape.radiusTop !== undefined ? measure(shape.radiusTop, env) : rb;
      return {
        type: "cylinder", height: measure(shape.height, env), radiusBottom: rb, radiusTop: rt,
        borderRadius: shape.borderRadius === undefined ? undefined : measure(shape.borderRadius, env),
      };
    }
    case "capsule": {
      const rb = measure(shape.radiusBottom, env);
      const rt = shape.radiusTop !== undefined ? measure(shape.radiusTop, env) : rb;
      return { type: "capsule", height: measure(shape.height, env), radiusBottom: rb, radiusTop: rt };
    }
  }
}

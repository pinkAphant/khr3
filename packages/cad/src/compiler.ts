import type { KhrExportNodeFields, KhrExportNodeSpec, KhrImplicitShape, KhrJointDriveSpec, KhrParsedAsset } from "@khr3/core";
import { Box3, MeshStandardMaterial, type Object3D, Quaternion, type Scene, Vector3 } from "three";
import { createKhrAsset, type KhrAssetOptions, type KhrAssetPartSpec } from "./assembly.js";
import { cadValue, type CadParamDescriptor, normalizeJointAxis } from "./authoring.js";
import { displaceGeometry, gearProfile, twistGeometry } from "./deform.js";
import { hollowBoxSolid } from "./hollowBox.js";
import { computeSurfaceOffsets, type ControlSurface, panelPayload, panelSolid } from "./panels.js";
import { profileSolid, type SolidProfile } from "./profileSolid.js";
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

const DEG_TO_RAD = Math.PI / 180;

type OpToken =
  | "+"
  | "-"
  | "*"
  | "**"
  | "/"
  | "%"
  | "("
  | ")"
  | ","
  | "?"
  | ":"
  | "<"
  | "<="
  | ">"
  | ">="
  | "=="
  | "!="
  | "&&"
  | "||"
  | "!";

type Token =
  | { kind: "num"; value: number }
  | { kind: "id"; name: string }
  | { kind: "op"; op: OpToken };

function tokenizeFormula(src: string): Token[] {
  const tokens: Token[] = [];
  let i = 0;
  while (i < src.length) {
    const ch = src[i]!;
    if (ch <= " ") {
      i++;
      continue;
    }
    const two = src.slice(i, i + 2);
    if (
      two === "**" ||
      two === "<=" ||
      two === ">=" ||
      two === "==" ||
      two === "!=" ||
      two === "&&" ||
      two === "||"
    ) {
      tokens.push({ kind: "op", op: two });
      i += 2;
      continue;
    }
    if (
      ch === "+" ||
      ch === "-" ||
      ch === "*" ||
      ch === "/" ||
      ch === "%" ||
      ch === "(" ||
      ch === ")" ||
      ch === "," ||
      ch === "?" ||
      ch === ":" ||
      ch === "<" ||
      ch === ">" ||
      ch === "!"
    ) {
      tokens.push({ kind: "op", op: ch });
      i++;
      continue;
    }
    if ((ch >= "0" && ch <= "9") || ch === ".") {
      let j = i;
      while (j < src.length && ((src[j]! >= "0" && src[j]! <= "9") || src[j] === ".")) j++;
      if (j < src.length && (src[j] === "e" || src[j] === "E")) {
        j++;
        if (j < src.length && (src[j] === "+" || src[j] === "-")) j++;
        while (j < src.length && src[j]! >= "0" && src[j]! <= "9") j++;
      }
      const value = Number(src.slice(i, j));
      if (!Number.isFinite(value)) throw new RangeError(`Invalid numeric literal "${src.slice(i, j)}" in CAD expression`);
      tokens.push({ kind: "num", value });
      i = j;
      continue;
    }
    if (ch === "$" || (ch >= "a" && ch <= "z") || (ch >= "A" && ch <= "Z") || ch === "_") {
      const start = ch === "$" ? i + 1 : i;
      let j = start;
      while (
        j < src.length &&
        ((src[j]! >= "a" && src[j]! <= "z") ||
          (src[j]! >= "A" && src[j]! <= "Z") ||
          (src[j]! >= "0" && src[j]! <= "9") ||
          src[j] === "_")
      ) {
        j++;
      }
      const name = src.slice(start, j);
      if (!name) throw new RangeError(`Empty "$" parameter reference in "${src}"`);
      tokens.push({ kind: "id", name });
      i = j;
      continue;
    }
    throw new RangeError(`Unexpected character "${ch}" in CAD expression "${src}"`);
  }
  return tokens;
}

function evalFormulaString(formula: string, env: Readonly<Record<string, number>>): number {
  const trimmed = formula.trim();
  if (!trimmed) throw new RangeError("Empty CAD expression string");
  if (trimmed.startsWith("$") && /^\$[A-Za-z_][A-Za-z0-9_]*$/.test(trimmed)) {
    const key = trimmed.slice(1);
    const val = env[key];
    if (val === undefined) throw new RangeError(`Unknown CAD parameter "${key}"`);
    return val;
  }
  const tokens = tokenizeFormula(trimmed);
  let pos = 0;

  const peek = (): Token | undefined => tokens[pos];
  const consumeOp = (op: OpToken): boolean => {
    const t = tokens[pos];
    if (t?.kind === "op" && t.op === op) {
      pos++;
      return true;
    }
    return false;
  };

  const parseExpr = (active = true): number => parseTernary(active);

  const parseTernary = (active = true): number => {
    const cond = parseOr(active);
    if (consumeOp("?")) {
      const takeTrue = active && cond !== 0;
      const whenTrue = parseExpr(takeTrue);
      if (!consumeOp(":")) throw new RangeError(`Missing ":" in ternary CAD expression "${formula}"`);
      const whenFalse = parseExpr(active && !takeTrue);
      return takeTrue ? whenTrue : whenFalse;
    }
    return cond;
  };

  const parseOr = (active = true): number => {
    let left = parseAnd(active);
    while (consumeOp("||")) {
      const rhsActive = active && left === 0;
      const right = parseAnd(rhsActive);
      left = left !== 0 || right !== 0 ? 1 : 0;
    }
    return left;
  };

  const parseAnd = (active = true): number => {
    let left = parseComparison(active);
    while (consumeOp("&&")) {
      const rhsActive = active && left !== 0;
      const right = parseComparison(rhsActive);
      left = left !== 0 && right !== 0 ? 1 : 0;
    }
    return left;
  };

  const parseComparison = (active = true): number => {
    let left = parseAdditive(active);
    while (true) {
      if (consumeOp("<=")) left = left <= parseAdditive(active) ? 1 : 0;
      else if (consumeOp(">=")) left = left >= parseAdditive(active) ? 1 : 0;
      else if (consumeOp("<")) left = left < parseAdditive(active) ? 1 : 0;
      else if (consumeOp(">")) left = left > parseAdditive(active) ? 1 : 0;
      else if (consumeOp("==")) left = left === parseAdditive(active) ? 1 : 0;
      else if (consumeOp("!=")) left = left !== parseAdditive(active) ? 1 : 0;
      else break;
    }
    return left;
  };

  const parseAdditive = (active = true): number => {
    let left = parseTerm(active);
    while (true) {
      if (consumeOp("+")) left += parseTerm(active);
      else if (consumeOp("-")) left -= parseTerm(active);
      else break;
    }
    return left;
  };

  const parseTerm = (active = true): number => {
    let left = parseUnary(active);
    while (true) {
      if (consumeOp("*")) left *= parseUnary(active);
      else if (consumeOp("/")) {
        const denom = parseUnary(active);
        if (!active) {
          left = 0;
          continue;
        }
        if (denom === 0) throw new RangeError(`Division by zero in CAD expression "${formula}"`);
        left /= denom;
      } else if (consumeOp("%")) {
        const denom = parseUnary(active);
        if (!active) {
          left = 0;
          continue;
        }
        if (denom === 0) throw new RangeError(`Modulo by zero in CAD expression "${formula}"`);
        left %= denom;
      } else break;
    }
    return left;
  };

  const parseUnary = (active = true): number => {
    if (consumeOp("+")) return parseUnary(active);
    if (consumeOp("-")) return -parseUnary(active);
    if (consumeOp("!")) return parseUnary(active) === 0 ? 1 : 0;
    return parsePower(active);
  };

  const parsePower = (active = true): number => {
    const base = parsePrimary(active);
    if (consumeOp("**")) {
      const exp = parseUnary(active);
      return active ? base ** exp : 0;
    }
    return base;
  };

  const parsePrimary = (active = true): number => {
    if (consumeOp("(")) {
      const inner = parseExpr(active);
      if (!consumeOp(")")) throw new RangeError(`Missing ")" in CAD expression "${formula}"`);
      return inner;
    }
    const tok = peek();
    if (!tok) throw new RangeError(`Unexpected end of CAD expression "${formula}"`);
    if (tok.kind === "num") {
      pos++;
      return tok.value;
    }
    if (tok.kind === "id") {
      pos++;
      if (consumeOp("(")) {
        const args: number[] = [];
        if (!consumeOp(")")) {
          args.push(parseExpr(active));
          while (consumeOp(",")) args.push(parseExpr(active));
          if (!consumeOp(")")) throw new RangeError(`Missing ")" after call "${tok.name}" in "${formula}"`);
        }
        if (!active) return 0;
        switch (tok.name) {
          case "min":
            if (args.length < 1) throw new RangeError("min() requires arguments");
            return Math.min(...args);
          case "max":
            if (args.length < 1) throw new RangeError("max() requires arguments");
            return Math.max(...args);
          case "abs":
            if (args.length !== 1) throw new RangeError("abs() takes 1 argument");
            return Math.abs(args[0]!);
          case "sqrt":
            if (args.length !== 1 || args[0]! < 0) throw new RangeError("sqrt() requires 1 non-negative argument");
            return Math.sqrt(args[0]!);
          case "sin":
            if (args.length !== 1) throw new RangeError("sin() takes 1 argument");
            return Math.sin(args[0]!);
          case "cos":
            if (args.length !== 1) throw new RangeError("cos() takes 1 argument");
            return Math.cos(args[0]!);
          case "tan":
            if (args.length !== 1) throw new RangeError("tan() takes 1 argument");
            return Math.tan(args[0]!);
          case "asin":
            if (args.length !== 1) throw new RangeError("asin() takes 1 argument");
            return Math.asin(args[0]!);
          case "acos":
            if (args.length !== 1) throw new RangeError("acos() takes 1 argument");
            return Math.acos(args[0]!);
          case "atan":
            if (args.length !== 1) throw new RangeError("atan() takes 1 argument");
            return Math.atan(args[0]!);
          case "atan2":
            if (args.length !== 2) throw new RangeError("atan2() takes 2 arguments");
            return Math.atan2(args[0]!, args[1]!);
          case "pow":
            if (args.length !== 2) throw new RangeError("pow() takes 2 arguments");
            return Math.pow(args[0]!, args[1]!);
          case "hypot":
            if (args.length < 1) throw new RangeError("hypot() requires arguments");
            return Math.hypot(...args);
          case "floor":
            if (args.length !== 1) throw new RangeError("floor() takes 1 argument");
            return Math.floor(args[0]!);
          case "ceil":
            if (args.length !== 1) throw new RangeError("ceil() takes 1 argument");
            return Math.ceil(args[0]!);
          case "round":
            if (args.length !== 1) throw new RangeError("round() takes 1 argument");
            return Math.round(args[0]!);
          case "sign":
            if (args.length !== 1) throw new RangeError("sign() takes 1 argument");
            return Math.sign(args[0]!);
          case "clamp":
            if (args.length !== 3) throw new RangeError("clamp() takes 3 arguments");
            return Math.max(args[1]!, Math.min(args[2]!, args[0]!));
          case "lerp":
            if (args.length !== 3) throw new RangeError("lerp() takes 3 arguments");
            return args[0]! + (args[1]! - args[0]!) * args[2]!;
          default:
            throw new RangeError(`Unsupported function "${tok.name}" in CAD expression`);
        }
      }
      if (tok.name === "pi" || tok.name === "PI") return Math.PI;
      if (tok.name === "tau" || tok.name === "TAU") return Math.PI * 2;
      const val = env[tok.name];
      if (val === undefined) throw new RangeError(`Unknown CAD parameter "${tok.name}" in "${formula}"`);
      return val;
    }
    throw new RangeError(`Unexpected token "${tok.op}" in CAD expression "${formula}"`);
  };

  const out = parseExpr();
  if (pos !== tokens.length) {
    throw new RangeError(`Trailing tokens in CAD expression "${formula}"`);
  }
  if (!Number.isFinite(out)) {
    throw new RangeError(`Non-finite result in CAD expression "${formula}"`);
  }
  return out;
}

/** Evaluates a pure JSON `KhrCadExpr` safely without `eval()` or `new Function()`. */
export function evalCadExpr(expr: KhrCadExpr, env: Readonly<Record<string, number>>): number {
  if (typeof expr === "number") {
    if (!Number.isFinite(expr)) throw new RangeError("CAD numeric literal must be finite");
    return expr;
  }
  if (typeof expr === "string") {
    return evalFormulaString(expr, env);
  }
  if (typeof expr === "object" && expr !== null) {
    if ("expr" in expr) {
      return evalFormulaString(expr.expr, env);
    }
    if ("param" in expr) {
      const key = expr.param.startsWith("$") ? expr.param.slice(1) : expr.param;
      const base = env[key];
      if (base === undefined) throw new RangeError(`Unknown CAD parameter "${key}"`);
      if (expr.scale !== undefined && !Number.isFinite(expr.scale)) throw new RangeError("Invalid expr.scale");
      if (expr.offset !== undefined && !Number.isFinite(expr.offset)) throw new RangeError("Invalid expr.offset");
      let v = base * (expr.scale ?? 1) + (expr.offset ?? 0);
      if (expr.Mul !== undefined) v *= evalCadExpr(expr.Mul, env);
      if (expr.Div !== undefined) {
        const d = evalCadExpr(expr.Div, env);
        if (d === 0) throw new RangeError(`Division by zero on param "${key}"`);
        v /= d;
      }
      if (expr.Add !== undefined) v += evalCadExpr(expr.Add, env);
      if (expr.Sub !== undefined) v -= evalCadExpr(expr.Sub, env);
      if (!Number.isFinite(v)) throw new RangeError(`Non-finite CAD expression on param "${key}"`);
      return v;
    }
  }
  throw new RangeError("Invalid CAD expression");
}

function evalVec2(v: KhrCadVec2Expr, env: Readonly<Record<string, number>>): Vec2 {
  return [evalCadExpr(v[0], env), evalCadExpr(v[1], env)];
}

function evalVec3(v: KhrCadVec3Expr | undefined, env: Readonly<Record<string, number>>, fallback: Vec3 = [0, 0, 0]): Vec3 {
  return v ? [evalCadExpr(v[0], env), evalCadExpr(v[1], env), evalCadExpr(v[2], env)] : [...fallback];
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
  values: Record<string, number>;
  scene: Scene;
  specs: KhrExportNodeSpec[];
  landmarks: ResolvedCadLandmark[];
  joints: CompiledCadJointInfo[];
  breakaways: ResolvedCadBreakaway[];
  compile<TBody = unknown, TJoint = unknown>(): KhrParsedAsset<TBody, TJoint>;
  toGlb(embedDocument?: boolean): Promise<ArrayBuffer>;
}

/** Validates and resolves `document.params` defaults merged with `overrides`. */
export function resolveCadParams(
  document: KhrCadDocument,
  overrides: Readonly<Record<string, number>> = {},
): Record<string, number> {
  const out: Record<string, number> = {};
  const seen = new Set<string>();
  for (const p of document.params ?? []) {
    if (!p.id || seen.has(p.id)) throw new RangeError(`Duplicate or empty CAD param id "${p.id}"`);
    seen.add(p.id);
    const step = p.step ?? (p.unit === "count" ? 1 : (p.max - p.min) / 100 || 0.01);
    const raw = overrides[p.id] ?? p.default;
    out[p.id] = cadValue({ id: p.id, unit: p.unit, min: p.min, max: p.max, step }, raw);
  }
  for (const key of Object.keys(overrides)) {
    if (!seen.has(key)) throw new RangeError(`Unknown CAD parameter override "${key}"`);
  }
  return out;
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

function evalProfile(profile: SolidProfileExpr, env: Readonly<Record<string, number>>): SolidProfile {
  switch (profile.kind) {
    case "annulus":
    case "arch":
      return {
        kind: profile.kind,
        diameterM: evalCadExpr(profile.diameterM, env),
        boreM: evalCadExpr(profile.boreM, env),
        segments: Math.round(evalCadExpr(profile.segments, env)),
      };
    case "door":
      return {
        kind: "door",
        widthM: evalCadExpr(profile.widthM, env),
        heightM: evalCadExpr(profile.heightM, env),
        openingWidthM: evalCadExpr(profile.openingWidthM, env),
        openingHeightM: evalCadExpr(profile.openingHeightM, env),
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
        teeth: Math.round(evalCadExpr(profile.teeth, env)),
        moduleM: evalCadExpr(profile.moduleM, env),
        boreM: profile.boreM !== undefined ? evalCadExpr(profile.boreM, env) : 0,
        pressureAngleDeg: profile.pressureAngleDeg !== undefined ? evalCadExpr(profile.pressureAngleDeg, env) : undefined,
      });
      return g.holes.length > 0 ? { kind: "perforated", outline: g.outline, holes: g.holes } : { kind: "polygon", outline: g.outline };
    }
  }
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
  deform?: KhrCadDeformExpr,
  env: Readonly<Record<string, number>> = {},
  density = 0,
  colliderMaterial?: KhrCadColliderMaterial,
): KhrCadSolidPayload {
  const { geometry } = payload;
  if (deform?.twistDeg !== undefined) {
    twistGeometry(geometry, evalCadExpr(deform.twistDeg, env), deform.twistAxis ?? "z");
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
      amount: evalCadExpr(d.amount, env),
      frequency: d.frequency !== undefined ? evalCadExpr(d.frequency, env) : undefined,
      octaves: d.octaves !== undefined ? Math.round(evalCadExpr(d.octaves, env)) : undefined,
      seed: d.seed !== undefined ? Math.round(evalCadExpr(d.seed, env)) : undefined,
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

function evalSweepSection(section: KhrCadSweepSectionExpr, env: Readonly<Record<string, number>>): Vec2[] {
  switch (section.kind) {
    case "circle":
      return sectionCircle(
        evalCadExpr(section.radius, env),
        section.segments !== undefined ? Math.round(evalCadExpr(section.segments, env)) : 16,
      );
    case "rect":
      return sectionRect(
        evalCadExpr(section.width, env),
        evalCadExpr(section.height, env),
        section.cornerRadius !== undefined ? evalCadExpr(section.cornerRadius, env) : 0,
        section.cornerSegments !== undefined ? Math.round(evalCadExpr(section.cornerSegments, env)) : 3,
      );
    case "superellipse":
      return sectionSuperellipse(
        evalCadExpr(section.width, env),
        evalCadExpr(section.height, env),
        section.exponent !== undefined ? evalCadExpr(section.exponent, env) : 2.4,
        section.segments !== undefined ? Math.round(evalCadExpr(section.segments, env)) : 24,
      );
    case "polygon":
      return section.points.map((pt) => evalVec2(pt, env));
  }
}

function evalSweepPath(
  path: KhrCadSweepPathExpr,
  env: Readonly<Record<string, number>>,
): { points: Vec3[]; closed: boolean } {
  switch (path.kind) {
    case "points":
      return { points: path.points.map((pt) => evalVec3(pt, env)), closed: path.closed ?? false };
    case "spline": {
      const closed = path.closed ?? false;
      const segments = path.segments !== undefined ? Math.round(evalCadExpr(path.segments, env)) : 48;
      return { points: sampleSplinePath(path.controlPoints.map((pt) => evalVec3(pt, env)), segments, closed), closed };
    }
    case "circle": {
      const r = evalCadExpr(path.radius, env);
      const segments = path.segments !== undefined ? Math.round(evalCadExpr(path.segments, env)) : 48;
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
          p: path.p !== undefined ? Math.round(evalCadExpr(path.p, env)) : 2,
          q: path.q !== undefined ? Math.round(evalCadExpr(path.q, env)) : 3,
          majorRadius: evalCadExpr(path.majorRadius, env),
          minorRadius: evalCadExpr(path.minorRadius, env),
          segments: path.segments !== undefined ? Math.round(evalCadExpr(path.segments, env)) : 96,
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
  env: Readonly<Record<string, number>>,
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
  overrides: Readonly<Record<string, number>> = {},
  assetOptions: KhrAssetOptions = {},
): CompiledCadDocument {
  if (!document || typeof document.name !== "string" || !document.name.trim()) {
    throw new RangeError("KhrCadDocument requires a non-empty name");
  }
  const values = resolveCadParams(document, overrides);
  const builder = createKhrAsset(document.name, assetOptions);

  // Precompute shared mitered control surfaces
  const surfaces = new Map<string, ControlSurface>();
  for (const [surfId, spec] of Object.entries(document.surfaces ?? {})) {
    const positions = spec.positions.map((pt) => evalVec3(pt, values));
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
    const bodyPos = evalVec3(b.at, values, [0, 0, 0]);
    const bodyQuat: Quat = b.quat ? ([...b.quat] as Quat) : [0, 0, 0, 1];
    const bodyPosVec = new Vector3(...bodyPos);
    const bodyQuatObj = new Quaternion(...bodyQuat).normalize();
    bodyTransforms.set(b.id, { pos: bodyPosVec, quat: bodyQuatObj });

    const bodyDensity = b.density !== undefined ? evalCadExpr(b.density, values) : undefined;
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
        const count = Math.round(evalCadExpr(s.count, values));
        if (!Number.isInteger(count) || count < 0) {
          throw new RangeError(`Body "${b.id}" repeat count must be a non-negative integer (got ${count})`);
        }
        if (count === 0) return;
        const axis = s.axis ?? "y";
        const baseAt = new Vector3(...evalVec3(s.at, values, [0, 0, 0]));
        if (s.mode === "linear") {
          const start = evalVec3(s.start, values, [0, 0, 0]);
          const step = evalVec3(s.step, values, [0, 0, 0]);
          const rotStep = evalVec3(s.rotateStepDeg, values, [0, 0, 0]);
          for (let i = 0; i < count; i++) {
            const rawLocalPos: Vec3 = [
              start[0] + step[0] * i + baseAt.x,
              start[1] + step[1] * i + baseAt.y,
              start[2] + step[2] * i + baseAt.z,
            ];
            const rawLocalQuatObj = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), rotStep[0] * i * DEG_TO_RAD)
              .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), rotStep[1] * i * DEG_TO_RAD))
              .multiply(new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), rotStep[2] * i * DEG_TO_RAD));
            const rawLocalQuat: Quat = [rawLocalQuatObj.x, rawLocalQuatObj.y, rawLocalQuatObj.z, rawLocalQuatObj.w];
            const localPos = new Vector3(...mirrorVec3(rawLocalPos, mirrorSign));
            const localQuat = new Quaternion(...mirrorQuat(rawLocalQuat, mirrorSign)).normalize();
            const nextPos = localPos.applyQuaternion(xfQuat).add(xfPos);
            const nextQuat = xfQuat.clone().multiply(localQuat).normalize();
            compileSolid(s.solid, idx, nextPos, nextQuat, `${nameSuffix}_${i}`, mirrorSign);
          }
        } else if (s.mode === "radial") {
          const r = evalCadExpr(s.radius ?? 0, values);
          const startRad = (s.startAngleDeg !== undefined ? evalCadExpr(s.startAngleDeg, values) : 0) * DEG_TO_RAD;
          const sweepDeg = s.sweepAngleDeg !== undefined ? evalCadExpr(s.sweepAngleDeg, values) : 360;
          const full = Math.abs(sweepDeg - 360) <= 1e-7;
          const denom = full ? count : Math.max(1, count - 1);
          const align = s.alignToAngle ?? true;
          const axisVec = axisUnitVec(axis);
          for (let i = 0; i < count; i++) {
            const theta = startRad + (sweepDeg * DEG_TO_RAD * i) / denom;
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
          const outerR = evalCadExpr(s.radius ?? 0, values);
          const angleRad = (s.angleDeg !== undefined ? evalCadExpr(s.angleDeg, values) : 137.508) * DEG_TO_RAD;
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
        const rawAt = evalVec3(s.at, values, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        let shape: KhrImplicitShape;
        let halfExt: Vector3;
        if (s.kind === "box") {
          const size = evalVec3(s.size, values);
          shape = { type: "box", size };
          halfExt = new Vector3(size[0] * 0.5, size[1] * 0.5, size[2] * 0.5);
        } else if (s.kind === "sphere") {
          const r = evalCadExpr(s.radius, values);
          shape = { type: "sphere", radius: r };
          halfExt = new Vector3(r, r, r);
        } else if (s.kind === "cylinder") {
          const h = evalCadExpr(s.height, values);
          const rb = evalCadExpr(s.radiusBottom, values);
          const rt = s.radiusTop !== undefined ? evalCadExpr(s.radiusTop, values) : rb;
          shape = mirrorSign[1] < 0
            ? { type: "cylinder", height: h, radiusBottom: rt, radiusTop: rb }
            : { type: "cylinder", height: h, radiusBottom: rb, radiusTop: rt };
          const rm = Math.max(rb, rt);
          halfExt = new Vector3(rm, h * 0.5, rm);
        } else {
          const h = evalCadExpr(s.height, values);
          const rb = evalCadExpr(s.radiusBottom, values);
          const rt = s.radiusTop !== undefined ? evalCadExpr(s.radiusTop, values) : rb;
          shape = mirrorSign[1] < 0
            ? { type: "capsule", height: h, radiusBottom: rt, radiusTop: rb }
            : { type: "capsule", height: h, radiusBottom: rb, radiusTop: rt };
          const rm = Math.max(rb, rt);
          halfExt = new Vector3(rm, h * 0.5 + rm, rm);
        }
        if ((shape.type === "box" || shape.type === "cylinder") && "borderRadius" in s && s.borderRadius !== undefined) {
          shape.borderRadius = evalCadExpr(s.borderRadius, values);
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
        const size = evalVec3(s.size, values);
        const thickness = evalCadExpr(s.thickness, values);
        const rawAt = evalVec3(s.at, values, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? evalCadExpr(s.density, values) : bodyDensity;
        const rawPayload = hollowBoxSolid({
          name: partName ?? `${b.id}_Hollow_${idx}${nameSuffix}`,
          size,
          thickness,
          open: s.open,
          ...(density !== undefined ? { densityKgM3: density } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign);
        solids.push(payload);
        recordPart(
          partName,
          new Vector3(...at),
          new Quaternion(...quat).normalize(),
          new Vector3(size[0] * 0.5, size[1] * 0.5, size[2] * 0.5),
        );
      } else if (s.kind === "profile") {
        const depthM = evalCadExpr(s.depth, values);
        const rawAt = evalVec3(s.at, values, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? evalCadExpr(s.density, values) : (bodyDensity ?? 1000);
        const rawPayload = profileSolid({
          name: partName ?? `${b.id}_Profile_${idx}${nameSuffix}`,
          depthM,
          densityKgM3: density,
          profile: evalProfile(s.profile, values),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, s.deform, values, density, s.colliderMaterial);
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
      } else if (s.kind === "revolve") {
        const rawAt = evalVec3(s.at, values, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? evalCadExpr(s.density, values) : (bodyDensity ?? 1000);
        const rawPayload = revolveSolid({
          name: partName ?? `${b.id}_Revolve_${idx}${nameSuffix}`,
          profile: s.profile.map((pt) => evalVec2(pt, values)),
          segments: s.segments !== undefined ? Math.round(evalCadExpr(s.segments, values)) : undefined,
          angleDeg: s.angleDeg !== undefined ? evalCadExpr(s.angleDeg, values) : undefined,
          densityKgM3: density,
          ...(s.colliderMode ? { colliderMode: s.colliderMode } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, s.deform, values, density, s.colliderMaterial);
        solids.push(payload);
        const bb = payload.geometry.boundingBox!;
        recordPart(partName, bb.getCenter(new Vector3()), new Quaternion(0, 0, 0, 1), bb.getSize(new Vector3()).multiplyScalar(0.5));
      } else if (s.kind === "sweep") {
        const rawAt = evalVec3(s.at, values, [0, 0, 0]);
        const rawQuat: Quat = s.quat ? ([...s.quat] as Quat) : [0, 0, 0, 1];
        const { at, quat } = transformSolidPose(rawAt, rawQuat, xfPos, xfQuat, mirrorSign);
        const density = s.density !== undefined ? evalCadExpr(s.density, values) : (bodyDensity ?? 1000);
        const pathData = evalSweepPath(s.path, values);
        const rawPayload = sweepSolid({
          name: partName ?? `${b.id}_Sweep_${idx}${nameSuffix}`,
          section: evalSweepSection(s.section, values),
          path: pathData.points,
          closed: s.closed ?? pathData.closed,
          frame: s.frame,
          twistDeg: s.twistDeg !== undefined ? evalCadExpr(s.twistDeg, values) : undefined,
          densityKgM3: density,
          ...(s.colliderMode ? { colliderMode: s.colliderMode } : {}),
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign, s.deform, values, density, s.colliderMaterial);
        solids.push(payload);
        const bb = payload.geometry.boundingBox!;
        recordPart(partName, bb.getCenter(new Vector3()), new Quaternion(0, 0, 0, 1), bb.getSize(new Vector3()).multiplyScalar(0.5));
      } else if (s.kind === "panel") {
        const surf = surfaces.get(s.surface);
        if (!surf) throw new RangeError(`Body "${b.id}" panel references unknown surface "${s.surface}"`);
        const thicknessM = evalCadExpr(s.thickness, values);
        const density = s.density !== undefined ? evalCadExpr(s.density, values) : (bodyDensity ?? 1000);
        const pSolid = panelSolid(surf, s.tag, thicknessM);
        const { at, quat } = transformSolidPose([0, 0, 0], [0, 0, 0, 1], xfPos, xfQuat, mirrorSign);
        const rawPayload = panelPayload(pSolid, {
          name: partName ?? `${b.id}_${s.tag}${nameSuffix}`,
          pivot: bodyPos,
          densityKgM3: density,
          ...(partMat ? { material: partMat } : {}),
          ...(s.colliderMaterial ? { colliderMaterial: s.colliderMaterial } : {}),
        });
        const payload = placeSolid(rawPayload, at, quat, mirrorSign);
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
    let bodyExtras: Record<string, unknown> | undefined = b.extras ? structuredClone(b.extras) : undefined;

    if (b.joint) {
      const j = b.joint;
      if (!bodyTransforms.has(j.parent)) {
        throw new RangeError(`Body "${b.id}" joint references unknown parent body "${j.parent}"`);
      }
      const { worldPivot, worldAxis } = resolveJointAnchor(
        b.id,
        j,
        values,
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

      let limits: [number, number] | null | undefined;
      if (j.rangeDeg !== undefined) {
        limits =
          j.rangeDeg === null
            ? null
            : [evalCadExpr(j.rangeDeg[0], values) * DEG_TO_RAD, evalCadExpr(j.rangeDeg[1], values) * DEG_TO_RAD];
      } else if (j.range !== undefined) {
        limits = j.range === null ? null : [evalCadExpr(j.range[0], values), evalCadExpr(j.range[1], values)];
      }
      if (limits && limits[0] > limits[1]) {
        throw new RangeError(`Joint on "${b.id}" has min > max ([${limits[0]}, ${limits[1]}])`);
      }

      const drives: KhrJointDriveSpec[] = [];
      const expDriveType: "linear" | "angular" = j.kind === "prismatic" ? "linear" : "angular";
      const dampingVal = j.damping !== undefined ? evalCadExpr(j.damping, values) : undefined;

      if (j.drive) {
        const d = j.drive;
        const posTarget =
          d.positionTargetDeg !== undefined
            ? evalCadExpr(d.positionTargetDeg, values) * DEG_TO_RAD
            : d.positionTarget !== undefined
              ? evalCadExpr(d.positionTarget, values)
              : undefined;
        const velTarget = d.velocityTarget !== undefined ? evalCadExpr(d.velocityTarget, values) : undefined;
        drives.push({
          type: expDriveType,
          axis: primary,
          mode: d.mode ?? "acceleration",
          ...(posTarget !== undefined ? { positionTarget: posTarget } : velTarget === undefined ? { positionTarget: 0 } : {}),
          ...(velTarget !== undefined ? { velocityTarget: velTarget } : {}),
          ...(d.stiffness !== undefined ? { stiffness: evalCadExpr(d.stiffness, values) } : {}),
          ...(d.damping !== undefined
            ? { damping: evalCadExpr(d.damping, values) }
            : dampingVal !== undefined
              ? { damping: dampingVal }
              : {}),
          ...(d.maxForce !== undefined ? { maxForce: evalCadExpr(d.maxForce, values) } : {}),
        });
      } else if (
        (j.kind === "revolute" && j.latchTorqueNm !== undefined) ||
        (j.kind === "prismatic" && j.latchForceN !== undefined)
      ) {
        const maxHold =
          j.kind === "revolute"
            ? evalCadExpr(j.latchTorqueNm!, values)
            : evalCadExpr(j.latchForceN!, values);
        if (!(maxHold >= 0)) throw new RangeError(`Negative latch threshold on "${b.id}"`);
        const closedTarget = limits ? Math.max(limits[0], Math.min(limits[1], 0)) : 0;
        const stiffness =
          j.latchStiffness !== undefined ? evalCadExpr(j.latchStiffness, values) : Math.max(40, maxHold * 200);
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
        const maxForceN = j.breakaway.maxForceN !== undefined ? evalCadExpr(j.breakaway.maxForceN, values) : undefined;
        const maxTorqueNm =
          j.breakaway.maxTorqueNm !== undefined ? evalCadExpr(j.breakaway.maxTorqueNm, values) : undefined;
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
      motion: b.motion ?? (b.joint ? "dynamic" : "fixed"),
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
        position: evalVec3(sock.at, values, [0, 0, 0]),
        ...(sock.quat ? { quaternion: sock.quat } : {}),
        ...(sock.extras ? { extras: sock.extras } : {}),
      });
    }
    for (const trig of b.triggers ?? []) {
      builder.addTrigger(trig.id, {
        parent: bodyNode,
        position: evalVec3(trig.at, values, [0, 0, 0]),
        ...(trig.quat ? { quaternion: trig.quat } : {}),
        shape: evalTriggerShape(trig.shape, values),
        ...(trig.collisionSystems ? { collisionSystems: [...trig.collisionSystems] } : {}),
        ...(trig.collideWithSystems ? { collideWithSystems: [...trig.collideWithSystems] } : {}),
        ...(trig.notCollideWithSystems ? { notCollideWithSystems: [...trig.notCollideWithSystems] } : {}),
        ...(trig.extras ? { extras: trig.extras } : {}),
      });
    }
  }

  for (const sock of document.sockets ?? []) {
    builder.addSocket(sock.id, {
      position: evalVec3(sock.at, values, [0, 0, 0]),
      ...(sock.quat ? { quaternion: sock.quat } : {}),
      ...(sock.extras ? { extras: sock.extras } : {}),
    });
  }
  for (const trig of document.triggers ?? []) {
    builder.addTrigger(trig.id, {
      position: evalVec3(trig.at, values, [0, 0, 0]),
      ...(trig.quat ? { quaternion: trig.quat } : {}),
      shape: evalTriggerShape(trig.shape, values),
      ...(trig.collisionSystems ? { collisionSystems: [...trig.collisionSystems] } : {}),
      ...(trig.collideWithSystems ? { collideWithSystems: [...trig.collideWithSystems] } : {}),
      ...(trig.notCollideWithSystems ? { notCollideWithSystems: [...trig.notCollideWithSystems] } : {}),
      ...(trig.extras ? { extras: trig.extras } : {}),
    });
  }

  // Resolve 3D landmark handles
  const landmarks: ResolvedCadLandmark[] = [];
  for (const p of document.params ?? []) {
    if (!p.handle) continue;
    const frame = p.handle.frame ?? "asset";
    const localPos = new Vector3(...evalVec3(p.handle.position, values));
    const localTan = new Vector3(...p.handle.tangent);
    if (!(localTan.lengthSq() > 1e-16)) {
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

  const buildSceneExtras = (embedDocument: boolean): Record<string, unknown> | undefined => {
    if (!embedDocument && !document.extras) return undefined;
    return {
      ...document.extras,
      ...(embedDocument ? { khrCad: { document: structuredClone(document), values: { ...values } } } : {}),
    };
  };

  return {
    document,
    values,
    scene: builder.scene,
    specs: builder.specs,
    landmarks,
    joints: compiledJoints,
    breakaways,
    compile<TBody = unknown, TJoint = unknown>() {
      return builder.compile<TBody, TJoint>(buildSceneExtras(true));
    },
    toGlb(embedDocument = true) {
      return builder.toGlb(buildSceneExtras(embedDocument));
    },
  };
}

function evalTriggerShape(
  shape: NonNullable<KhrCadDocument["triggers"]>[number]["shape"],
  env: Readonly<Record<string, number>>,
): KhrImplicitShape {
  switch (shape.kind) {
    case "box":
      return { type: "box", size: evalVec3(shape.size, env), borderRadius: shape.borderRadius === undefined ? undefined : evalCadExpr(shape.borderRadius, env) };
    case "sphere":
      return { type: "sphere", radius: evalCadExpr(shape.radius, env) };
    case "cylinder": {
      const rb = evalCadExpr(shape.radiusBottom, env);
      const rt = shape.radiusTop !== undefined ? evalCadExpr(shape.radiusTop, env) : rb;
      return {
        type: "cylinder", height: evalCadExpr(shape.height, env), radiusBottom: rb, radiusTop: rt,
        borderRadius: shape.borderRadius === undefined ? undefined : evalCadExpr(shape.borderRadius, env),
      };
    }
    case "capsule": {
      const rb = evalCadExpr(shape.radiusBottom, env);
      const rt = shape.radiusTop !== undefined ? evalCadExpr(shape.radiusTop, env) : rb;
      return { type: "capsule", height: evalCadExpr(shape.height, env), radiusBottom: rb, radiusTop: rt };
    }
  }
}

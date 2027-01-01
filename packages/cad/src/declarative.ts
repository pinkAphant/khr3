import * as THREE from "three";
import {
  compileCadDocument, resolveCadMeasurements,
  cadLengthFactor,
  convertCadValue,
  evalCadMeasurement,
  type CadLengthUnit,
  type CadOverrides,
  evalCadExpr,
  type CadParamUnit,
  type CompiledCadDocument,
  type FaceDir,
  type KhrCadBodySpec,
  type KhrCadBreakawaySpec,
  type KhrCadColliderMaterial,
  type KhrCadDeformExpr,
  type KhrCadDocument,
  type KhrCadExpr,
  type KhrCadJointAnchor,
  type KhrCadJointDriveDoc,
  type KhrCadJointSpec,
  type KhrCadParam,
  type KhrCadSocketSpec,
  type KhrCadSolid,
  type KhrCadSurfaceSpec,
  type KhrCadSweepPathExpr,
  type KhrCadSweepSectionExpr,
  type KhrCadTriggerSpec,
  type KhrCadVec2Expr,
  type KhrCadVec3Expr,
  type KhrCadVisualStyle,
  type Quat,
  type SolidMeshColliderMode,
  type SolidProfileExpr,
  type SweepFrameMode,
  type Vec3,
} from "./index.js";
export type { CadLengthUnit };

export type DeclarativeParamUnit = CadParamUnit;

export type DeclarativeMaterialSpec =
  | string
  | readonly [string, number?, number?, number?]
  | KhrCadVisualStyle;

export interface DeclarativeHandleSpec {
  frame?: "asset" | string;
  position: KhrCadVec3Expr;
  tangent: Vec3;
}

export interface DeclarativeParamObjectSpec {
  id?: string;
  label?: string;
  unit?: DeclarativeParamUnit;
  default: number;
  expression?: KhrCadExpr;
  displayUnit?: CadParamUnit;
  min: number;
  max: number;
  step?: number;
  handle?: DeclarativeHandleSpec;
}

export type DeclarativeParamTupleSpec = readonly [
  defaultValue: number,
  min: number,
  max: number,
  step?: number,
  unit?: DeclarativeParamUnit,
];

export type DeclarativeParamSpec =
  | number
  | DeclarativeParamTupleSpec
  | DeclarativeParamObjectSpec;

export type DeclarativeSolidSpec = Record<string, unknown>;
export type DeclarativeJointSpec = Record<string, unknown>;
export type DeclarativeSocketSpec = Record<string, unknown>;
export type DeclarativeTriggerSpec = Record<string, unknown>;

export interface DeclarativeBodySpec {
  id: string;
  at?: KhrCadVec3Expr;
  quat?: Quat;
  deg?: readonly [number, number, number];
  rx?: number;
  ry?: number;
  rz?: number;
  motion?: KhrCadBodySpec["motion"];
  mass?: KhrCadExpr;
  density?: KhrCadExpr;
  material?: string;
  mat?: string;
  color?: string | number;
  roughness?: number;
  metalness?: number;
  opacity?: number;
  friction?: number;
  restitution?: number;
  colliderMaterial?: KhrCadColliderMaterial;
  solids: readonly DeclarativeSolidSpec[];
  sockets?: readonly DeclarativeSocketSpec[] | Readonly<Record<string, KhrCadVec3Expr | DeclarativeSocketSpec>>;
  triggers?: readonly DeclarativeTriggerSpec[];
  joint?: DeclarativeJointSpec;
  extras?: Record<string, unknown>;
  when?: KhrCadExpr | boolean;
}

export interface DeclarativeArchetypeSpec {
  name?: string;
  extends?: string;
  units?: CadLengthUnit;
  params?: Readonly<Record<string, DeclarativeParamSpec>> | readonly DeclarativeParamObjectSpec[];
  constants?: Readonly<Record<string, number | string | boolean>>;
  materials?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  palette?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  mats?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  surfaces?: Readonly<Record<string, KhrCadSurfaceSpec>>;
  bodies?: readonly DeclarativeBodySpec[];
  sockets?: readonly DeclarativeSocketSpec[] | Readonly<Record<string, KhrCadVec3Expr | DeclarativeSocketSpec>>;
  triggers?: readonly DeclarativeTriggerSpec[];
  extras?: Record<string, unknown>;
}

/**
 * Pure JSON/YAML-serializable declarative CAD schema describing units,
 * parameterized archetypes/templates, reusable materials/palette, bounds/handles,
 * and optional field aliases. Lowers cleanly to `KhrCadDocument`.
 */
export interface DeclarativeCadSchema {
  name: string;
  version?: string | number;
  units?: CadLengthUnit;
  defaultArchetype?: string;
  aliases?: Readonly<Record<string, string>>;
  constants?: Readonly<Record<string, number | string | boolean>>;
  params?: Readonly<Record<string, DeclarativeParamSpec>> | readonly DeclarativeParamObjectSpec[];
  materials?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  palette?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  mats?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  archetypes?: Readonly<Record<string, DeclarativeArchetypeSpec>>;
  templates?: Readonly<Record<string, DeclarativeArchetypeSpec>>;
  surfaces?: Readonly<Record<string, KhrCadSurfaceSpec>>;
  bodies?: readonly DeclarativeBodySpec[];
  sockets?: readonly DeclarativeSocketSpec[] | Readonly<Record<string, KhrCadVec3Expr | DeclarativeSocketSpec>>;
  triggers?: readonly DeclarativeTriggerSpec[];
  extras?: Record<string, unknown>;
}

export interface CadSchemaAdapter<TRecipe = unknown> {
  /** Identifier for this recipe schema (e.g. "recipe/v1", "khr3/cad", "rover-kit/v1"). */
  readonly name: string;
  /** Lower a parsed or raw recipe into a canonical `KhrCadDocument`. */
  lower(recipe: TRecipe): KhrCadDocument;
}

export type CadSchemaInput<TRecipe = string | Record<string, unknown>> =
  | string
  | DeclarativeCadSchema
  | CadSchemaAdapter<TRecipe>;

export interface ArchetypeEntry {
  readonly source?: DeclarativeCadSchema;
  readonly slug: string;
  readonly domain: string;
  readonly document: KhrCadDocument;
}

export interface LowerWithSchemaOptions<TRecipe = string | Record<string, unknown>> {
  /** Declarative schema (JSON/YAML string or object) or JS adapter; optional when using a library. */
  schema?: CadSchemaInput<TRecipe>;
  /** Recipe to lower (JSON/YAML string or object); when omitted, resolves `archetype` from schema or `library`. */
  recipe?: TRecipe;
  /** Archetype slug/name fallback when `recipe` is omitted or does not specify `archetype`. */
  archetype?: string;
}

export interface LoweredSchemaResult {
  schema: string;
  archetype?: string;
  document: KhrCadDocument;
}

export interface CompileWithSchemaOptions<TRecipe = string | Record<string, unknown>>
  extends LowerWithSchemaOptions<TRecipe> {
  /** Optional parameter overrides passed to `compileCadDocument`. */
  overrides?: CadOverrides;
}

export interface CompiledSchemaResult extends LoweredSchemaResult {
  compiled: CompiledCadDocument;
}


/** Optional author-owned palette and external base documents. No global registry. */
export interface CadRecipeLibrary {
  materials?: Readonly<Record<string, KhrCadVisualStyle>>;
  resolve?: (name: string) => ArchetypeEntry | undefined;
  instantiate?: (slug: string, recipe: Record<string, unknown>) => KhrCadDocument;
}

// Lightweight Browser-Safe YAML / JSON Parser

const HEX_COLOR_AT_START = /^#(?:[0-9a-fA-F]{3}|[0-9a-fA-F]{6}|[0-9a-fA-F]{8})(?=$|[\s,\]\}])/;

function stripYamlLineComment(line: string): string {
  let inSingle = false;
  let inDouble = false;
  for (let i = 0; i < line.length; i++) {
    const ch = line[i]!;
    if (ch === "'" && !inDouble) {
      inSingle = !inSingle;
    } else if (ch === '"' && !inSingle && line[i - 1] !== "\\") {
      inDouble = !inDouble;
    } else if (ch === "#" && !inSingle && !inDouble && (i === 0 || /\s/.test(line[i - 1]!))) {
      // Allow unquoted hex colors in value position (e.g. `paint: #ff2d95`), while stripping real comments.
      if (i > 0 && HEX_COLOR_AT_START.test(line.slice(i))) {
        const before = line.slice(0, i).trimEnd();
        const prev = before[before.length - 1];
        if (prev === ":" || prev === "[" || prev === "," || prev === "-") {
          continue;
        }
      }
      return line.slice(0, i);
    }
  }
  return line;
}

function splitFlowTopLevel(src: string, sep = ","): string[] {
  const parts: string[] = [];
  let depth = 0;
  let inSingle = false;
  let inDouble = false;
  let start = 0;
  for (let i = 0; i < src.length; i++) {
    const ch = src[i]!;
    if (ch === "'" && !inDouble) inSingle = !inSingle;
    else if (ch === '"' && !inSingle && src[i - 1] !== "\\") inDouble = !inDouble;
    else if (!inSingle && !inDouble) {
      if (ch === "[" || ch === "{" || ch === "(") depth++;
      else if (ch === "]" || ch === "}" || ch === ")") depth--;
      else if (ch === sep && depth === 0) {
        parts.push(src.slice(start, i));
        start = i + 1;
      }
    }
  }
  parts.push(src.slice(start));
  return parts;
}

function findKeyValueColon(src: string): number {
  let depth = 0;
  let inSingle = false;
  let inDouble = false;
  for (let i = 0; i < src.length; i++) {
    const ch = src[i]!;
    if (ch === "'" && !inDouble) inSingle = !inSingle;
    else if (ch === '"' && !inSingle && src[i - 1] !== "\\") inDouble = !inDouble;
    else if (!inSingle && !inDouble) {
      if (ch === "[" || ch === "{" || ch === "(") depth++;
      else if (ch === "]" || ch === "}" || ch === ")") depth--;
      else if (ch === ":" && depth === 0 && (i + 1 === src.length || /\s/.test(src[i + 1]!))) {
        return i;
      }
    }
  }
  return -1;
}

function parseYamlScalar(raw: string): unknown {
  const s = raw.trim();
  if (!s || s === "~" || s === "null") return null;
  if (s === "true") return true;
  if (s === "false") return false;
  if (s.startsWith('"') && s.endsWith('"') && s.length >= 2) {
    try {
      return JSON.parse(s);
    } catch {
      return s.slice(1, -1);
    }
  }
  if (s.startsWith("'") && s.endsWith("'") && s.length >= 2) {
    return s.slice(1, -1).replaceAll("''", "'");
  }
  if (s.startsWith("[") && s.endsWith("]")) {
    const inner = s.slice(1, -1).trim();
    if (!inner) return [];
    return splitFlowTopLevel(inner, ",")
      .filter((p) => p.trim() !== "")
      .map(parseYamlScalar);
  }
  if (s.startsWith("{") && s.endsWith("}")) {
    const inner = s.slice(1, -1).trim();
    const obj: Record<string, unknown> = Object.create(null);
    if (!inner) return obj;
    for (const entry of splitFlowTopLevel(inner, ",")) {
      if (!entry.trim()) continue;
      const idx = findKeyValueColon(entry);
      if (idx < 0) throw new SyntaxError(`Invalid YAML flow map entry "${entry}"`);
      const k = String(parseYamlScalar(entry.slice(0, idx)));
      obj[k] = parseYamlScalar(entry.slice(idx + 1));
    }
    return obj;
  }
  if (/^-?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?$/.test(s)) {
    return Number(s);
  }
  return s;
}

function isSeqLine(text: string): boolean {
  return text === "-" || text.startsWith("- ");
}

function parseStructuredYaml(yamlText: string): unknown {
  const lines: Array<{ indent: number; text: string }> = [];
  for (const rawLine of yamlText.split(/\r?\n/)) {
    const cleaned = stripYamlLineComment(rawLine).replace(/\s+$/, "");
    const trimmed = cleaned.trim();
    if (!trimmed || trimmed === "---" || trimmed === "...") continue;
    const indent = cleaned.length - cleaned.trimStart().length;
    lines.push({ indent, text: cleaned.slice(indent) });
  }
  if (lines.length === 0) return {};
  let pos = 0;

  function newKey(target: Record<string, unknown>, raw: string): string {
    const key = String(parseYamlScalar(raw));
    if (key in target) throw new SyntaxError(`Duplicate YAML key "${key}"`);
    return key;
  }

  function parseNestedValue(parentIndent: number): unknown {
    if (pos >= lines.length) return null;
    const next = lines[pos]!;
    if (next.indent > parentIndent) return parseBlock(parentIndent + 1);
    if (next.indent === parentIndent && isSeqLine(next.text)) return parseBlock(parentIndent);
    return null;
  }

  function parseBlock(minIndent: number): unknown {
    if (pos >= lines.length || lines[pos]!.indent < minIndent) return null;
    const baseIndent = lines[pos]!.indent;
    if (isSeqLine(lines[pos]!.text)) {
      const arr: unknown[] = [];
      while (pos < lines.length && lines[pos]!.indent === baseIndent && isSeqLine(lines[pos]!.text)) {
        const rest = lines[pos]!.text.slice(1).trim();
        pos++;
        if (!rest) {
          arr.push(parseBlock(baseIndent + 1));
          continue;
        }
        const colonIdx = findKeyValueColon(rest);
        if (colonIdx >= 0 && !rest.startsWith("{") && !rest.startsWith("[")) {
          const itemObj: Record<string, unknown> = Object.create(null);
          const k = newKey(itemObj, rest.slice(0, colonIdx));
          const vStr = rest.slice(colonIdx + 1).trim();
          itemObj[k] = vStr ? parseYamlScalar(vStr) : parseNestedValue(baseIndent);
          while (pos < lines.length && lines[pos]!.indent > baseIndent) {
            const subIndent = lines[pos]!.indent;
            const subText = lines[pos]!.text;
            const sc = findKeyValueColon(subText);
            if (sc < 0) throw new SyntaxError(`Expected "key: value" in YAML line "${subText}"`);
            const sk = newKey(itemObj, subText.slice(0, sc));
            const sv = subText.slice(sc + 1).trim();
            pos++;
            itemObj[sk] = sv ? parseYamlScalar(sv) : parseNestedValue(subIndent);
          }
          arr.push(itemObj);
        } else {
          arr.push(parseYamlScalar(rest));
        }
      }
      return arr;
    }

    const obj: Record<string, unknown> = Object.create(null);
    while (pos < lines.length && lines[pos]!.indent === baseIndent && !isSeqLine(lines[pos]!.text)) {
      const t = lines[pos]!.text;
      const colonIdx = findKeyValueColon(t);
      if (colonIdx < 0) throw new SyntaxError(`Expected "key: value" in YAML line "${t}"`);
      const k = newKey(obj, t.slice(0, colonIdx));
      const vStr = t.slice(colonIdx + 1).trim();
      pos++;
      obj[k] = vStr ? parseYamlScalar(vStr) : parseNestedValue(baseIndent);
    }
    return obj;
  }

  const root = parseBlock(0) ?? {};
  // Whatever no block claimed is indented wrongly, or is a block scalar, which this subset of YAML leaves out.
  if (pos < lines.length) throw new SyntaxError(`Unexpected YAML line "${lines[pos]!.text}"`);
  return root;
}

/** Parse a JSON or YAML CAD schema/recipe string (or pass through an existing object). */
export function parseCadData(input: string | Record<string, unknown>): Record<string, unknown> {
  if (typeof input !== "string") {
    if (input === null || typeof input !== "object" || Array.isArray(input)) {
      throw new TypeError("Expected CAD schema/recipe to be a JSON/YAML string or plain object.");
    }
    return input;
  }
  const trimmed = input.trim();
  if (!trimmed) return {};
  if (trimmed.startsWith("{")) {
    const parsed = JSON.parse(trimmed) as unknown;
    if (parsed === null || typeof parsed !== "object" || Array.isArray(parsed)) {
      throw new TypeError("Expected top-level JSON object for CAD schema/recipe.");
    }
    return parsed as Record<string, unknown>;
  }
  const parsed = parseStructuredYaml(trimmed);
  if (parsed === null || typeof parsed !== "object" || Array.isArray(parsed)) {
    throw new TypeError("Expected top-level YAML mapping for CAD schema/recipe.");
  }
  return parsed as Record<string, unknown>;
}

// Schema Detection, Normalization & Helpers

export function isPlainObject(v: unknown): v is Record<string, unknown> {
  return typeof v === "object" && v !== null && !Array.isArray(v);
}

export function isSchemaAdapter(v: unknown): v is CadSchemaAdapter<unknown> {
  return isPlainObject(v) && typeof v.name === "string" && typeof v.lower === "function";
}

export function isCanonicalKhrDocument(obj: Record<string, unknown>): boolean {
  if (!Array.isArray(obj.bodies)) return false;
  if ("mats" in obj || "palette" in obj || "materials" in obj || "archetypes" in obj || "templates" in obj || "aliases" in obj) {
    return false;
  }
  if (obj.params !== undefined && !Array.isArray(obj.params)) return false;
  // Detect recipe/v1 shorthand solids inside bodies so they lower cleanly instead of failing compileCadDocument.
  for (const body of obj.bodies) {
    if (!isPlainObject(body)) return false;
    if ("mass" in body || "mat" in body || "material" in body || "deg" in body || "rx" in body || "ry" in body || "rz" in body) {
      return false;
    }
    if (Array.isArray(body.solids)) {
      for (const s of body.solids) {
        if (isPlainObject(s) && typeof s.kind !== "string") return false;
      }
    }
  }
  return true;
}

export function normalizeMaterialSpec(spec: DeclarativeMaterialSpec, base?: KhrCadVisualStyle): KhrCadVisualStyle {
  const out: KhrCadVisualStyle = base ? { ...base } : {};
  if (typeof spec === "string") {
    out.color = spec;
    return out;
  }
  if (Array.isArray(spec)) {
    if (spec[0] !== undefined) out.color = spec[0];
    if (spec[1] !== undefined) out.roughness = spec[1];
    if (spec[2] !== undefined) out.metalness = spec[2];
    if (spec[3] !== undefined && spec[3] < 1) out.opacity = spec[3];
    return out;
  }
  if (isPlainObject(spec)) {
    if (spec.color !== undefined) out.color = spec.color as string | number;
    if (spec.roughness !== undefined) out.roughness = Number(spec.roughness);
    if (spec.metalness !== undefined) out.metalness = Number(spec.metalness);
    if (spec.opacity !== undefined) out.opacity = Number(spec.opacity);
  }
  return out;
}

function collectRawMaterials(obj: {
  materials?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  palette?: Readonly<Record<string, DeclarativeMaterialSpec>>;
  mats?: Readonly<Record<string, DeclarativeMaterialSpec>>;
}): Record<string, DeclarativeMaterialSpec> {
  return {
    ...(obj.materials ?? {}),
    ...(obj.palette ?? {}),
    ...(obj.mats ?? {}),
  };
}

function normalizeParamEntries(
  raw: Readonly<Record<string, DeclarativeParamSpec>> | readonly DeclarativeParamObjectSpec[] | undefined,
  defaultUnit: CadLengthUnit,
): Map<string, DeclarativeParamObjectSpec & { id: string }> {
  const map = new Map<string, DeclarativeParamObjectSpec & { id: string }>();
  if (!raw) return map;
  if (Array.isArray(raw)) {
    for (const p of raw) {
      if (!p.id) throw new RangeError("Declarative CAD param array entry requires an `id`.");
      map.set(p.id, {
        ...p,
        id: p.id,
        label: p.label ?? p.id,
        unit: p.unit ?? defaultUnit,
      });
    }
    return map;
  }
  for (const [id, spec] of Object.entries(raw)) {
    if (typeof spec === "number") {
      const span = Math.abs(spec) > 0 ? Math.abs(spec) : 1;
      const min = spec >= 0 ? Number((spec * 0.25).toFixed(6)) : Number((spec * 2).toFixed(6));
      const max = spec >= 0 ? Number((spec * 2.5).toFixed(6)) : Number((spec * 0.25).toFixed(6));
      const step = defaultUnit === "mm" ? 1 : Number((span / 50).toFixed(6)) || 0.01;
      map.set(id, { id, label: id, unit: defaultUnit, default: spec, min, max, step });
    } else if (Array.isArray(spec)) {
      const [def, min, max, step, unit] = spec;
      map.set(id, {
        id,
        label: id,
        unit: unit ?? defaultUnit,
        default: def,
        min,
        max,
        ...(step !== undefined ? { step } : {}),
      });
    } else if (isPlainObject(spec)) {
      const p = spec as DeclarativeParamObjectSpec;
      map.set(id, {
        ...p,
        id: p.id ?? id,
        label: p.label ?? p.id ?? id,
        unit: p.unit ?? defaultUnit,
      });
    }
  }
  return map;
}

function eulerDegToQuat(rx = 0, ry = 0, rz = 0): Quat | undefined {
  if (!rx && !ry && !rz) return undefined;
  const e = new THREE.Euler(convertCadValue(rx, "deg", "rad"), convertCadValue(ry, "deg", "rad"), convertCadValue(rz, "deg", "rad"), "XYZ");
  return new THREE.Quaternion().setFromEuler(e).normalize().toArray();
}

function resolveQuat(item: Record<string, unknown>, extraRyDeg = 0): Quat | undefined {
  if (Array.isArray(item.quat) && item.quat.length === 4) {
    return item.quat as Quat;
  }
  const deg = Array.isArray(item.deg)
    ? (item.deg as number[])
    : [Number(item.rx ?? 0), Number(item.ry ?? 0) + extraRyDeg, Number(item.rz ?? 0)];
  return eulerDegToQuat(deg[0] ?? 0, (deg[1] ?? 0) + (Array.isArray(item.deg) ? extraRyDeg : 0), deg[2] ?? 0);
}

// Expression Substitution & Unit Lowering

interface LowerCtx {
  palette?: CadRecipeLibrary["materials"];
  document: KhrCadDocument;
  declaredParams: ReadonlySet<string>;
  staticNums: Readonly<Record<string, number>>;
  stringTokens: Readonly<Record<string, string>>;
  materials: Readonly<Record<string, KhrCadVisualStyle>>;
  env: Readonly<Record<string, number>>;
}

function escapeRegExp(s: string): string {
  return s.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
}

function interpolateString(raw: string, ctx: LowerCtx): string {
  const trimmed = raw.trim();
  if (/^\$[A-Za-z_][A-Za-z0-9_]*$/.test(trimmed)) {
    const key = trimmed.slice(1);
    if (key in ctx.stringTokens) return ctx.stringTokens[key]!;
    if (key in ctx.materials && typeof ctx.materials[key]!.color === "string") {
      return ctx.materials[key]!.color as string;
    }
    if (key in ctx.env) return String(ctx.env[key]);
  }
  return raw.replace(/\$\{([A-Za-z_][A-Za-z0-9_]*)\}/g, (m, key: string) => {
    if (key in ctx.stringTokens) return ctx.stringTokens[key]!;
    if (key in ctx.materials && typeof ctx.materials[key]!.color === "string") {
      return ctx.materials[key]!.color as string;
    }
    if (key in ctx.env) return String(ctx.env[key]);
    return m;
  });
}

function substituteStaticTokensInExpr(val: KhrCadExpr, ctx: LowerCtx): KhrCadExpr {
  if (typeof val === "number") return val;
  if (typeof val === "string") {
    const t = val.trim();
    const direct = t.match(/^(-?)\$([A-Za-z_][A-Za-z0-9_]*)$/);
    if (direct) {
      const sign = direct[1] === "-" ? -1 : 1;
      const key = direct[2]!;
      if (!ctx.declaredParams.has(key) && key in ctx.staticNums) {
        return sign * ctx.staticNums[key]!;
      }
      return t;
    }
    let out = t;
    for (const [k, num] of Object.entries(ctx.staticNums)) {
      if (ctx.declaredParams.has(k)) continue;
      const re = new RegExp(`\\$?\\b${escapeRegExp(k)}\\b`, "g");
      out = out.replace(re, `(${num})`);
    }
    return out;
  }
  if (isPlainObject(val)) {
    if ("expr" in val && typeof val.expr === "string") {
      const sub = substituteStaticTokensInExpr(val.expr, ctx);
      return {...val, expr: String(sub)};
    }
    if ("param" in val && typeof val.param === "string") {
      const key = val.param.startsWith("$") ? val.param.slice(1) : val.param;
      if (!ctx.declaredParams.has(key) && key in ctx.staticNums) {
        return evalCadExpr(val, ctx.staticNums);
      }
      const next: Extract<KhrCadExpr, { param: string }> = { ...val, param: key };
      if (next.Add !== undefined) next.Add = substituteStaticTokensInExpr(next.Add, ctx);
      if (next.Sub !== undefined) next.Sub = substituteStaticTokensInExpr(next.Sub, ctx);
      if (next.Mul !== undefined) next.Mul = substituteStaticTokensInExpr(next.Mul, ctx);
      if (next.Div !== undefined) next.Div = substituteStaticTokensInExpr(next.Div, ctx);
      return next;
    }
  }
  return val;
}

function exprToFormulaString(val: KhrCadExpr): string {
  if (typeof val === "number") return String(val);
  if (typeof val === "string") return val.trim().replace(/^\$([A-Za-z_][A-Za-z0-9_]*)$/, "$1");
  if ("value" in val) return `${val.unit}(${val.value})`;
  if ("expr" in val) return val.unit ? `${val.unit}(${val.expr})` : `(${val.expr})`;
  let s = val.param.replace(/^\$/, "");
  if (val.scale !== undefined) s = `(${s} * ${val.scale})`;
  if (val.offset !== undefined) s = `(${s} + ${val.offset})`;
  if (val.Mul !== undefined) s = `(${s} * (${exprToFormulaString(val.Mul)}))`;
  if (val.Div !== undefined) s = `(${s} / (${exprToFormulaString(val.Div)}))`;
  if (val.Add !== undefined) s = `(${s} + (${exprToFormulaString(val.Add)}))`;
  if (val.Sub !== undefined) s = `(${s} - (${exprToFormulaString(val.Sub)}))`;
  return s;
}

/** Lower a dimensionless/non-length expression (substitutes static tokens, preserves live params). */
function lowerExpr(val: unknown, ctx: LowerCtx): KhrCadExpr {
  return substituteStaticTokensInExpr(val as KhrCadExpr, ctx);
}

// Legacy *Mm fields specify the units of their literals, including offsets.
function millimeters(raw: unknown, ctx: LowerCtx): KhrCadExpr {
  const value = lowerExpr(raw, ctx);
  if (typeof value === "number") return {value, unit: "mm"};
  if (typeof value === "object" && "unit" in value) return value;
  return {expr: exprToFormulaString(value), unit: "mm"};
}

function lowerVec2(v: readonly unknown[], ctx: LowerCtx): KhrCadVec2Expr {
  return [lowerExpr(v[0], ctx), lowerExpr(v[1], ctx)];
}

function lowerVec3(v: readonly unknown[], ctx: LowerCtx): KhrCadVec3Expr {
  return [lowerExpr(v[0], ctx), lowerExpr(v[1], ctx), lowerExpr(v[2], ctx)];
}

function addHalfHeightExpr(y0: KhrCadExpr, h: KhrCadExpr, extra: KhrCadExpr = 0, ctx: LowerCtx): KhrCadExpr {
  const sy0 = substituteStaticTokensInExpr(y0, ctx);
  const sh = substituteStaticTokensInExpr(h, ctx);
  const se = substituteStaticTokensInExpr(extra, ctx);
  if (typeof sy0 === "number" && typeof sh === "number" && typeof se === "number") {
    return sy0 + sh * 0.5 + se;
  }
  const extraPart = se === 0 ? "" : ` + (${exprToFormulaString(se)})`;
  return `(${exprToFormulaString(sy0)}) + (${exprToFormulaString(sh)}) * 0.5${extraPart}`;
}

function resolveAtWithY0(
  item: Record<string, unknown>,
  heightExpr: KhrCadExpr,
  ctx: LowerCtx,
  extraRadiusExpr: KhrCadExpr = 0,
): KhrCadVec3Expr | undefined {
  const hasAt = Array.isArray(item.at);
  const hasY0 = item.y0 !== undefined;
  if (!hasAt && !hasY0) return undefined;
  const rawAt: [unknown, unknown, unknown] = hasAt
    ? [(item.at as unknown[])[0], (item.at as unknown[])[1], (item.at as unknown[])[2]]
    : [0, 0, 0];
  if (hasY0) {
    rawAt[1] = addHalfHeightExpr(item.y0 as KhrCadExpr, heightExpr, extraRadiusExpr, ctx);
  }
  return lowerVec3(rawAt, ctx);
}

function resolveVisualStyle(item: Record<string, unknown>, ctx: LowerCtx): KhrCadVisualStyle {
  const out: KhrCadVisualStyle = {};
  const rawMat = item.material ?? item.mat;
  if (typeof rawMat === "string") {
    const mKey = interpolateString(rawMat, ctx);
    if (mKey.startsWith("#")) {
      out.color = mKey;
    } else {
      const def = ctx.materials[mKey] ?? ctx.palette?.[mKey];
      if (!def) {
        throw new RangeError(`Unknown material "${mKey}" in declarative CAD schema.`);
      }
      Object.assign(out, def);
    }
  }
  if (item.color !== undefined) {
    out.color = typeof item.color === "string" ? interpolateString(item.color, ctx) : (item.color as number);
  }
  if (item.roughness !== undefined) out.roughness = Number(item.roughness);
  if (item.metalness !== undefined) out.metalness = Number(item.metalness);
  if (item.opacity !== undefined) out.opacity = Number(item.opacity);
  return out;
}

function resolveColliderMaterial(item: Record<string, unknown>): KhrCadColliderMaterial | undefined {
  if (isPlainObject(item.colliderMaterial)) {
    return item.colliderMaterial as KhrCadColliderMaterial;
  }
  if (item.friction !== undefined || item.restitution !== undefined) {
    return {
      ...(item.friction !== undefined ? { friction: Number(item.friction) } : {}),
      ...(item.restitution !== undefined ? { restitution: Number(item.restitution) } : {}),
    };
  }
  return undefined;
}

function evalCondition(when: unknown, ctx: LowerCtx): boolean {
  if (when === undefined) return true;
  if (typeof when === "boolean") return when;
  if (typeof when === "number") return when !== 0;
  const sub = substituteStaticTokensInExpr(when as KhrCadExpr, ctx);
  return evalCadMeasurement(ctx.document, sub, "ratio") !== 0;
}

function lowerExtras(value: unknown, ctx: LowerCtx): unknown {
  if (Array.isArray(value)) return value.map((v) => lowerExtras(v, ctx));
  if (isPlainObject(value)) {
    if (Object.hasOwn(value, "$cad") && Object.hasOwn(value, "unit") && Object.keys(value).length === 2) {
      return { $cad: lowerExpr(value.$cad, ctx), unit: value.unit };
    }
    const out: Record<string, unknown> = Object.create(null);
    for (const [k, v] of Object.entries(value)) {
      out[k] = lowerExtras(v, ctx);
    }
    return out;
  }
  return value;
}

// Lowering Solids, Joints, Sockets, Triggers & Bodies

function lowerDeform(raw: unknown, ctx: LowerCtx): KhrCadDeformExpr | undefined {
  if (!isPlainObject(raw)) return undefined;
  const displace = isPlainObject(raw.displace)
    ? {
        amount: lowerExpr(raw.displace.amount, ctx),
        ...(raw.displace.frequency !== undefined ? { frequency: lowerExpr(raw.displace.frequency, ctx) } : {}),
        ...(raw.displace.octaves !== undefined ? { octaves: lowerExpr(raw.displace.octaves, ctx) } : {}),
        ...(raw.displace.seed !== undefined ? { seed: lowerExpr(raw.displace.seed, ctx) } : {}),
      }
    : undefined;
  return {
    ...(raw.twistDeg !== undefined ? { twistDeg: lowerExpr(raw.twistDeg, ctx) } : {}),
    ...(raw.twistAxis !== undefined ? { twistAxis: raw.twistAxis as "x" | "y" | "z" } : {}),
    ...(displace ? { displace } : {}),
  };
}

function lowerSweepSection(sec: unknown, ctx: LowerCtx): KhrCadSweepSectionExpr {
  if (Array.isArray(sec)) {
    const [kind, a, b, c, d] = sec;
    if (kind === "circle") {
      return {
        kind: "circle",
        radius: lowerExpr(a, ctx),
        ...(b !== undefined ? { segments: lowerExpr(b, ctx) } : {}),
      };
    }
    if (kind === "rect") {
      return {
        kind: "rect",
        width: lowerExpr(a, ctx),
        height: lowerExpr(b, ctx),
        ...(c !== undefined ? { cornerRadius: lowerExpr(c, ctx) } : {}),
        ...(d !== undefined ? { cornerSegments: lowerExpr(d, ctx) } : {}),
      };
    }
    if (kind === "super" || kind === "superellipse") {
      return {
        kind: "superellipse",
        width: lowerExpr(a, ctx),
        height: lowerExpr(b, ctx),
        ...(c !== undefined ? { exponent: lowerExpr(c, ctx) } : {}),
        ...(d !== undefined ? { segments: lowerExpr(d, ctx) } : {}),
      };
    }
  }
  if (!isPlainObject(sec)) {
    throw new RangeError(`Unsupported sweep section: ${JSON.stringify(sec)}`);
  }
  if (sec.kind === "circle") {
    const segs = sec.segments ?? sec.segs;
    return {
      kind: "circle",
      radius: lowerExpr(sec.radius ?? sec.r, ctx),
      ...(segs !== undefined ? { segments: lowerExpr(segs, ctx) } : {}),
    };
  }
  if (sec.kind === "rect") {
    return {
      kind: "rect",
      width: lowerExpr(sec.width ?? sec.w, ctx),
      height: lowerExpr(sec.height ?? sec.h, ctx),
      ...(sec.cornerRadius !== undefined ? { cornerRadius: lowerExpr(sec.cornerRadius, ctx) } : {}),
      ...(sec.cornerSegments !== undefined ? { cornerSegments: lowerExpr(sec.cornerSegments, ctx) } : {}),
    };
  }
  if (sec.kind === "superellipse") {
    const segs = sec.segments ?? sec.segs;
    return {
      kind: "superellipse",
      width: lowerExpr(sec.width ?? sec.w, ctx),
      height: lowerExpr(sec.height ?? sec.h, ctx),
      ...(sec.exponent !== undefined ? { exponent: lowerExpr(sec.exponent, ctx) } : {}),
      ...(segs !== undefined ? { segments: lowerExpr(segs, ctx) } : {}),
    };
  }
  if (sec.kind === "polygon") {
    return {
      kind: "polygon",
      points: (sec.points as unknown[][]).map((pt) => lowerVec2(pt, ctx)),
    };
  }
  throw new RangeError(`Unsupported sweep section kind "${String(sec.kind)}".`);
}

function lowerSweepPath(p: unknown, ctx: LowerCtx): KhrCadSweepPathExpr {
  if (Array.isArray(p)) {
    return { kind: "points", points: p.map((pt) => lowerVec3(pt as unknown[], ctx)) };
  }
  if (!isPlainObject(p)) {
    throw new RangeError(`Unsupported sweep path: ${JSON.stringify(p)}`);
  }
  if (Array.isArray(p.spline)) {
    const segs = p.segs ?? p.segments ?? 16;
    return {
      kind: "spline",
      controlPoints: (p.spline as unknown[][]).map((pt) => lowerVec3(pt, ctx)),
      segments: lowerExpr(segs, ctx),
      ...(p.closed !== undefined ? { closed: Boolean(p.closed) } : {}),
    };
  }
  if (p.kind === "points") {
    return {
      kind: "points",
      points: (p.points as unknown[][]).map((pt) => lowerVec3(pt, ctx)),
      ...(p.closed !== undefined ? { closed: Boolean(p.closed) } : {}),
    };
  }
  if (p.kind === "spline") {
    const segs = p.segments ?? p.segs;
    return {
      kind: "spline",
      controlPoints: (p.controlPoints as unknown[][]).map((pt) => lowerVec3(pt, ctx)),
      ...(segs !== undefined ? { segments: lowerExpr(segs, ctx) } : {}),
      ...(p.closed !== undefined ? { closed: Boolean(p.closed) } : {}),
    };
  }
  if (p.kind === "circle") {
    const segs = p.segments ?? p.segs;
    return {
      kind: "circle",
      radius: lowerExpr(p.radius ?? p.r, ctx),
      ...(segs !== undefined ? { segments: lowerExpr(segs, ctx) } : {}),
      ...(p.axis !== undefined ? { axis: p.axis as "x" | "y" | "z" } : {}),
    };
  }
  if (p.kind === "torusKnot") {
    const segs = p.segments ?? p.segs;
    return {
      kind: "torusKnot",
      ...(p.p !== undefined ? { p: lowerExpr(p.p, ctx) } : {}),
      ...(p.q !== undefined ? { q: lowerExpr(p.q, ctx) } : {}),
      majorRadius: lowerExpr(p.majorRadius, ctx),
      minorRadius: lowerExpr(p.minorRadius, ctx),
      ...(segs !== undefined ? { segments: lowerExpr(segs, ctx) } : {}),
    };
  }
  throw new RangeError(`Unsupported sweep path kind "${String(p.kind)}".`);
}

function lowerProfileExpr(profile: Record<string, unknown>, ctx: LowerCtx): SolidProfileExpr {
  switch (profile.kind) {
    case "annulus":
    case "arch":
      return {
        kind: profile.kind,
        diameterM: lowerExpr(profile.diameterM ?? profile.diameter, ctx),
        boreM: lowerExpr(profile.boreM ?? profile.bore, ctx),
        segments: lowerExpr(profile.segments ?? profile.segs ?? 16, ctx),
      };
    case "door":
      return {
        kind: "door",
        widthM: lowerExpr(profile.widthM ?? profile.width, ctx),
        heightM: lowerExpr(profile.heightM ?? profile.height, ctx),
        openingWidthM: lowerExpr(profile.openingWidthM ?? profile.openingWidth, ctx),
        openingHeightM: lowerExpr(profile.openingHeightM ?? profile.openingHeight, ctx),
      };
    case "polygon":
      return {
        kind: "polygon",
        outline: (profile.outline as unknown[][]).map((pt) => lowerVec2(pt, ctx)),
      };
    case "perforated":
      return {
        kind: "perforated",
        outline: (profile.outline as unknown[][]).map((pt) => lowerVec2(pt, ctx)),
        holes: (profile.holes as unknown[][][]).map((hole) => hole.map((pt) => lowerVec2(pt, ctx))),
      };
    case "gear":
      return {
        kind: "gear",
        teeth: lowerExpr(profile.teeth, ctx),
        moduleM: lowerExpr(profile.moduleM ?? profile.module, ctx),
        ...(profile.boreM !== undefined || profile.bore !== undefined
          ? { boreM: lowerExpr(profile.boreM ?? profile.bore, ctx) }
          : {}),
        ...(profile.pressureAngleDeg !== undefined
          ? { pressureAngleDeg: lowerExpr(profile.pressureAngleDeg, ctx) }
          : {}),
      };
    default:
      throw new RangeError(`Unsupported profile kind "${String(profile.kind)}".`);
  }
}

function lowerSolid(s: DeclarativeSolidSpec, ctx: LowerCtx): KhrCadSolid | null {
  if (!evalCondition(s.when, ctx)) return null;

  const style = resolveVisualStyle(s, ctx);
  const colMat = resolveColliderMaterial(s);
  const name = typeof s.name === "string" ? interpolateString(s.name, ctx) : undefined;
  const common = {
    ...(name ? { name } : {}),
    ...style,
    ...(colMat ? { colliderMaterial: colMat } : {}),
  };

  let out: KhrCadSolid;

  if (isPlainObject(s.repeat) || s.kind === "repeat") {
    const r = (isPlainObject(s.repeat) ? s.repeat : s) as Record<string, unknown>;
    const inner = lowerSolid((s.solid ?? r.solid) as DeclarativeSolidSpec, ctx);
    if (!inner) return null;
    const atRaw = r.at ?? s.at;
    out = {
      kind: "repeat",
      ...(name ? { name } : {}),
      mode: r.mode as "linear" | "radial" | "phyllotaxis",
      count: lowerExpr(r.count, ctx),
      ...(Array.isArray(r.step) ? { step: lowerVec3(r.step, ctx) } : {}),
      ...(Array.isArray(r.start) ? { start: lowerVec3(r.start, ctx) } : {}),
      ...(Array.isArray(r.rotateStepDeg) ? { rotateStepDeg: lowerVec3(r.rotateStepDeg, ctx) } : {}),
      ...(r.radius !== undefined || r.r !== undefined ? { radius: lowerExpr(r.radius ?? r.r, ctx) } : {}),
      ...(r.axis !== undefined ? { axis: r.axis as "x" | "y" | "z" } : {}),
      ...(Array.isArray(atRaw) ? { at: lowerVec3(atRaw, ctx) } : {}),
      ...(r.startAngleDeg !== undefined ? { startAngleDeg: lowerExpr(r.startAngleDeg, ctx) } : {}),
      ...(r.sweepAngleDeg !== undefined ? { sweepAngleDeg: lowerExpr(r.sweepAngleDeg, ctx) } : {}),
      ...(r.alignToAngle !== undefined ? { alignToAngle: Boolean(r.alignToAngle) } : {}),
      ...(r.angleDeg !== undefined ? { angleDeg: lowerExpr(r.angleDeg, ctx) } : {}),
      solid: inner,
    };
  } else if (s.kind === "mirror") {
    const inner = lowerSolid(s.solid as DeclarativeSolidSpec, ctx);
    if (!inner) return null;
    return {
      kind: "mirror",
      ...(name ? { name } : {}),
      axis: s.axis as "x" | "y" | "z",
      ...(s.keepOriginal !== undefined ? { keepOriginal: Boolean(s.keepOriginal) } : {}),
      solid: inner,
    };
  } else if (Array.isArray(s.box) || s.kind === "box") {
    const sz = (Array.isArray(s.box) ? s.box : s.size) as unknown[];
    const at = resolveAtWithY0(s, sz[1] as KhrCadExpr, ctx);
    const quat = resolveQuat(s);
    out = {
      kind: "box",
      ...common,
      size: lowerVec3(sz, ctx),
      ...(at ? { at } : {}),
      ...(quat ? { quat } : {}),
      ...(s.collider !== undefined ? { collider: Boolean(s.collider) } : {}),
    };
  } else if (s.sphere !== undefined || s.kind === "sphere") {
    const r = (s.sphere ?? s.radius ?? s.r) as KhrCadExpr;
    const diam: KhrCadExpr = typeof r === "number" ? r * 2 : `(${exprToFormulaString(r)}) * 2`;
    const at = resolveAtWithY0(s, diam, ctx);
    const quat = resolveQuat(s);
    out = {
      kind: "sphere",
      ...common,
      radius: lowerExpr(r, ctx),
      ...(at ? { at } : {}),
      ...(quat ? { quat } : {}),
      ...(s.collider !== undefined ? { collider: Boolean(s.collider) } : {}),
    };
  } else if (Array.isArray(s.cyl) || s.kind === "cylinder") {
    const tup = Array.isArray(s.cyl) ? s.cyl : undefined;
    const rb = (tup ? tup[0] : s.radiusBottom ?? s.radius ?? s.r) as KhrCadExpr;
    const rt = (tup ? (tup.length === 3 ? tup[1] : tup[0]) : s.radiusTop ?? rb) as KhrCadExpr;
    const h = (tup ? (tup.length === 3 ? tup[2] : tup[1]) : s.height ?? s.h) as KhrCadExpr;
    const at = resolveAtWithY0(s, h, ctx);
    const quat = resolveQuat(s);
    out = {
      kind: "cylinder",
      ...common,
      radiusBottom: lowerExpr(rb, ctx),
      radiusTop: lowerExpr(rt, ctx),
      height: lowerExpr(h, ctx),
      ...(at ? { at } : {}),
      ...(quat ? { quat } : {}),
      ...(s.collider !== undefined ? { collider: Boolean(s.collider) } : {}),
    };
  } else if (Array.isArray(s.cap) || s.kind === "capsule") {
    const tup = Array.isArray(s.cap) ? s.cap : undefined;
    const rb = (tup ? tup[0] : s.radiusBottom ?? s.radius ?? s.r) as KhrCadExpr;
    const rt = (tup ? (tup.length === 3 ? tup[1] : tup[0]) : s.radiusTop ?? rb) as KhrCadExpr;
    const h = (tup ? (tup.length === 3 ? tup[2] : tup[1]) : s.height ?? s.h) as KhrCadExpr;
    const at = resolveAtWithY0(s, h, ctx, rb);
    const quat = resolveQuat(s);
    out = {
      kind: "capsule",
      ...common,
      radiusBottom: lowerExpr(rb, ctx),
      radiusTop: lowerExpr(rt, ctx),
      height: lowerExpr(h, ctx),
      ...(at ? { at } : {}),
      ...(quat ? { quat } : {}),
      ...(s.collider !== undefined ? { collider: Boolean(s.collider) } : {}),
    };
  } else if (Array.isArray(s.tub) || s.kind === "hollowBox") {
    const tup = Array.isArray(s.tub) ? s.tub : undefined;
    const sz = (tup ? [tup[0], tup[1], tup[2]] : s.size) as unknown[];
    const wall = (tup ? tup[3] : s.thickness ?? s.wall) as KhrCadExpr;
    const at = resolveAtWithY0(s, sz[1] as KhrCadExpr, ctx);
    const quat = resolveQuat(s);
    const open = (typeof s.open === "string" ? interpolateString(s.open, ctx) : "+y") as FaceDir;
    out = {
      kind: "hollowBox",
      ...common,
      size: lowerVec3(sz, ctx),
      thickness: lowerExpr(wall, ctx),
      open,
      ...(at ? { at } : {}),
      ...(quat ? { quat } : {}),
      ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
    };
  } else if (s.kind === "panel") {
    out = {
      kind: "panel",
      ...common,
      surface: interpolateString(String(s.surface), ctx),
      tag: interpolateString(String(s.tag), ctx),
      thickness: lowerExpr(s.thickness, ctx),
      ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
    };
  } else if (
    Array.isArray(s.annulus) ||
    Array.isArray(s.arch) ||
    Array.isArray(s.gear) ||
    Array.isArray(s.poly) ||
    Array.isArray(s.sidePoly) ||
    s.kind === "profile"
  ) {
    const deform = lowerDeform(s.deform, ctx);
    if (Array.isArray(s.annulus)) {
      const [diam, bore, depth, segs = 16] = s.annulus;
      const at = resolveAtWithY0(s, depth as KhrCadExpr, ctx);
      const quat = resolveQuat(s);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(depth, ctx),
        profile: {
          kind: "annulus",
          diameterM: lowerExpr(diam, ctx),
          boreM: lowerExpr(bore, ctx),
          segments: lowerExpr(segs, ctx),
        },
        ...(at ? { at } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    } else if (Array.isArray(s.arch)) {
      const [diam, bore, depth, segs = 16] = s.arch;
      const quat = resolveQuat(s);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(depth, ctx),
        profile: {
          kind: "arch",
          diameterM: lowerExpr(diam, ctx),
          boreM: lowerExpr(bore, ctx),
          segments: lowerExpr(segs, ctx),
        },
        ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    } else if (Array.isArray(s.gear)) {
      const [teeth, modVal, depth, boreVal = 0] = s.gear;
      const quat = resolveQuat(s);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(depth, ctx),
        profile: {
          kind: "gear",
          teeth: lowerExpr(teeth, ctx),
          moduleM: lowerExpr(modVal, ctx),
          boreM: lowerExpr(boreVal, ctx),
        },
        ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    } else if (Array.isArray(s.sidePoly)) {
      const quat = resolveQuat(s, -90);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(s.width ?? s.depth, ctx),
        profile: {
          kind: "polygon",
          outline: (s.sidePoly as unknown[][]).map((pt) => lowerVec2(pt, ctx)),
        },
        ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    } else if (Array.isArray(s.poly)) {
      const quat = resolveQuat(s);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(s.depth, ctx),
        profile: {
          kind: "polygon",
          outline: (s.poly as unknown[][]).map((pt) => lowerVec2(pt, ctx)),
        },
        ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    } else {
      const quat = resolveQuat(s);
      out = {
        kind: "profile",
        ...common,
        depth: lowerExpr(s.depth, ctx),
        profile: lowerProfileExpr(s.profile as Record<string, unknown>, ctx),
        ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
        ...(deform ? { deform } : {}),
      };
    }
  } else if (Array.isArray(s.loft) || s.kind === "loft") {
    const rings = s.loft ?? s.rings;
    if (!Array.isArray(rings)) throw new RangeError("Loft requires section rings");
    const mode = s.colliderMode;
    if (mode !== undefined && mode !== "convexHull" && mode !== "trimesh") {
      throw new RangeError("Loft colliderMode must be convexHull or trimesh");
    }
    const quat = resolveQuat(s);
    const deform = lowerDeform(s.deform, ctx);
    out = {
      kind: "loft",
      ...common,
      rings: rings.map((ring) => {
        if (!Array.isArray(ring)) throw new RangeError("Loft section must be an array");
        return ring.map((point) => {
          if (!Array.isArray(point) || point.length !== 3) throw new RangeError("Expected a 3D loft point");
          return lowerVec3(point, ctx);
        });
      }),
      ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
      ...(quat ? { quat } : {}),
      ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
      ...(deform ? { deform } : {}),
      ...(mode ? { colliderMode: mode } : {}),
    };
  } else if (Array.isArray(s.revolve) || s.kind === "revolve") {
    const pts = (Array.isArray(s.revolve) ? s.revolve : s.profile) as unknown[][];
    const quat = resolveQuat(s);
    const deform = lowerDeform(s.deform, ctx);
    const segs = s.segs ?? s.segments ?? 16;
    out = {
      kind: "revolve",
      ...common,
      profile: pts.map((pt) => lowerVec2(pt, ctx)),
      segments: lowerExpr(segs, ctx),
      ...(s.angleDeg !== undefined ? { angleDeg: lowerExpr(s.angleDeg, ctx) } : {}),
      ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
      ...(quat ? { quat } : {}),
      ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
      ...(deform ? { deform } : {}),
      ...(s.colliderMode !== undefined ? { colliderMode: s.colliderMode as SolidMeshColliderMode } : {}),
    };
  } else if (isPlainObject(s.sweep) || s.kind === "sweep") {
    const sw = (isPlainObject(s.sweep) ? s.sweep : s) as Record<string, unknown>;
    const quat = resolveQuat(s);
    const deform = lowerDeform(s.deform, ctx);
    const frame = (sw.frame ?? s.frame) as SweepFrameMode | undefined;
    const twistDeg = sw.twistDeg ?? s.twistDeg;
    const closed = sw.closed ?? s.closed;
    out = {
      kind: "sweep",
      ...common,
      section: lowerSweepSection(sw.sec ?? sw.section, ctx),
      path: lowerSweepPath(sw.path, ctx),
      ...(frame ? { frame } : {}),
      ...(twistDeg !== undefined ? { twistDeg: lowerExpr(twistDeg, ctx) } : {}),
      ...(closed !== undefined ? { closed: Boolean(closed) } : {}),
      ...(Array.isArray(s.at) ? { at: lowerVec3(s.at, ctx) } : {}),
      ...(quat ? { quat } : {}),
      ...(s.density !== undefined ? { density: lowerExpr(s.density, ctx) } : {}),
      ...(deform ? { deform } : {}),
      ...(s.colliderMode !== undefined ? { colliderMode: s.colliderMode as SolidMeshColliderMode } : {}),
    };
  } else {
    throw new RangeError(`Unsupported declarative solid spec: ${JSON.stringify(s)}`);
  }

  if ((out.kind === "box" || out.kind === "cylinder") && s.borderRadius !== undefined) {
    out.borderRadius = lowerExpr(s.borderRadius, ctx);
  }
  if (out.kind === "sphere" || out.kind === "cylinder" || out.kind === "capsule") {
    if (s.segments !== undefined) out.segments = Number(s.segments);
    if (out.kind !== "cylinder" && s.capSegments !== undefined) out.capSegments = Number(s.capSegments);
  }
  if (s.mirror !== undefined) {
    const axes = (Array.isArray(s.mirror) ? s.mirror : [s.mirror]) as ("x" | "y" | "z")[];
    for (const axis of axes) {
      out = { kind: "mirror", axis, keepOriginal: true, solid: out };
    }
  }
  return out;
}

function lowerJoint(j: DeclarativeJointSpec | undefined, ctx: LowerCtx): KhrCadJointSpec | undefined {
  if (!j) return undefined;
  const kind = (j.kind ?? "revolute") as KhrCadJointSpec["kind"];
  let anchor: KhrCadJointAnchor | undefined;
  if (Array.isArray(j.seam)) {
    const [body, part, edge, towards] = j.seam as [string, string | undefined, [FaceDir, FaceDir], FaceDir | undefined];
    anchor = {
      on: { body, ...(part ? { part } : {}), edge },
      ...(towards ? { towards } : {}),
    };
  } else if (Array.isArray(j.pivot)) {
    anchor = {
      worldPivot: lowerVec3(j.pivot, ctx),
      worldAxis: (j.axis as Vec3 | undefined) ?? [1, 0, 0],
    };
  } else if (isPlainObject(j.anchor)) {
    if ("worldPivot" in j.anchor && Array.isArray(j.anchor.worldPivot)) {
      anchor = {
        worldPivot: lowerVec3(j.anchor.worldPivot, ctx),
        worldAxis: (j.anchor.worldAxis as Vec3 | undefined) ?? [1, 0, 0],
      };
    } else {
      anchor = j.anchor as unknown as KhrCadJointAnchor;
    }
  }

  let drive: KhrCadJointDriveDoc | undefined;
  if (isPlainObject(j.drive)) {
    const d = j.drive;
    if (d.posMm !== undefined && (kind !== "prismatic" || d.positionTarget !== undefined)) {
      throw new RangeError("posMm requires a single prismatic target");
    }

    const posTarget =
      d.posMm !== undefined
        ? millimeters(d.posMm, ctx)
        : d.positionTarget !== undefined ? lowerExpr(d.positionTarget, ctx) : undefined;
    const velRaw = d.vel ?? d.velocityTarget;
    const velTarget =
      velRaw !== undefined ? lowerExpr(velRaw, ctx) : undefined;
    const posDeg = d.posDeg ?? d.positionTargetDeg;
    const stiffness = d.k ?? d.stiffness;
    const damping = d.c ?? d.damping;
    const maxForce = d.maxF ?? d.maxForce;
    drive = {
      mode: (d.mode as "force" | "acceleration" | undefined) ?? "acceleration",
      ...(posDeg !== undefined ? { positionTargetDeg: lowerExpr(posDeg, ctx) } : {}),
      ...(posTarget !== undefined ? { positionTarget: posTarget } : {}),
      ...(velTarget !== undefined ? { velocityTarget: velTarget } : {}),
      ...(stiffness !== undefined ? { stiffness: lowerExpr(stiffness, ctx) } : {}),
      ...(damping !== undefined ? { damping: lowerExpr(damping, ctx) } : {}),
      ...(maxForce !== undefined ? { maxForce: lowerExpr(maxForce, ctx) } : {}),
    };
  }

  let breakaway: KhrCadBreakawaySpec | undefined;
  if (isPlainObject(j.breakaway)) {
    const b = j.breakaway;
    const maxF = b.forceN ?? b.maxForceN;
    const maxT = b.torqueNm ?? b.maxTorqueNm;
    breakaway = {
      ...(maxF !== undefined ? { maxForceN: lowerExpr(maxF, ctx) } : {}),
      ...(maxT !== undefined ? { maxTorqueNm: lowerExpr(maxT, ctx) } : {}),
    };
  }

  let range: [KhrCadExpr, KhrCadExpr] | null | undefined;
  if (j.rangeMm !== undefined) {
    if (kind !== "prismatic" || j.range !== undefined) throw new RangeError("rangeMm requires a single prismatic range");
    range =
      j.rangeMm === null
        ? null
        : [
            millimeters((j.rangeMm as unknown[])[0], ctx),
            millimeters((j.rangeMm as unknown[])[1], ctx),
          ];
  } else if (j.range !== undefined) {
    if (j.range === null) {
      range = null;
    } else {
      const r = j.range as [unknown, unknown];
      range = [lowerExpr(r[0], ctx), lowerExpr(r[1], ctx)];
    }
  }

  const rangeDeg =
    j.rangeDeg === null
      ? null
      : Array.isArray(j.rangeDeg)
        ? ([lowerExpr(j.rangeDeg[0], ctx), lowerExpr(j.rangeDeg[1], ctx)] as [KhrCadExpr, KhrCadExpr])
        : undefined;

  const enableCollision = j.collide ?? j.enableCollision;
  const latchTorqueNm = j.latchNm ?? j.latchTorqueNm;
  const latchForceN = j.latchN ?? j.latchForceN;

  return {
    parent: interpolateString(String(j.parent), ctx),
    kind,
    ...(anchor ? { anchor } : {}),
    ...(rangeDeg !== undefined ? { rangeDeg } : {}),
    ...(range !== undefined ? { range } : {}),
    ...(enableCollision !== undefined ? { enableCollision: Boolean(enableCollision) } : {}),
    ...(latchTorqueNm !== undefined ? { latchTorqueNm: lowerExpr(latchTorqueNm, ctx) } : {}),
    ...(latchForceN !== undefined ? { latchForceN: lowerExpr(latchForceN, ctx) } : {}),
    ...(j.latchStiffness !== undefined ? { latchStiffness: lowerExpr(j.latchStiffness, ctx) } : {}),
    ...(j.damping !== undefined ? { damping: lowerExpr(j.damping, ctx) } : {}),
    ...(drive ? { drive } : {}),
    ...(breakaway ? { breakaway } : {}),
  };
}

function lowerSockets(
  sockets: readonly DeclarativeSocketSpec[] | Readonly<Record<string, KhrCadVec3Expr | DeclarativeSocketSpec>> | undefined,
  ctx: LowerCtx,
): KhrCadSocketSpec[] | undefined {
  if (!sockets) return undefined;
  if (Array.isArray(sockets)) {
    return sockets.map((sk) => {
      const quat = resolveQuat(sk);
      return {
        id: interpolateString(String(sk.id), ctx),
        ...(Array.isArray(sk.at) ? { at: lowerVec3(sk.at, ctx) } : {}),
        ...(quat ? { quat } : {}),
        ...(isPlainObject(sk.extras) ? { extras: lowerExtras(sk.extras, ctx) as Record<string, unknown> } : {}),
      };
    });
  }
  return Object.entries(sockets).map(([id, val]) => {
    const cleanId = interpolateString(id, ctx);
    if (Array.isArray(val)) return { id: cleanId, at: lowerVec3(val, ctx) };
    const sk = val as DeclarativeSocketSpec;
    const quat = resolveQuat(sk);
    return {
      id: cleanId,
      ...(Array.isArray(sk.at) ? { at: lowerVec3(sk.at, ctx) } : {}),
      ...(quat ? { quat } : {}),
      ...(isPlainObject(sk.extras) ? { extras: lowerExtras(sk.extras, ctx) as Record<string, unknown> } : {}),
    };
  });
}

function lowerTriggers(
  triggers: readonly DeclarativeTriggerSpec[] | undefined,
  ctx: LowerCtx,
): KhrCadTriggerSpec[] | undefined {
  if (!triggers || triggers.length === 0) return undefined;
  return triggers.map((tr) => {
    const rawShape = tr.shape as Record<string, unknown>;
    let shape: KhrCadTriggerSpec["shape"];
    if (rawShape.kind === "box") {
      shape = { kind: "box", size: lowerVec3(rawShape.size as unknown[], ctx) };
    } else if (rawShape.kind === "sphere") {
      shape = { kind: "sphere", radius: lowerExpr(rawShape.radius ?? rawShape.r, ctx) };
    } else if (rawShape.kind === "cylinder" || rawShape.kind === "capsule") {
      const rb = rawShape.radiusBottom ?? rawShape.radius ?? rawShape.r;
      const rt = rawShape.radiusTop ?? rb;
      shape = {
        kind: rawShape.kind,
        height: lowerExpr(rawShape.height ?? rawShape.h, ctx),
        radiusBottom: lowerExpr(rb, ctx),
        radiusTop: lowerExpr(rt, ctx),
      };
    } else {
      throw new RangeError(`Unsupported trigger shape kind "${String(rawShape.kind)}".`);
    }
    if ((shape.kind === "box" || shape.kind === "cylinder") && rawShape.borderRadius !== undefined) {
      shape.borderRadius = lowerExpr(rawShape.borderRadius, ctx);
    }
    const quat = resolveQuat(tr);
    return {
      id: interpolateString(String(tr.id), ctx),
      shape,
      ...(Array.isArray(tr.at) ? { at: lowerVec3(tr.at, ctx) } : {}),
      ...(quat ? { quat } : {}),
      ...(Array.isArray(tr.collisionSystems) ? { collisionSystems: tr.collisionSystems as string[] } : {}),
      ...(Array.isArray(tr.collideWithSystems) ? { collideWithSystems: tr.collideWithSystems as string[] } : {}),
      ...(Array.isArray(tr.notCollideWithSystems) ? { notCollideWithSystems: tr.notCollideWithSystems as string[] } : {}),
      ...(isPlainObject(tr.extras) ? { extras: lowerExtras(tr.extras, ctx) as Record<string, unknown> } : {}),
    };
  });
}

function lowerSurfaces(
  surfaces: Readonly<Record<string, KhrCadSurfaceSpec>> | undefined,
  ctx: LowerCtx,
): Record<string, KhrCadSurfaceSpec> | undefined {
  if (!surfaces) return undefined;
  const out: Record<string, KhrCadSurfaceSpec> = {};
  for (const [key, surf] of Object.entries(surfaces)) {
    out[key] = {
      ...surf,
      positions: surf.positions.map((pos) => lowerVec3(pos, ctx)),
    };
  }
  return out;
}

function lowerBody(b: DeclarativeBodySpec, ctx: LowerCtx): KhrCadBodySpec | null {
  if (!evalCondition(b.when, ctx)) return null;
  const raw = b as unknown as Record<string, unknown>;
  const style = resolveVisualStyle(raw, ctx);
  const colMat = resolveColliderMaterial(raw);
  const quat = resolveQuat(raw);
  let motion = b.motion;
  if (b.mass !== undefined) {
    motion = { ...(isPlainObject(b.motion) ? b.motion : {}), mass: lowerExpr(b.mass, ctx) };
  }
  const solids: KhrCadSolid[] = [];
  for (const s of b.solids ?? []) {
    const lowered = lowerSolid(s, ctx);
    if (lowered) solids.push(lowered);
  }
  const sockets = lowerSockets(b.sockets, ctx);
  const triggers = lowerTriggers(b.triggers, ctx);
  const joint = lowerJoint(b.joint, ctx);
  return {
    id: interpolateString(b.id, ctx),
    ...(Array.isArray(b.at) ? { at: lowerVec3(b.at, ctx) } : {}),
    ...(quat ? { quat } : {}),
    ...(motion !== undefined ? { motion } : {}),
    ...(b.density !== undefined ? { density: lowerExpr(b.density, ctx) } : {}),
    ...style,
    ...(colMat ? { colliderMaterial: colMat } : {}),
    solids,
    ...(sockets && sockets.length > 0 ? { sockets } : {}),
    ...(triggers && triggers.length > 0 ? { triggers } : {}),
    ...(joint ? { joint } : {}),
    ...(isPlainObject(b.extras) ? { extras: lowerExtras(b.extras, ctx) as Record<string, unknown> } : {}),
  };
}

// Declarative Schema Resolver (Aliases, `extends`, Merging, Lowering)

function getArchetypeMap(schema: DeclarativeCadSchema): Record<string, DeclarativeArchetypeSpec> {
  return {
    ...(schema.templates ?? {}),
    ...(schema.archetypes ?? {}),
  };
}

function applyAliases(
  recipe: Record<string, unknown>,
  aliases: Readonly<Record<string, string>> | undefined,
): Record<string, unknown> {
  if (!aliases) return { ...recipe };
  const out: Record<string, unknown> = Object.create(null);
  for (const [k, v] of Object.entries(recipe)) {
    const canonical = aliases[k] ?? k;
    if (canonical === "params" && isPlainObject(v)) {
      const remapped: Record<string, unknown> = {};
      for (const [pk, pv] of Object.entries(v)) {
        remapped[aliases[pk] ?? pk] = pv;
      }
      out.params = { ...(isPlainObject(out.params) ? (out.params as Record<string, unknown>) : {}), ...remapped };
    } else if ((canonical === "materials" || canonical === "palette" || canonical === "mats") && isPlainObject(v)) {
      const remapped: Record<string, unknown> = {};
      for (const [mk, mv] of Object.entries(v)) {
        remapped[aliases[mk] ?? mk] = mv;
      }
      out[canonical] = { ...(isPlainObject(out[canonical]) ? (out[canonical] as Record<string, unknown>) : {}), ...remapped };
    } else {
      out[canonical] = v;
    }
  }
  return out;
}

function mergeById<T extends { id: string }>(
  base: readonly T[] | undefined,
  over: readonly T[] | undefined,
): T[] {
  const out: T[] = base ? [...base] : [];
  if (!over) return out;
  for (const item of over) {
    const idx = out.findIndex((existing) => existing.id === item.id);
    if (idx >= 0) out[idx] = item;
    else out.push(item);
  }
  return out;
}

function resolveArchetypeChain(
  schema: DeclarativeCadSchema,
  archetypeName: string,
  library: CadRecipeLibrary,
  visited = new Set<string>(),
): {
  baseBuiltinSlug?: string;
  units: CadLengthUnit;
  name?: string;
  params: Map<string, DeclarativeParamObjectSpec & { id: string }>;
  constants: Record<string, number | string | boolean>;
  materials: Record<string, KhrCadVisualStyle>;
  surfaces?: Record<string, KhrCadSurfaceSpec>;
  bodies: DeclarativeBodySpec[];
  sockets?: DeclarativeArchetypeSpec["sockets"];
  triggers?: DeclarativeTriggerSpec[];
  extras?: Record<string, unknown>;
} {
  const map = getArchetypeMap(schema);
  const directKey =
    Object.hasOwn(map, archetypeName)
      ? archetypeName
      : Object.keys(map).find((k) => k.toLowerCase() === archetypeName.toLowerCase());

  if (!directKey) {
    throw new RangeError(
      `Unknown archetype "${archetypeName}" in schema "${schema.name}". Available: ${Object.keys(map).join(", ") || "(none)"}.`,
    );
  }
  if (visited.has(directKey)) {
    throw new RangeError(`Circular archetype inheritance detected at "${directKey}" in schema "${schema.name}".`);
  }
  visited.add(directKey);

  const spec = map[directKey]!;
  let baseBuiltinSlug: string | undefined;
  let units: CadLengthUnit = schema.units ?? "m";
  let name: string | undefined = spec.name;
  let params = normalizeParamEntries(schema.params, units);
  let constants: Record<string, number | string | boolean> = { ...(schema.constants ?? {}) };
  let materials: Record<string, KhrCadVisualStyle> = {};
  for (const [k, v] of Object.entries(collectRawMaterials(schema))) {
    materials[k] = normalizeMaterialSpec(v);
  }
  let surfaces: Record<string, KhrCadSurfaceSpec> | undefined = schema.surfaces ? { ...schema.surfaces } : undefined;
  let bodies: DeclarativeBodySpec[] = schema.bodies ? [...schema.bodies] : [];
  let sockets = schema.sockets;
  let triggers: DeclarativeTriggerSpec[] | undefined = schema.triggers ? [...schema.triggers] : undefined;
  let extras: Record<string, unknown> | undefined = schema.extras ? { ...schema.extras } : undefined;

  if (spec.extends) {
    const extKey =
      Object.hasOwn(map, spec.extends)
        ? spec.extends
        : Object.keys(map).find((k) => k.toLowerCase() === spec.extends!.toLowerCase());
    if (extKey) {
      const parent = resolveArchetypeChain(schema, extKey, library, visited);
      baseBuiltinSlug = parent.baseBuiltinSlug;
      units = parent.units;
      name = spec.name ?? parent.name;
      params = new Map(parent.params);
      constants = { ...parent.constants };
      materials = { ...parent.materials };
      surfaces = parent.surfaces ? { ...parent.surfaces } : undefined;
      bodies = [...parent.bodies];
      sockets = parent.sockets;
      triggers = parent.triggers ? [...parent.triggers] : undefined;
      extras = parent.extras ? { ...parent.extras } : undefined;
    } else {
      const builtin = library.resolve?.(spec.extends);
      if (!builtin) {
        throw new RangeError(`Archetype "${directKey}" extends unknown archetype "${spec.extends}".`);
      }
      baseBuiltinSlug = builtin.slug;
    }
  }

  if (spec.units && spec.units !== units && (bodies.length || surfaces || sockets || triggers)) {
    throw new RangeError("Inherited geometry must keep its declared length unit");
  }
  if (spec.units !== undefined) units = spec.units;
  for (const [id, p] of normalizeParamEntries(spec.params, units)) {
    const prev = params.get(id);
    params.set(
      id,
      prev
        ? {
            ...prev,
            ...p,
            label: p.label && p.label !== p.id ? p.label : prev.label ?? p.id,
            handle: p.handle ?? prev.handle,
          }
        : p,
    );
  }
  if (spec.constants) {
    constants = { ...constants, ...spec.constants };
  }
  for (const [k, v] of Object.entries(collectRawMaterials(spec))) {
    materials[k] = normalizeMaterialSpec(v, materials[k]);
  }
  if (spec.surfaces) {
    surfaces = { ...(surfaces ?? {}), ...spec.surfaces };
  }
  if (spec.bodies) {
    bodies = mergeById(bodies, spec.bodies);
  }
  if (spec.sockets !== undefined) {
    sockets = spec.sockets;
  }
  if (spec.triggers) {
    triggers = mergeById(triggers as Array<{ id: string }>, spec.triggers as Array<{ id: string }>);
  }
  if (spec.extras) {
    extras = { ...(extras ?? {}), ...spec.extras };
  }

  return { baseBuiltinSlug, units, name, params, constants, materials, surfaces, bodies, sockets, triggers, extras };
}

/** Parse and validate a declarative CAD schema from JSON/YAML text or an object. */
export function parseDeclarativeSchema(input: string | DeclarativeCadSchema): DeclarativeCadSchema {
  const raw = typeof input === "string" ? parseCadData(input) : (input as unknown as Record<string, unknown>);
  const name = typeof raw.name === "string" && raw.name.trim() ? raw.name.trim() : undefined;
  const hasArchetypes = isPlainObject(raw.archetypes) || isPlainObject(raw.templates);
  const hasBodies = Array.isArray(raw.bodies);
  if (!name) {
    throw new RangeError("Declarative CAD schema requires a non-empty `name`.");
  }
  if (!hasArchetypes && !hasBodies) {
    throw new RangeError(
      `Declarative CAD schema "${name}" must define \`archetypes\` / \`templates\` or top-level \`bodies\`.`,
    );
  }
  if (raw.units !== undefined) {
    cadLengthFactor(raw.units as CadLengthUnit);
  }
  return raw as unknown as DeclarativeCadSchema;
}

/** List archetype names declared inside a declarative schema (or `[]` for single-archetype schemas). */
export function listSchemaArchetypes(schema: string | DeclarativeCadSchema): string[] {
  const parsed = typeof schema === "string" ? parseDeclarativeSchema(schema) : schema;
  return Object.keys(getArchetypeMap(parsed));
}

export const RESERVED_RECIPE_KEYS = new Set([
  "archetype",
  "template",
  "name",
  "units",
  "params",
  "materials",
  "palette",
  "mats",
  "constants",
  "bodies",
  "sockets",
  "triggers",
  "extras",
]);

export function checkRecipeUnits(recipe: Record<string, unknown>, units: CadLengthUnit = "m") {
  cadLengthFactor(units);
  if (recipe.units !== undefined && recipe.units !== units) {
    throw new RangeError("Recipe units conflict with the schema. Supply explicit parameter units instead.");
  }
}


type Parameter = Pick<KhrCadParam, "id" | "default" | "min" | "max" | "expression" | "displayUnit"> & {unit?: CadParamUnit};

/** Resolve a whole dependency graph before assigning editable numeric defaults. */
export function applyCadRecipeParams<T extends Parameter>(
  params: readonly T[], inputs: Readonly<Record<string, unknown>>, units: CadLengthUnit = "m",
): T[] {
  const fields = Object.fromEntries(params.map(p => [
    p.id, { unit: p.unit ?? units, input: (Object.hasOwn(inputs, p.id) ? inputs[p.id] : p.expression ?? p.default) as KhrCadExpr },
  ]));
  if (Object.keys(fields).length !== params.length) throw new RangeError("Duplicate CAD parameter");
  let values: Record<string, number>;
  try {
    values = resolveCadMeasurements(fields);
  } catch (cause) {
    if (!(cause instanceof RangeError)) throw cause;
    throw new RangeError(`Invalid override or derived parameter: ${cause.message}`, { cause });
  }
  return params.map(p => {
    const input = fields[p.id]!.input;
    const value = values[p.id]!;
    if (!Object.hasOwn(inputs, p.id) && p.expression === undefined) return p;
    const next = { ...p, default: value, min: Math.min(p.min, value), max: Math.max(p.max, value) };
    if (typeof input === "number") delete next.expression;
    else if (typeof input === "object" && "value" in input) {
      delete next.expression;
      next.displayUnit = input.unit;
    } else next.expression = input;
    return next;
  });
}

export function lowerDeclarative(
  schema: DeclarativeCadSchema,
  rawRecipe: Record<string, unknown>,
  fallbackArchetype?: string,
  library: CadRecipeLibrary = {},
): LoweredSchemaResult {
  const recipe = applyAliases(rawRecipe, schema.aliases);
  const archMap = getArchetypeMap(schema);
  const archKeys = Object.keys(archMap);

  let selectedArchetype: string | undefined;
  let resolved: ReturnType<typeof resolveArchetypeChain>;

  if (archKeys.length > 0) {
    const requested =
      (typeof recipe.archetype === "string" && recipe.archetype.trim()) ||
      (typeof recipe.template === "string" && recipe.template.trim()) ||
      fallbackArchetype ||
      schema.defaultArchetype ||
      archKeys[0]!;
    selectedArchetype =
      Object.hasOwn(archMap, requested)
        ? requested
        : archKeys.find((k) => k.toLowerCase() === requested.toLowerCase()) ?? requested;
    resolved = resolveArchetypeChain(schema, selectedArchetype, library);
  } else {
    const units: CadLengthUnit = schema.units ?? (recipe.units as CadLengthUnit | undefined) ?? "m";
    const materials: Record<string, KhrCadVisualStyle> = {};
    for (const [k, v] of Object.entries(collectRawMaterials(schema))) {
      materials[k] = normalizeMaterialSpec(v);
    }
    resolved = {
      units,
      name: schema.name,
      params: normalizeParamEntries(schema.params, units),
      constants: { ...(schema.constants ?? {}) },
      materials,
      surfaces: schema.surfaces ? { ...schema.surfaces } : undefined,
      bodies: schema.bodies ? [...schema.bodies] : [],
      sockets: schema.sockets,
      triggers: schema.triggers ? [...schema.triggers] : undefined,
      extras: schema.extras ? { ...schema.extras } : undefined,
    };
  }

  const units = resolved.units;
  checkRecipeUnits(recipe, units);

  // Merge materials / palette from recipe (`materials`, `palette`, `mats`, plus top-level overrides matching material keys).
  const materials: Record<string, KhrCadVisualStyle> = { ...resolved.materials };
  for (const [k, v] of Object.entries(
    collectRawMaterials({
      materials: isPlainObject(recipe.materials) ? (recipe.materials as Record<string, DeclarativeMaterialSpec>) : undefined,
      palette: isPlainObject(recipe.palette) ? (recipe.palette as Record<string, DeclarativeMaterialSpec>) : undefined,
      mats: isPlainObject(recipe.mats) ? (recipe.mats as Record<string, DeclarativeMaterialSpec>) : undefined,
    }),
  )) {
    materials[k] = normalizeMaterialSpec(v, materials[k]);
  }

  const stringTokens: Record<string, string> = {};
  const staticNums: Record<string, number> = {};
  if (selectedArchetype) stringTokens.archetype = selectedArchetype;

  for (const [k, v] of Object.entries(resolved.constants)) {
    if (typeof v === "number") staticNums[k] = v;
    else if (typeof v === "boolean") staticNums[k] = v ? 1 : 0;
    else if (typeof v === "string") stringTokens[k] = v;
  }
  if (isPlainObject(recipe.constants)) {
    for (const [k, v] of Object.entries(recipe.constants)) {
      if (typeof v === "number") staticNums[k] = v;
      else if (typeof v === "boolean") staticNums[k] = v ? 1 : 0;
      else if (typeof v === "string") stringTokens[k] = v;
    }
  }

  // Merge parameter overrides from `recipe.params` and concise top-level recipe keys.
  const paramMap = new Map(resolved.params);
  const overrides: Record<string, unknown> = Object.create(null);
  const applyParamOverride = (key: string, val: unknown) => {
    const existing = paramMap.get(key);
    if (!existing) return false;
    overrides[key] = val;
    return true;
  };

  if (isPlainObject(recipe.params)) {
    for (const [k, v] of Object.entries(recipe.params)) {
      if (!applyParamOverride(k, v)) {
        if (typeof v === "number") staticNums[k] = v;
        else if (typeof v === "boolean") staticNums[k] = v ? 1 : 0;
        else if (typeof v === "string") stringTokens[k] = v;
      }
    }
  }

  for (const [k, v] of Object.entries(recipe)) {
    if (RESERVED_RECIPE_KEYS.has(k)) continue;
    if (applyParamOverride(k, v)) continue;
    if (k in materials && (typeof v === "string" || Array.isArray(v) || isPlainObject(v))) {
      materials[k] = normalizeMaterialSpec(v as DeclarativeMaterialSpec, materials[k]);
      if (typeof v === "string") stringTokens[k] = v;
      continue;
    }
    if (typeof v === "number") {
      staticNums[k] = v;
    } else if (typeof v === "boolean") {
      staticNums[k] = v ? 1 : 0;
    } else if (typeof v === "string") {
      stringTokens[k] = v;
    }
  }

  // Resolve any `$token` color references inside materials themselves.
  for (const [k, style] of Object.entries(materials)) {
    if (typeof style.color === "string" && style.color.startsWith("$")) {
      const refKey = style.color.slice(1);
      if (refKey in stringTokens) {
        materials[k] = { ...style, color: stringTokens[refKey]! };
      }
    }
  }

  for (const p of applyCadRecipeParams([...paramMap.values()], overrides, units)) paramMap.set(p.id, p);
  const declaredParams = new Set(paramMap.keys());
  const env: Record<string, number> = { ...staticNums };
  for (const [id, p] of paramMap) {
    env[id] = p.default;
  }

  const docNameRaw =
    (typeof recipe.name === "string" && recipe.name.trim()) ||
    resolved.name ||
    (selectedArchetype ? `${schema.name.replace(/[^A-Za-z0-9_]+/g, "_")}_${selectedArchetype}` : schema.name);
  stringTokens.name = docNameRaw;

  const ctx: LowerCtx = {
    palette: library.materials,
    document: {name: docNameRaw, units, bodies: [], params: Array.from(paramMap.values()) as KhrCadParam[]},
    declaredParams,
    staticNums,
    stringTokens,
    materials,
    env,
  };

  // Keep display values and authored tangents intact for KHR3.
  const loweredParams: KhrCadParam[] = Array.from(paramMap.values()).map((p) => ({
    id: p.id,
    label: p.label ?? p.id,
    unit: (p.unit ?? units) as CadParamUnit,
    default: p.default,
    ...(p.expression !== undefined ? { expression: p.expression } : {}),
    ...(p.displayUnit ? { displayUnit: p.displayUnit } : {}),
    min: p.min,
    max: p.max,
    ...(p.step !== undefined ? { step: p.step } : {}),
    ...(p.handle
      ? {
          handle: {
            ...(p.handle.frame ? { frame: p.handle.frame } : {}),
            position: lowerVec3(p.handle.position, ctx),
            tangent: p.handle.tangent,
          },
        }
      : {}),
  }));

  // Optional recipe-level extra bodies merged on top of archetype bodies.
  const allBodies = Array.isArray(recipe.bodies)
    ? mergeById(resolved.bodies, recipe.bodies as DeclarativeBodySpec[])
    : resolved.bodies;

  const loweredBodies: KhrCadBodySpec[] = [];
  for (const b of allBodies) {
    const lb = lowerBody(b, ctx);
    if (lb) loweredBodies.push(lb);
  }

  const loweredSurfaces = lowerSurfaces(resolved.surfaces, ctx);
  const loweredSockets = lowerSockets(
    (recipe.sockets as DeclarativeArchetypeSpec["sockets"]) ?? resolved.sockets,
    ctx,
  );
  const loweredTriggers = lowerTriggers(
    Array.isArray(recipe.triggers)
      ? mergeById(
          (resolved.triggers ?? []) as Array<{ id: string }>,
          recipe.triggers as Array<{ id: string }>,
        )
      : resolved.triggers,
    ctx,
  );

  const mergedExtras =
    resolved.extras || isPlainObject(recipe.extras)
      ? (lowerExtras(
          { ...(resolved.extras ?? {}), ...(isPlainObject(recipe.extras) ? (recipe.extras as Record<string, unknown>) : {}) },
          ctx,
        ) as Record<string, unknown>)
      : undefined;

  let document: KhrCadDocument = {
    name: interpolateString(docNameRaw, ctx),
    units,
    ...(loweredParams.length > 0 ? { params: loweredParams } : {}),
    ...(loweredSurfaces ? { surfaces: loweredSurfaces } : {}),
    bodies: loweredBodies,
    ...(loweredSockets && loweredSockets.length > 0 ? { sockets: loweredSockets } : {}),
    ...(loweredTriggers && loweredTriggers.length > 0 ? { triggers: loweredTriggers } : {}),
    ...(mergedExtras ? { extras: mergedExtras } : {}),
  };

  // If this archetype extended a built-in library preset, compose on top of it!
  if (resolved.baseBuiltinSlug) {
    const builtinBase = library.instantiate?.(resolved.baseBuiltinSlug, recipe) ?? library.resolve?.(resolved.baseBuiltinSlug)?.document;
    if (!builtinBase) throw new RangeError(`Missing base archetype ${resolved.baseBuiltinSlug}`);
    if ((builtinBase.units ?? "m") !== units) throw new RangeError("Cannot combine inherited CAD bodies with different length units");
    const mergedParams = mergeById(builtinBase.params, document.params);
    const mergedBodies = mergeById(builtinBase.bodies, document.bodies);
    const mergedSockets = mergeById(builtinBase.sockets, document.sockets);
    const mergedTriggers = mergeById(builtinBase.triggers, document.triggers);
    document = {
      ...builtinBase,
      name: typeof recipe.name === "string" ? document.name : resolved.name ?? builtinBase.name,
      ...(mergedParams.length > 0 ? { params: mergedParams } : {}),
      ...(builtinBase.surfaces || document.surfaces
        ? { surfaces: { ...(builtinBase.surfaces ?? {}), ...(document.surfaces ?? {}) } }
        : {}),
      bodies: mergedBodies,
      ...(mergedSockets.length > 0 ? { sockets: mergedSockets } : {}),
      ...(mergedTriggers.length > 0 ? { triggers: mergedTriggers } : {}),
      ...(builtinBase.extras || document.extras
        ? { extras: { ...(builtinBase.extras ?? {}), ...(document.extras ?? {}) } }
        : {}),
    };
  }

  return {
    schema: schema.name,
    ...(selectedArchetype ? { archetype: selectedArchetype } : {}),
    document,
  };
}

/** Turn any JSON/YAML declarative schema into a reusable `CadSchemaAdapter`. */
export function createDeclarativeSchemaAdapter(
  schemaInput: string | DeclarativeCadSchema,
  library: CadRecipeLibrary = {},
): CadSchemaAdapter<string | Record<string, unknown>> {
  const schema = parseDeclarativeSchema(schemaInput);
  return {
    name: schema.name,
    lower(recipe) {
      const parsed = parseCadData(recipe);
      return lowerDeclarative(schema, parsed, undefined, library).document;
    },
  };
}

/** Compile directly from a transportable schema and a recipe. */
export function compileDeclarative(
  schema: string | DeclarativeCadSchema,
  recipe: string | Record<string, unknown> = {},
  options: { archetype?: string; library?: CadRecipeLibrary; overrides?: CadOverrides } = {},
): CompiledSchemaResult {
  const lowered = lowerDeclarative(parseDeclarativeSchema(schema), parseCadData(recipe), options.archetype, options.library);
  return { ...lowered, compiled: compileCadDocument(lowered.document, options.overrides) };
}

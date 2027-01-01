import type { CadParamUnit } from "./authoring.js";
import type { KhrCadDocument, KhrCadExpr } from "./schema.js";
import { cadLengthFactor, cadUnit, convertCadValue, same, type Dimension, type Unit } from "./units.js";

type Quantity = { n: number; dim?: Dimension };
const scalar = cadUnit("ratio").dim;
const angle = cadUnit("rad").dim;
const length = cadUnit("m").dim;
const literal = (n: number): Quantity => ({ n });
const typed = (n: number, unit: Unit): Quantity => ({ n: n * unit.factor, dim: unit.dim });

function check(q: Quantity, dim: Dimension, where: string) {
  if (q.dim && !same(q.dim, dim)) {
    throw new RangeError(`Incompatible dimensions in ${where}: expected [${dim}], got [${q.dim}] (m, kg, s, rad)`);
  }
}

export interface CadEnv {
  params: Map<string, Quantity>;
  lengthFactor: number;
  strict: boolean;
  resolve?: (key: string) => Quantity;
}

export function cadEnvironment(document: KhrCadDocument, values: Record<string, number>): CadEnv {
  const params = new Map<string, Quantity>();
  for (const p of document.params ?? []) {
    const q = typed(values[p.id], cadUnit(p.unit));
    if (!Number.isFinite(q.n)) throw new RangeError(`Non-finite CAD parameter "${p.id}"`);
    params.set(p.id, q);
  }
  return { params, lengthFactor: cadLengthFactor(document.units), strict: true };
}

function reference(env: CadEnv, key: string): Quantity {
  const q = env.params.get(key) ?? env.resolve?.(key);
  if (!q) throw new RangeError(`Unknown CAD parameter "${key}"`);
  return q;
}

/** Resolve named measurements in dependency order, returning each in its declared unit.
 * The expression evaluator retains SI values for references, including forward references.
 */
export function resolveCadMeasurements(
  fields: Readonly<Record<string, { unit: CadParamUnit; input: KhrCadExpr }>>,
): Record<string, number> {
  const active = new Set<string>();
  const values: Record<string, number> = Object.create(null);
  const env: CadEnv = { params: new Map(), lengthFactor: 1, strict: true, resolve };

  function resolve(id: string): Quantity {
    if (!Object.hasOwn(fields, id)) throw new RangeError(`Unknown CAD parameter "${id}"`);
    if (active.has(id)) throw new RangeError(`Circular CAD reference: ${[...active, id].join(" -> ")}`);
    active.add(id);
    const { unit, input } = fields[id]!;
    const field = cadUnit(unit);
    // Convert explicit inputs once into the declared field. Decimal lengths
    // entered through different display units can differ by a binary ULP.
    // Canonicalize at the authoring boundary before resolving dependents.
    const measured = typeof input === "object" && input !== null && "value" in input;
    if (measured && ("expr" in input || "param" in input)) throw new RangeError("Invalid CAD expression");
    const result = measured
      ? literal(convertCadValue(input.value, input.unit, unit))
      : evaluate(input, env, field);
    check(result, field.dim, id);
    const raw = result.dim ? result.n / field.factor : result.n;
    const value = (measured || typeof input === "number") && same(field.dim, length) ? Number(raw.toPrecision(15)) : raw;
    const si = result.dim ? result : typed(value, field);
    if (!Number.isFinite(value) || !Number.isFinite(si.n)) throw new RangeError(`Non-finite CAD parameter "${id}"`);
    env.params.set(id, si);
    values[id] = value;
    active.delete(id);
    return si;
  }

  for (const id of Object.keys(fields)) if (!env.params.has(id)) resolve(id);
  return { ...values };
}

// Bare literals inherit the field's units in sums. Multipliers are pure numbers.
function align(args: Quantity[], field: Unit, env: CadEnv): Quantity[] {
  const dim = args.find((q) => q.dim)?.dim;
  if (!dim) return args;
  const factor = same(dim, field.dim) ? field.factor : same(dim, length) ? env.lengthFactor : 1;
  return args.map((q) => {
    check(q, dim, "CAD expression");
    return q.dim ? q : typed(q.n, { dim, factor });
  });
}

function power(q: Quantity, exponent: Quantity): Quantity {
  check(exponent, scalar, "power");
  return { n: q.n ** exponent.n, dim: q.dim?.map((x) => x * exponent.n) as Dimension | undefined };
}

function binary(op: string, a: Quantity, b: Quantity, field: Unit, env: CadEnv): Quantity {
  if ((op === "/" || op === "%") && b.n === 0) throw new RangeError("Division by zero in CAD expression");
  if (op === "**") return power(a, b);
  if (op === "*" || op === "/") {
    const sign = op === "*" ? 1 : -1;
    const dim =
      a.dim || b.dim
        ? (scalar.map((_, i) => (a.dim?.[i] ?? 0) + sign * (b.dim?.[i] ?? 0)) as unknown as Dimension)
        : undefined;
    return { n: op === "*" ? a.n * b.n : a.n / b.n, dim };
  }
  if (op === "&&" || op === "||") return literal(Number(op === "&&" ? !!a.n && !!b.n : !!a.n || !!b.n));
  const [x, y] = align([a, b], field, env);
  switch (op) {
    case "+":
      return { n: x.n + y.n, dim: x.dim };
    case "-":
      return { n: x.n - y.n, dim: x.dim };
    case "%":
      return { n: x.n % y.n, dim: x.dim };
    case "<":
      return literal(+(x.n < y.n));
    case ">":
      return literal(+(x.n > y.n));
    case "<=":
      return literal(+(x.n <= y.n));
    case ">=":
      return literal(+(x.n >= y.n));
    case "==":
      return literal(+(x.n === y.n));
    case "!=":
      return literal(+(x.n !== y.n));
    default:
      throw new RangeError(`Unknown operator ${op}`);
  }
}

function call(name: string, args: Quantity[], field: Unit, env: CadEnv): Quantity {
  const arity = ["min", "max", "hypot"].includes(name)
    ? undefined
    : ["atan2", "pow"].includes(name)
      ? 2
      : ["clamp", "lerp"].includes(name)
        ? 3
        : 1;
  if (!args.length || (arity && args.length !== arity)) throw new RangeError(`Invalid arguments to ${name}()`);
  const first = args[0];
  const angular = (n: number) => ({ n, dim: env.strict ? angle : undefined });
  switch (name) {
    case "m":
    case "mm":
    case "cm":
    case "in":
    case "ft":
    case "deg":
    case "rad":
    case "kg":
    case "g":
    case "s":
      if (first.dim) throw new RangeError("Cannot assign a unit to an already measured expression");
      return typed(first.n, cadUnit(name));
    case "pow":
      return power(first, args[1]);
    case "sqrt":
      if (first.n < 0) throw new RangeError("sqrt() requires a non-negative argument");
      return power(first, literal(0.5));
    case "sin":
    case "cos":
    case "tan":
      check(first, angle, name);
      return {n:Math[name](first.n), dim:first.dim ? scalar : undefined};
    case "asin":
    case "acos":
    case "atan":
      check(first, scalar, name);
      return angular(Math[name](first.n));
    case "abs":
      return { n: Math.abs(first.n), dim: first.dim };
    case "round":
    case "floor":
    case "ceil": {
      // Values are held in SI. Round in the field's unit, or the document's for any other length.
      const factor = !first.dim ? 1 : same(first.dim, field.dim) ? field.factor : same(first.dim, length) ? env.lengthFactor : 1;
      return { n: Math[name](Number((first.n / factor).toPrecision(15))) * factor, dim: first.dim };
    }
    case "sign":
      return literal(Math.sign(first.n));
    case "lerp": {
      check(args[2], scalar, name);
      const [x, y] = align(args.slice(0, 2), field, env);
      return { n: x.n + (y.n - x.n) * args[2].n, dim: x.dim };
    }
  }
  const aligned = align(args, field, env);
  const nums = aligned.map((q) => q.n);
  const dim = aligned[0].dim;
  switch (name) {
    case "min":
    case "max":
    case "hypot":
      return { n: Math[name](...nums), dim };
    case "atan2":
      return angular(Math.atan2(nums[0], nums[1]));
    case "clamp":
      return { n: Math.max(nums[1], Math.min(nums[2], nums[0])), dim };
    default:
      throw new RangeError(`Unsupported function "${name}" in CAD expression`);
  }
}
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
  { kind: "num"; value: number } | { kind: "id"; name: string; explicit: boolean } | { kind: "op"; op: OpToken };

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
    if (two === "**" || two === "<=" || two === ">=" || two === "==" || two === "!=" || two === "&&" || two === "||") {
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
      if (!Number.isFinite(value))
        throw new RangeError(`Invalid numeric literal "${src.slice(i, j)}" in CAD expression`);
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
      tokens.push({ kind: "id", name, explicit: ch === "$" });
      i = j;
      continue;
    }
    throw new RangeError(`Unexpected character "${ch}" in CAD expression "${src}"`);
  }
  return tokens;
}

const precedence: Partial<Record<OpToken, number>> = {
  "||": 1,
  "&&": 2,
  "<": 3,
  ">": 3,
  "<=": 3,
  ">=": 3,
  "==": 3,
  "!=": 3,
  "+": 4,
  "-": 4,
  "*": 5,
  "/": 5,
  "%": 5,
  "**": 7,
};

function formula(source: string, env: CadEnv, field: Unit): Quantity {
  if (typeof source !== "string" || !source.trim()) throw new RangeError("Empty CAD expression string");
  const tokens = tokenizeFormula(source.trim());
  let pos = 0;
  function take(op: OpToken) {
    const t = tokens[pos];
    if (t?.kind !== "op" || t.op !== op) return false;
    pos++;
    return true;
  }
  function requireOp(op: OpToken) {
    if (!take(op)) throw new RangeError(`Missing "${op}" in CAD expression "${source}"`);
  }
  function primary(active: boolean): Quantity {
    if (take("(")) {
      const q = parse(0, active);
      requireOp(")");
      return q;
    }
    if (take("+")) return parse(6, active);
    if (take("-")) {
      const q = parse(6, active);
      return { ...q, n: -q.n };
    }
    if (take("!")) return literal(+!parse(6, active).n);
    const t = tokens[pos++];
    if (t?.kind === "num") return literal(t.value);
    if (t?.kind !== "id") throw new RangeError(`Invalid CAD expression "${source}"`);
    if (take("(")) {
      const args: Quantity[] = [];
      if (!take(")")) {
        do {
          args.push(parse(0, active));
        } while (take(","));
        requireOp(")");
      }
      return active ? call(t.name, args, field, env) : literal(0);
    }
    if (t.explicit) return reference(env, t.name);
    if (t.name === "pi" || t.name === "PI") return literal(Math.PI);
    if (t.name === "tau" || t.name === "TAU") return literal(2 * Math.PI);
    return reference(env, t.name);
  }
  function parse(min: number, active: boolean): Quantity {
    let left = primary(active);
    while (true) {
      const t = tokens[pos];
      if (t?.kind !== "op") break;
      const rank = precedence[t.op];
      if (!rank || rank < min) break;
      pos++;
      const enabled = active && !((t.op === "&&" && !left.n) || (t.op === "||" && left.n));
      const right = parse(rank + (t.op === "**" ? 0 : 1), enabled);
      if (active) left = binary(t.op, left, right, field, env);
    }
    if (min === 0 && take("?")) {
      const yes = parse(0, active && !!left.n);
      requireOp(":");
      const no = parse(0, active && !left.n);
      return left.n ? yes : no;
    }
    return left;
  }
  const out = parse(0, true);
  if (pos !== tokens.length) throw new RangeError(`Trailing tokens in CAD expression "${source}"`);
  return out;
}

function evaluate(expr: KhrCadExpr, env: CadEnv, field: Unit): Quantity {
  if (typeof expr === "number") {
    if (!Number.isFinite(expr)) throw new RangeError("CAD numeric literal must be finite");
    return literal(expr);
  }
  if (typeof expr === "string") return formula(expr, env, field);
  if (!expr || typeof expr !== "object") throw new RangeError("Invalid CAD expression");
  if (["value", "expr", "param"].filter((key) => key in expr).length !== 1)
    throw new RangeError("Ambiguous CAD expression");
  if ("value" in expr) {
    if (!Number.isFinite(expr.value)) throw new RangeError("Invalid CAD measurement");
    return typed(expr.value, cadUnit(expr.unit));
  }
  if ("expr" in expr) {
    if (expr.unit === undefined) return formula(expr.expr, env, field);
    const u = cadUnit(expr.unit);
    const q = formula(expr.expr, env, u);
    check(q, u.dim, expr.unit);
    return q.dim ? q : typed(q.n, u);
  }
  if (!("param" in expr)) throw new RangeError("Invalid CAD expression");
  if ("unit" in expr) throw new RangeError("Parameter references inherit their declared unit");
  let q = reference(env, expr.param.replace(/^\$/, ""));
  if (expr.scale !== undefined) {
    if (!Number.isFinite(expr.scale)) throw new RangeError("Invalid expr.scale");
    q = { ...q, n: q.n * expr.scale };
  }
  if (expr.offset !== undefined) {
    if (!Number.isFinite(expr.offset)) throw new RangeError("Invalid expr.offset");
    q = binary("+", q, literal(expr.offset), field, env);
  }
  for (const [key, op] of [
    ["Mul", "*"],
    ["Div", "/"],
    ["Add", "+"],
    ["Sub", "-"],
  ] as const) {
    if (expr[key] !== undefined) q = binary(op, q, evaluate(expr[key], env, field), field, env);
  }
  return q;
}

export function measure(expr: KhrCadExpr, env: CadEnv, name: CadParamUnit = "m", factor?: number): number {
  const unit = cadUnit(name);
  const field = { ...unit, factor: factor ?? (name === "m" ? env.lengthFactor : unit.factor) };
  const q = evaluate(expr, env, field);
  if (q.dim && !same(q.dim, field.dim)) check(q, field.dim, JSON.stringify(expr) + " as " + name);
  const n = q.dim ? q.n : q.n * field.factor;
  if (!Number.isFinite(n)) throw new RangeError("Non-finite CAD expression");
  return n;
}

/** Standalone calculator. Document compilation supplies dimensioned parameters instead. */
export function evalCadExpr(expr: KhrCadExpr, values: Readonly<Record<string, number>>): number {
  const params = new Map(Object.entries(values).map(([id, n]) => [id, literal(n)]));
  const q = evaluate(expr, { params, lengthFactor: 1, strict: false }, cadUnit("ratio"));
  if (!Number.isFinite(q.n)) throw new RangeError("Non-finite CAD expression");
  return q.n;
}

/** Only explicit {$cad, unit} leaves in JSON metadata participate in CAD evaluation. */
export function resolveCadExtras(extras: Record<string, unknown>, env: CadEnv): Record<string, unknown> {
  function resolve(value: unknown): unknown {
    if (Array.isArray(value)) return value.map(resolve);
    if (!value || typeof value !== "object") return value;
    const obj = value as Record<string, unknown>;
    if (Object.hasOwn(obj, "$cad") && Object.hasOwn(obj, "unit") && Object.keys(obj).length === 2) {
      const name = obj.unit as CadParamUnit;
      cadUnit(name);
      return measure(obj.$cad as KhrCadExpr, env, name);
    }
    return Object.fromEntries(Object.entries(obj).map(([key, item]) => [key, resolve(item)]));
  }
  return Object.fromEntries(Object.entries(extras).map(([key, item]) => [key, resolve(item)]));
}

#!/usr/bin/env node
/**
 * Auto-generates packages/python/src/khr3/_schema.py directly from the TypeScript
 * AST of packages/core/src/schema.ts and packages/cad/src/{schema,types,authoring,revolveSolid,sweepSolid}.ts.
 *
 * Single source of truth: edit the TypeScript schemas and run `npm run codegen`.
 */

import fs from "node:fs";
import path from "node:path";
import ts from "typescript";

const ROOT = path.resolve(import.meta.dirname, "..");
const rootPkg = JSON.parse(fs.readFileSync(path.join(ROOT, "package.json"), "utf8"));

const SOURCES = [
  "packages/core/src/schema.ts",
  "packages/cad/src/types.ts",
  "packages/cad/src/authoring.ts",
  "packages/cad/src/revolveSolid.ts",
  "packages/cad/src/sweepSolid.ts",
  "packages/cad/src/schema.ts",
];

const WANTED_ALIASES = new Set([
  "Vec2",
  "Vec3",
  "Vec3Tuple",
  "Quat",
  "QuatTuple",
  "ShellFace",
  "FaceDir",
  "KhrCombineMode",
  "CadLengthUnit",
  "CadParamUnit",
  "SolidMeshColliderMode",
  "SweepFrameMode",
  "KhrCadExpr",
  "KhrCadVec2Expr",
  "KhrCadVec3Expr",
  "SolidProfileExpr",
  "KhrCadSolid",
  "KhrCadSweepSectionExpr",
  "KhrCadSweepPathExpr",
  "KhrCadJointAnchor",
  "KhrSchemaShape",
]);

const WANTED_INTERFACES = new Set([
  "KhrPhysicsMaterial",
  "KhrSchemaCollisionFilter",
  "KhrMotion",
  "KhrGeometryDesc",
  "KhrColliderDesc",
  "KhrJointLimit",
  "KhrJointDrive",
  "KhrJointDesc",
  "KhrNodeJoint",
  "KhrNodePhysicsExt",
  "KhrRootPhysicsExt",
  "KhrRootShapesExt",
  "KhrCadColliderMaterial",
  "KhrCadParam",
  "KhrCadVisualStyle",
  "KhrCadDeformExpr",
  "KhrCadBreakawaySpec",
  "KhrCadJointDriveDoc",
  "KhrCadJointSpec",
  "KhrCadSocketSpec",
  "KhrCadTriggerSpec",
  "KhrCadMotion",
  "KhrCadBodySpec",
  "KhrCadSurfaceSpec",
  "KhrCadDocument",
]);

const RESERVED_PY = new Set([
  "from",
  "class",
  "def",
  "return",
  "import",
  "global",
  "pass",
  "lambda",
  "as",
  "in",
  "is",
  "not",
  "or",
  "and",
]);

/** Collect all string literal values for a discriminant property (e.g. `kind` or `type`) in a union. */
function collectDiscriminants(typeNode, propName, out = new Set()) {
  if (!typeNode) return out;
  if (ts.isParenthesizedTypeNode(typeNode)) return collectDiscriminants(typeNode.type, propName, out);
  if (ts.isUnionTypeNode(typeNode) || ts.isIntersectionTypeNode(typeNode)) {
    for (const t of typeNode.types) collectDiscriminants(t, propName, out);
  } else if (ts.isTypeLiteralNode(typeNode)) {
    for (const m of typeNode.members) {
      if (ts.isPropertySignature(m) && m.name && m.name.getText() === propName && m.type) {
        if (ts.isLiteralTypeNode(m.type) && ts.isStringLiteral(m.type.literal)) {
          out.add(m.type.literal.text);
        } else if (ts.isUnionTypeNode(m.type)) {
          for (const sub of m.type.types) {
            if (ts.isLiteralTypeNode(sub) && ts.isStringLiteral(sub.literal)) out.add(sub.literal.text);
          }
        }
      }
    }
  }
  return out;
}

/** Collect all string literals in a string-literal union type node. */
function collectStringLiterals(typeNode) {
  const vals = [];
  if (ts.isUnionTypeNode(typeNode)) {
    for (const t of typeNode.types) {
      if (ts.isLiteralTypeNode(t) && ts.isStringLiteral(t.literal)) vals.push(t.literal.text);
      else return null;
    }
    return vals;
  }
  if (ts.isLiteralTypeNode(typeNode) && ts.isStringLiteral(typeNode.literal)) return [typeNode.literal.text];
  return null;
}

function tsTypeToPy(node) {
  if (!node) return "Any";
  if (ts.isParenthesizedTypeNode(node)) return tsTypeToPy(node.type);
  switch (node.kind) {
    case ts.SyntaxKind.StringKeyword:
      return "str";
    case ts.SyntaxKind.NumberKeyword:
      return "float";
    case ts.SyntaxKind.BooleanKeyword:
      return "bool";
    case ts.SyntaxKind.NullKeyword:
      return "None";
    case ts.SyntaxKind.UndefinedKeyword:
      return "None";
    case ts.SyntaxKind.UnknownKeyword:
    case ts.SyntaxKind.AnyKeyword:
      return "Any";
  }
  if (ts.isLiteralTypeNode(node)) {
    if (ts.isStringLiteral(node.literal)) return `Literal[${JSON.stringify(node.literal.text)}]`;
    if (node.literal.kind === ts.SyntaxKind.NullKeyword) return "None";
    if (node.literal.kind === ts.SyntaxKind.TrueKeyword) return "Literal[True]";
    if (node.literal.kind === ts.SyntaxKind.FalseKeyword) return "Literal[False]";
    if (ts.isNumericLiteral(node.literal)) return `Literal[${node.literal.text}]`;
    return "Any";
  }
  if (ts.isArrayTypeNode(node)) return `list[${tsTypeToPy(node.elementType)}]`;
  if (ts.isTypeOperatorNode(node) && node.operator === ts.SyntaxKind.ReadonlyKeyword) {
    return tsTypeToPy(node.type);
  }
  if (ts.isTupleTypeNode(node)) {
    const elems = node.elements.map((e) => tsTypeToPy(ts.isNamedTupleMember(e) ? e.type : e));
    return `list[${[...new Set(elems)].join(" | ")}]`;
  }
  if (ts.isTypeReferenceNode(node)) {
    const name = node.typeName.getText();
    if (name === "Record" || name === "Readonly") {
      if (name === "Readonly" && node.typeArguments?.length === 1) return tsTypeToPy(node.typeArguments[0]);
      if (name === "Record" && node.typeArguments?.length === 2) {
        return `dict[${tsTypeToPy(node.typeArguments[0])}, ${tsTypeToPy(node.typeArguments[1])}]`;
      }
    }
    if (name === "Array" || name === "ReadonlyArray") {
      return `list[${node.typeArguments?.[0] ? tsTypeToPy(node.typeArguments[0]) : "Any"}]`;
    }
    if (WANTED_ALIASES.has(name) || WANTED_INTERFACES.has(name)) return name;
    return "Any";
  }
  if (ts.isUnionTypeNode(node)) {
    const lits = collectStringLiterals(node);
    if (lits) return `Literal[${lits.map((v) => JSON.stringify(v)).join(", ")}]`;
    const parts = [];
    for (const t of node.types) {
      const py = tsTypeToPy(t);
      if (!parts.includes(py)) parts.push(py);
    }
    const literals = parts.filter(p => p.startsWith("Literal["));
    if (literals.length > 1) {
      return [`Literal[${literals.map(p => p.slice(8,-1)).join(", ")}]`,
        ...parts.filter(p => !literals.includes(p))].join(" | ");
    }
    return parts.join(" | ");
  }
  if (ts.isTypeLiteralNode(node) || ts.isIntersectionTypeNode(node)) return "dict[str, Any]";
  return "Any";
}

/** Discriminant property of each union alias that becomes one TypedDict per member. */
const VARIANT_UNIONS = new Map([
  ["KhrCadSolid", "kind"],
  ["SolidProfileExpr", "kind"],
  ["KhrCadSweepSectionExpr", "kind"],
  ["KhrCadSweepPathExpr", "kind"],
  ["KhrSchemaShape", "type"],
]);

const pascal = (s) => s.replace(/(^|[^A-Za-z0-9])([A-Za-z0-9])/g, (_, __, c) => c.toUpperCase());

/** Fields of property signatures; glTFid references are indices even though TypeScript spells them number. */
function fieldsOf(owner, members) {
  const fields = [];
  for (const m of members) {
    if (!ts.isPropertySignature(m) || !m.name) continue;
    const fieldName = m.name.getText().replace(/^["']|["']$/g, "");
    const index = ["KhrGeometryDesc", "KhrColliderDesc", "KhrNodeJoint"].includes(owner)
      && m.type?.kind === ts.SyntaxKind.NumberKeyword;
    fields.push({ name: fieldName, optional: Boolean(m.questionToken), pyType: index ? "int" : tsTypeToPy(m.type) });
  }
  return fields;
}

/** Split `{...} & Named & {...}` into its inline members and the wanted interfaces it extends. */
function flattenIntersection(node) {
  while (ts.isParenthesizedTypeNode(node)) node = node.type;
  const parts = ts.isIntersectionTypeNode(node) ? node.types : [node];
  const members = [];
  const bases = [];
  for (let part of parts) {
    while (ts.isParenthesizedTypeNode(part)) part = part.type;
    if (ts.isTypeLiteralNode(part)) members.push(...part.members);
    else if (ts.isTypeReferenceNode(part) && WANTED_INTERFACES.has(part.typeName.getText())) bases.push(part.typeName.getText());
    else return null;
  }
  return { members, bases };
}

/** One `{tag, members, bases}` per member of a discriminated union, or null when it is not one. */
function unionVariants(node, discriminant) {
  while (ts.isParenthesizedTypeNode(node)) node = node.type;
  let shared = { members: [], bases: [] };
  if (ts.isIntersectionTypeNode(node)) {
    const union = node.types.map((t) => (ts.isParenthesizedTypeNode(t) ? t.type : t)).find(ts.isUnionTypeNode);
    if (!union) return null;
    const rest = flattenIntersection(ts.factory.createIntersectionTypeNode(node.types.filter((t) => t !== union && t.type !== union)));
    if (!rest) return null;
    shared = rest;
    node = union;
  }
  if (!ts.isUnionTypeNode(node)) return null;
  const variants = [];
  for (const member of node.types) {
    const flat = flattenIntersection(member);
    if (!flat) return null;
    const tags = [...collectDiscriminants(ts.factory.createTypeLiteralNode(flat.members), discriminant)];
    if (tags.length !== 1) return null;
    variants.push({ tag: tags[0], members: [...flat.members, ...shared.members], bases: [...flat.bases, ...shared.bases] });
  }
  return variants;
}

const aliases = new Map();
const interfaces = new Map();
const variantClasses = new Map();
const variantAliases = new Map();
const constants = new Map();

for (const rel of SOURCES) {
  const full = path.join(ROOT, rel);
  const src = fs.readFileSync(full, "utf8");
  const sf = ts.createSourceFile(rel, src, ts.ScriptTarget.Latest, true);
  for (const stmt of sf.statements) {
    const isExported = stmt.modifiers?.some((m) => m.kind === ts.SyntaxKind.ExportKeyword);
    if (!isExported) continue;
    if (ts.isTypeAliasDeclaration(stmt) && !WANTED_INTERFACES.has(stmt.name.text)) {
      const name = stmt.name.text;
      if (!WANTED_ALIASES.has(name)) continue;
      if (name === "KhrCadSolid") constants.set("SOLID_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "SolidProfileExpr") constants.set("PROFILE_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrCadSweepSectionExpr") constants.set("SWEEP_SECTION_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrCadSweepPathExpr") constants.set("SWEEP_PATH_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrSchemaShape") constants.set("SHAPE_TYPES", [...collectDiscriminants(stmt.type, "type")]);
      if (name === "FaceDir") constants.set("FACE_DIRS", collectStringLiterals(stmt.type) ?? []);
      if (name === "KhrCombineMode") constants.set("COMBINE_MODES", collectStringLiterals(stmt.type) ?? []);
      const discriminant = VARIANT_UNIONS.get(name);
      const variants = discriminant && unionVariants(stmt.type, discriminant);
      if (discriminant && !variants) throw Error(`${rel}: ${name} is no longer a union discriminated by ${discriminant}`);
      if (variants) {
        const names = [];
        for (const v of variants) {
          const className = name + pascal(v.tag);
          variantClasses.set(className, { bases: v.bases, fields: fieldsOf(className, v.members) });
          names.push(className);
        }
        variantAliases.set(name, names.join(" | "));
      } else {
        aliases.set(name, tsTypeToPy(stmt.type));
      }
    } else if (ts.isInterfaceDeclaration(stmt) || (ts.isTypeAliasDeclaration(stmt) && ts.isTypeLiteralNode(stmt.type))) {
      const name = stmt.name.text;
      if (!WANTED_INTERFACES.has(name)) continue;
      const bases = [];
      for (const hc of stmt.heritageClauses ?? []) {
        if (hc.token === ts.SyntaxKind.ExtendsKeyword) {
          for (const t of hc.types) {
            const baseName = t.expression.getText();
            if (WANTED_INTERFACES.has(baseName)) bases.push(baseName);
          }
        }
      }
      const members = stmt.members ?? stmt.type.members;
      const fields = fieldsOf(name, members);
      for (const m of members) {
        if (name === "KhrCadJointSpec" && ts.isPropertySignature(m) && m.name?.getText() === "kind" && m.type) {
          const kinds = collectStringLiterals(m.type);
          if (kinds) constants.set("JOINT_KINDS", kinds);
        }
      }
      interfaces.set(name, { bases, fields });
    }
  }
}

for (const [name, kind] of VARIANT_UNIONS) {
  if (!variantAliases.has(name)) throw Error(`Missing discriminated union ${name} (by ${kind})`);
}

// Python evaluates aliases, bases and functional TypedDicts eagerly. Names used before they
// are defined (later classes, recursive unions) go in string annotations, which keep
// NotRequired visible to TypedDict and resolve with typing.get_type_hints.
const known = new Set([...aliases.keys(), ...interfaces.keys(), ...variantClasses.keys(), ...variantAliases.keys()]);
const defined = new Set();
const lazy = (pyType) => {
  const refs = pyType.match(/[A-Za-z_][A-Za-z0-9_]*/g) ?? [];
  return refs.some((r) => known.has(r) && !defined.has(r)) ? JSON.stringify(pyType) : pyType;
};

const out = [
  '"""AUTO-GENERATED from TypeScript schemas in @khr3/core and @khr3/cad.',
  "",
  "Do not edit by hand — regenerate with `npm run codegen`.",
  '"""',
  "",
  "from typing import Any, Literal, NotRequired, TypeAlias, TypedDict",
  "",
  `SCHEMA_VERSION: str = ${JSON.stringify(rootPkg.version)}`,
  "",
];

for (const [k, vals] of constants.entries()) {
  out.push(`${k}: tuple[str, ...] = (${vals.map((v) => JSON.stringify(v)).join(", ")}${vals.length === 1 ? "," : ""})`);
}
out.push("");

for (const [name, pyType] of aliases.entries()) {
  out.push(`${name}: TypeAlias = ${lazy(pyType)}`);
  defined.add(name);
}
out.push("");

function emitClass(name, { bases, fields }) {
  for (const b of bases) if (!defined.has(b)) throw Error(`${name} extends ${b} before it is defined`);
  const needsFunctional = fields.some((f) => RESERVED_PY.has(f.name) || !/^[A-Za-z_][A-Za-z0-9_]*$/.test(f.name));
  const typed = (f) => (f.optional ? `NotRequired[${lazy(f.pyType)}]` : lazy(f.pyType));
  if (needsFunctional) {
    if (bases.length > 0) throw Error(`${name} needs the functional TypedDict form and cannot extend ${bases}`);
    out.push(`${name} = TypedDict(${JSON.stringify(name)}, {`);
    for (const f of fields) out.push(`    ${JSON.stringify(f.name)}: ${typed(f)},`);
    out.push("})");
  } else {
    out.push(`class ${name}(${bases.length > 0 ? bases.join(", ") : "TypedDict"}):`);
    if (fields.length === 0) out.push("    pass");
    for (const f of fields) out.push(`    ${f.name}: ${typed(f)}`);
  }
  out.push("");
  defined.add(name);
}

for (const [name, spec] of interfaces.entries()) emitClass(name, spec);
for (const [name, spec] of variantClasses.entries()) emitClass(name, spec);
for (const [name, union] of variantAliases.entries()) {
  out.push(`${name}: TypeAlias = ${union}`);
  defined.add(name);
}
out.push("");

const targetPath = path.join(ROOT, "packages/python/src/khr3/_schema.py");
const generated = out.join("\n");
const summary = `${aliases.size + variantAliases.size} aliases, ${interfaces.size + variantClasses.size} TypedDicts, ${constants.size} constants, v${rootPkg.version}`;
if (process.argv.includes("--check")) {
  const current = fs.existsSync(targetPath) ? fs.readFileSync(targetPath, "utf8") : "";
  if (current !== generated) {
    console.error(`${path.relative(ROOT, targetPath)} is out of date with the TypeScript schemas. Run \`npm run codegen\`.`);
    process.exit(1);
  }
  console.log(`${path.relative(ROOT, targetPath)} matches the TypeScript schemas (${summary})`);
} else {
  fs.mkdirSync(path.dirname(targetPath), { recursive: true });
  fs.writeFileSync(targetPath, generated, "utf8");
  console.log(`Generated ${path.relative(ROOT, targetPath)} (${summary})`);
}

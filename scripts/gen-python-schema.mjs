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

const aliases = new Map();
const interfaces = new Map();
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
      aliases.set(name, stmt.type);
      if (name === "KhrCadSolid") constants.set("SOLID_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "SolidProfileExpr") constants.set("PROFILE_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrCadSweepSectionExpr") constants.set("SWEEP_SECTION_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrCadSweepPathExpr") constants.set("SWEEP_PATH_KINDS", [...collectDiscriminants(stmt.type, "kind")]);
      if (name === "KhrSchemaShape") constants.set("SHAPE_TYPES", [...collectDiscriminants(stmt.type, "type")]);
      if (name === "FaceDir") constants.set("FACE_DIRS", collectStringLiterals(stmt.type) ?? []);
      if (name === "KhrCombineMode") constants.set("COMBINE_MODES", collectStringLiterals(stmt.type) ?? []);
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
      const fields = [];
      for (const m of (stmt.members ?? stmt.type.members)) {
        if (!ts.isPropertySignature(m) || !m.name) continue;
        const fieldName = m.name.getText().replace(/^["']|["']$/g, "");
        const optional = Boolean(m.questionToken);
        // glTFid references are indices even though TypeScript spells them number.
        const index = ["KhrGeometryDesc", "KhrColliderDesc", "KhrNodeJoint"].includes(name)
          && m.type?.kind === ts.SyntaxKind.NumberKeyword;
        const pyType = index ? "int" : tsTypeToPy(m.type);
        fields.push({ name: fieldName, optional, pyType });
        if (name === "KhrCadJointSpec" && fieldName === "kind" && m.type) {
          const kinds = collectStringLiterals(m.type);
          if (kinds) constants.set("JOINT_KINDS", kinds);
        }
      }
      interfaces.set(name, { bases, fields });
    }
  }
}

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

for (const [name, typeNode] of aliases.entries()) {
  out.push(`${name}: TypeAlias = ${tsTypeToPy(typeNode)}`);
}
out.push("");

for (const [name, { bases, fields }] of interfaces.entries()) {
  const needsFunctional = fields.some((f) => RESERVED_PY.has(f.name) || !/^[A-Za-z_][A-Za-z0-9_]*$/.test(f.name));
  if (needsFunctional) {
    out.push(`${name} = TypedDict(${JSON.stringify(name)}, {`);
    for (const f of fields) {
      const wrapped = f.optional ? `NotRequired[${f.pyType}]` : f.pyType;
      out.push(`    ${JSON.stringify(f.name)}: ${wrapped},`);
    }
    out.push("})");
  } else {
    const inherit = bases.length > 0 ? bases.join(", ") : "TypedDict";
    out.push(`class ${name}(${inherit}):`);
    if (fields.length === 0) {
      out.push("    pass");
    } else {
      for (const f of fields) {
        const wrapped = f.optional ? `NotRequired[${f.pyType}]` : f.pyType;
        out.push(`    ${f.name}: ${wrapped}`);
      }
    }
  }
  out.push("");
}

const targetPath = path.join(ROOT, "packages/python/src/khr3/_schema.py");
fs.mkdirSync(path.dirname(targetPath), { recursive: true });
fs.writeFileSync(targetPath, out.join("\n"), "utf8");
console.log(
  `Generated ${path.relative(ROOT, targetPath)} (${aliases.size} aliases, ${interfaces.size} TypedDicts, ${constants.size} constants, v${rootPkg.version})`,
);

import test from "node:test";
import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import { dirname, join } from "node:path";
import { fileURLToPath } from "node:url";
import { patchBlueprintParam } from "../dist/index.js";
import { RIFLE_PARAMS, RIFLE_PIECE, RIFLE_SPEC, buildRifle, resolveRifleParams } from "./rifle.fixture.mjs";

const here = dirname(fileURLToPath(import.meta.url));
const pkgRoot = join(here, "..");

test("archetype: rifle fixture clamps params, keeps click-clack joint, and builds finite CAD geometry", () => {
  const barrel = RIFLE_PARAMS.find((p) => p.key === "barrelLength");
  assert.ok(barrel);
  const tooLong = patchBlueprintParam({ barrelLength: barrel.default }, RIFLE_PARAMS, "barrelLength", 9);
  assert.equal(tooLong.barrelLength, barrel.max);
  const tooShort = patchBlueprintParam({ barrelLength: barrel.default }, RIFLE_PARAMS, "barrelLength", 0.01);
  assert.equal(tooShort.barrelLength, barrel.min);

  const clamped = resolveRifleParams({ barrelLength: 9, stockLength: 0.01 });
  assert.equal(clamped.barrelLength, barrel.max);
  assert.equal(clamped.stockLength, RIFLE_PARAMS.find((p) => p.key === "stockLength").min);

  assert.equal(RIFLE_PIECE.joint.kind, "click-clack");
  assert.ok(Array.isArray(RIFLE_PIECE.joint.detentStages) && RIFLE_PIECE.joint.detentStages.length >= 2);
  assert.ok(RIFLE_PIECE.joint.breakawayImpulseNs > 0);

  const built = buildRifle({ barrelLength: 9, stockLength: 0.01 });
  assert.equal(built.piece.joint.kind, "click-clack");
  assert.ok(built.piece.joint.detentStages.length >= 2);
  assert.ok(built.piece.joint.breakawayImpulseNs > 0);
  const pos = built.geometry.getAttribute("position");
  assert.ok(pos && pos.count > 0, "built geometry has vertices");
  for (let i = 0; i < pos.count; i++) {
    assert.ok(Number.isFinite(pos.getX(i)) && Number.isFinite(pos.getY(i)) && Number.isFinite(pos.getZ(i)));
  }
  assert.ok(built.collider.size.every((n) => Number.isFinite(n) && n > 0));
  assert.equal(built.socket.name, "muzzle");
  assert.equal(RIFLE_SPEC.id, "rifle-fixture");
});

test("archetype: package sources import nothing from the cars workspace", () => {
  const banned = ["@khr3", "cars"].join("/");
  const files = [];
  const walk = (dir) => {
    for (const entry of readdirSync(dir, { withFileTypes: true })) {
      const path = join(dir, entry.name);
      if (entry.isDirectory()) {
        if (entry.name === "dist" || entry.name === "node_modules") continue;
        walk(path);
      } else if (/\.(ts|mjs|js|json)$/.test(entry.name)) {
        files.push(path);
      }
    }
  };
  walk(pkgRoot);
  for (const file of files) {
    const text = readFileSync(file, "utf8");
    assert.equal(text.includes(banned), false, `${file} imports ${banned}`);
  }
});

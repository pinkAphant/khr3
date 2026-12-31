import assert from "node:assert/strict";
import { performance } from "node:perf_hooks";
import { applyBlueprint, buildFootprint, createPlacementIndex, latticePose } from "../dist/index.js";

const { pieces } = buildFootprint("hall", latticePose(0, 0, 1), 30, 30, 2);
const start = performance.now();
const result = applyBlueprint(createPlacementIndex(), pieces);
const elapsed = performance.now() - start;
assert.ok(result.ok);
console.log(`${pieces.length} placements in ${elapsed.toFixed(1)} ms`);
assert.ok(elapsed < 3000, "Placement budget exceeded (3 seconds)");

import test from "node:test";
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";

test("release workflow packs and publishes every workspace", () => {
  const root = JSON.parse(readFileSync(new URL("../package.json", import.meta.url), "utf8"));
  const workflow = readFileSync(new URL("../.github/workflows/publish.yml", import.meta.url), "utf8");
  const matrix = workflow.match(/^\s*package: \[([^\]]+)\]$/m);
  assert.ok(matrix, "publish matrix must be explicit");
  const published = matrix[1].split(",").map((name) => name.trim()).sort();
  const workspaces = root.workspaces.map((path) => path.split("/").at(-1));
  assert.deepEqual(published, [...workspaces, "r3f"].sort());
  assert.doesNotMatch(workflow, /jq -e --arg tag "\$TAG" 'length == \d+/);
  assert.ok(
    workflow.indexOf("- run: npm run build") < workflow.indexOf("- run: npm run typecheck"),
    "clean checkouts must build workspace declarations before typechecking dependents",
  );
});

// Runs the glTF validator on every GLB the test suites write. Any error or warning fails.
// Usage: node scripts/validate-glbs.mjs <gltf_validator executable>, after `npm run build`.
import { spawnSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

const validator = process.argv[2] && path.resolve(process.argv[2]);
if (!validator) throw Error("Pass the gltf_validator executable");
const root = fileURLToPath(new URL("..", import.meta.url));
const dir = fs.mkdtempSync(path.join(os.tmpdir(), "khr3-glbs-"));
const capture = pathToFileURL(path.join(root, "scripts/capture-glbs.mjs")).href;
const tests = spawnSync("npm", ["test", "-w", "@khr3/core", "-w", "@khr3/cad", "-w", "@khr3/r3f"], {
  cwd: root, encoding: "utf8", shell: process.platform === "win32",
  env: { ...process.env, KHR3_GLB_DIR: dir, NODE_OPTIONS: `--import ${capture}` },
});
// A failing test does not hide the report on the GLBs, but it still fails this run.
if (tests.status !== 0) console.log(`${tests.stdout}${tests.stderr}`);

const files = fs.readdirSync(dir).sort();
if (files.length === 0) throw Error("The tests wrote no GLB");
// The author of the pickup.glb fixture set an emissive strength of 0 on black materials. Saving it keeps that.
const AUTHORED = "KHR_MATERIALS_EMISSIVE_STRENGTH_ZERO_FACTOR";
let errors = 0, warnings = 0;
for (const file of files) {
  const { stdout, stderr } = spawnSync(validator, ["-o", "-a", path.join(dir, file)], { encoding: "utf8" });
  const start = stdout.indexOf("{");
  if (start < 0) throw Error(`No validator report for ${file}: ${stderr}`);
  const { issues } = JSON.parse(stdout.slice(start));
  errors += issues.numErrors;
  warnings += issues.numWarnings - issues.messages.filter((m) => m.code === AUTHORED).length;
  for (const { severity, code, message, pointer } of issues.messages) {
    if (severity < 2 && code !== AUTHORED) console.log(`${severity ? "warning" : "error"} ${file} ${pointer ?? ""} ${code}: ${message}`);
  }
}
fs.rmSync(dir, { recursive: true });
console.log(`${files.length} GLBs, ${errors} errors, ${warnings} warnings`);
if (tests.status !== 0) console.log("Tests failed, see above");
process.exitCode = errors || warnings || tests.status !== 0 ? 1 : 0;

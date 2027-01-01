// Preloaded by validate-glbs.mjs: saves every GLB that three's exporter, and so khr3, writes during a test run.
import { createHash } from "node:crypto";
import fs from "node:fs";
import path from "node:path";
import { GLTFExporter } from "three/addons/exporters/GLTFExporter.js";

const { parseAsync } = GLTFExporter.prototype;
const suite = path.basename(process.argv[1] ?? "node", ".test.mjs");
GLTFExporter.prototype.parseAsync = async function (...args) {
  const result = await parseAsync.apply(this, args);
  if (result instanceof ArrayBuffer) {
    const bytes = new Uint8Array(result);
    const id = createHash("sha1").update(bytes).digest("hex").slice(0, 10);
    fs.writeFileSync(path.join(process.env.KHR3_GLB_DIR, `${suite}-${id}.glb`), bytes);
  }
  return result;
};

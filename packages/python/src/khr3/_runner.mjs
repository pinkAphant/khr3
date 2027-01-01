// Runs with `node --input-type=module --eval` from a directory whose node_modules holds
// @khr3/cad, so these imports load the installed KHR3 packages, not a bundled copy.
import { existsSync, readFileSync, realpathSync } from "node:fs";
import { dirname, join } from "node:path";
import { createInterface } from "node:readline";
import { fileURLToPath, pathToFileURL } from "node:url";
import { compileCadDocument } from "@khr3/cad";
import cad from "@khr3/cad/package.json" with { type: "json" };

// @khr3/core is @khr3/cad's dependency, so find it the way @khr3/cad does: in the nearest
// node_modules above @khr3/cad's real directory, nested or hoisted.
const cadDir = dirname(realpathSync(fileURLToPath(import.meta.resolve("@khr3/cad/package.json"))));
function fromCore(subpath) {
    for (let dir = cadDir; ; dir = dirname(dir)) {
        const core = join(dir, "node_modules", "@khr3", "core");
        if (existsSync(join(core, "package.json"))) {
            const target = JSON.parse(readFileSync(join(core, "package.json"), "utf8")).exports?.[subpath];
            const file = typeof target === "string" ? target : target?.import;
            if (!file) throw Error(`@khr3/core in ${core} does not export ${subpath}`);
            return import(pathToFileURL(join(core, file)).href);
        }
        if (dirname(dir) === dir) throw Error(`@khr3/cad in ${cadDir} cannot find @khr3/core`);
    }
}
const { validateKhrGlb } = await fromCore("./glb");
const { disposeSceneResources } = await fromCore("./bundle");

// The first line says the compiler is ready and names its @khr3/cad version. Then one
// request per line; each response header precedes exactly length binary bytes.
if (Number(process.versions.node.split(".")[0]) < 22) throw Error("KHR3 needs Node.js 22+");
process.stdout.write(JSON.stringify({ version: cad.version }) + "\n");
for await (const line of createInterface({ input: process.stdin })) {
    let compiled;
    try {
        const [document, overrides] = JSON.parse(line);
        compiled = compileCadDocument(document, overrides);
        const bytes = await compiled.toGlb();
        const { valid, issues } = validateKhrGlb(bytes);
        if (!valid) throw Error(issues.join("\n"));
        process.stdout.write(JSON.stringify({ length: bytes.byteLength }) + "\n");
        process.stdout.write(new Uint8Array(bytes));
    } catch (error) {
        process.stdout.write(JSON.stringify({ error: error.message }) + "\n");
    } finally {
        if (compiled) disposeSceneResources(compiled.scene);
    }
}

// Runs with `node --input-type=module --eval` from a directory whose node_modules holds
// @khr3/cad, so these imports load the installed KHR3 packages, not a bundled copy.
import { createInterface } from "node:readline";
import { compileCadDocument } from "@khr3/cad";
import { validateKhrGlb } from "@khr3/core/glb";
import { disposeSceneResources } from "@khr3/core/bundle";
import cad from "@khr3/cad/package.json" with { type: "json" };

// The first line names the @khr3/cad version. Then one request per line; each response
// header precedes exactly length binary bytes.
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

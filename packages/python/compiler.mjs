import { createInterface } from "node:readline";
import { compileCadDocument } from "@khr3/cad";
import { validateKhrGlb } from "@khr3/core/glb";
import { disposeSceneResources } from "@khr3/core/bundle";

// One request per line. Each response header precedes exactly length binary bytes.
if (Number(process.versions.node.split(".")[0]) < 22) throw Error("KHR3 needs Node.js 22+");
for await (const line of createInterface({input: process.stdin})) {
    let compiled;
    try {
        const [document, overrides] = JSON.parse(line);
        compiled = compileCadDocument(document, overrides);
        const bytes = await compiled.toGlb();
        const {valid, issues} = validateKhrGlb(bytes);
        if (!valid) throw Error(issues.join("\n"));
        process.stdout.write(JSON.stringify({length: bytes.byteLength}) + "\n");
        process.stdout.write(new Uint8Array(bytes));
    } catch (error) {
        process.stdout.write(JSON.stringify({error: error.message}) + "\n");
    } finally {
        if (compiled) disposeSceneResources(compiled.scene);
    }
}

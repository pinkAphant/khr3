import test from "node:test";
import assert from "node:assert/strict";
import { packJsonToGlb, parseGlbJson, patchGlbJsonChunk, validateKhrGlb } from "@khr3/core/glb";

test("read, validate and edit GLB subviews without changing their source", () => {
  const doc = { asset: { version: "2.0" }, scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: "Hull" }] };
  const glb = packJsonToGlb(doc);
  const padded = new Uint8Array(glb.byteLength + 12);
  padded.set(new Uint8Array(glb), 4);
  const view = padded.subarray(4, 4 + glb.byteLength);
  assert.ok(validateKhrGlb(view).valid);
  const edited = patchGlbJsonChunk(view, json => { json.nodes[0].name = "New hull"; });
  assert.equal(parseGlbJson(edited).nodes[0].name, "New hull");
  assert.deepEqual(parseGlbJson(view), doc);
  assert.throws(() => parseGlbJson(view.subarray(1)));
});

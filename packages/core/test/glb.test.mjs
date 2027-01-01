import test from "node:test";
import assert from "node:assert/strict";
import { packJsonToGlb, parseGlbJson, patchGlbJsonChunk } from "@khr3/core/glb";

test("read and edit GLB subviews without changing their source or the chunks after the JSON", () => {
  const doc = { asset: { version: "2.0" }, scene: 0, scenes: [{ nodes: [0] }], nodes: [{ name: "Hull" }] };
  const bin = new Uint8Array([4, 0, 0, 0, 0x42, 0x49, 0x4e, 0, 1, 2, 3, 4]);
  const glb = packJsonToGlb(doc, bin);
  const padded = new Uint8Array(glb.byteLength + 12);
  padded.set(new Uint8Array(glb), 4);
  const view = padded.subarray(4, 4 + glb.byteLength);
  const edited = patchGlbJsonChunk(view, (json) => { json.nodes[0].name = "A longer hull name"; });
  assert.equal(parseGlbJson(edited).nodes[0].name, "A longer hull name");
  assert.deepEqual(new Uint8Array(edited).slice(-bin.length), bin);
  assert.deepEqual(parseGlbJson(view), doc);
});

test("a damaged container is refused", () => {
  const good = new Uint8Array(packJsonToGlb({ asset: { version: "2.0" } }));
  const broken = (edit) => { const copy = good.slice(); edit(new DataView(copy.buffer)); return copy; };
  const cases = {
    shorter: good.subarray(0, 11),
    magic: broken((v) => v.setUint32(0, 1, true)),
    version: broken((v) => v.setUint32(4, 1, true)),
    length: broken((v) => v.setUint32(8, 999, true)),
    "JSON chunk": broken((v) => v.setUint32(16, 1, true)),
    Truncated: broken((v) => v.setUint32(12, good.length, true)),
    Malformed: broken((v) => v.setUint8(20, 0x21)),
  };
  for (const [name, bytes] of Object.entries(cases)) assert.throws(() => parseGlbJson(bytes), new RegExp(name), name);
  const twoBins = packJsonToGlb({}, new Uint8Array([0, 0, 0, 0, 0x42, 0x49, 0x4e, 0, 0, 0, 0, 0, 0x42, 0x49, 0x4e, 0]));
  assert.throws(() => parseGlbJson(twoBins), /Misplaced/);
});

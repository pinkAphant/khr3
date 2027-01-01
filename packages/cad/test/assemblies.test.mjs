import assert from "node:assert/strict";
import test from "node:test";
import { buildWeldedGraph } from "@khr3/cad/skinning";

test("coincident garment seams share a single neighborhood",()=>{
    const graph=buildWeldedGraph([0,0,0, 1,0,0, 1,1,0, 0,0,0, 1,1,0, 0,1,0],null);
    assert.equal(graph.cCount,4);
    assert.equal(graph.canonOf[0],graph.canonOf[3]);
    assert.equal(graph.adj[graph.canonOf[0]].length,3);
});

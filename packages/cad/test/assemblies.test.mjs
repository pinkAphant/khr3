import assert from "node:assert/strict";
import test from "node:test";
import { Group, MeshStandardMaterial, Object3D, Vector3 } from "three";
import { buildNacaWingWithNestedFlap } from "@khr3/cad/aero";
import { panelPartitions } from "@khr3/cad/drawing";
import { buildCadPropellerGeometry } from "@khr3/cad/fittings";
import { buildWeldedGraph } from "@khr3/cad/skinning";
import { placeAssemblySockets } from "@khr3/cad/mechanics";
import { collectCanonicalSockets } from "@khr3/core/bundle";

test("wing and hinged control surface retain a common indexed drawing", () => {
    const material = new MeshStandardMaterial();
    const {wingGroup, flapGroup, flapPivotWorld} = buildNacaWingWithNestedFlap({
        wingName:"airfoil", flapName:"flap", side:1, rootOriginWorld:[0,.5,.5],
        stationsLocal:[0,.25,1.6,2].map(x=>({x,y:.1*x,zLead:1-.1*x,zTrail:0,thicknessRatio:.12})),
        mats:{wing:material, wingTip:material, navPort:material, flap:material, strut:material},
    });
    const flap = panelPartitions(flapGroup).find(p=>p.tag==="flap");
    assert.ok(flap);
    assert.equal(panelPartitions(wingGroup)[0].source,flap.source);
    assert.deepEqual(flapGroup.position.toArray(),flapPivotWorld);
});

test("propeller blade count controls the number of lofted surfaces",()=>{
    const make = blades => buildCadPropellerGeometry({blades,radiusM:.4});
    const a=make(3), b=make(4);
    assert.ok(b.attributes.position.count>a.attributes.position.count);
    a.dispose();
    b.dispose();
});

test("coincident garment seams share a single neighborhood",()=>{
    const graph=buildWeldedGraph([0,0,0, 1,0,0, 1,1,0, 0,0,0, 1,1,0, 0,1,0],null);
    assert.equal(graph.cCount,4);
    assert.equal(graph.canonOf[0],graph.canonOf[3]);
    assert.equal(graph.adj[graph.canonOf[0]].length,3);
});

test("rotated parent and assembly offset do not displace edited sockets",()=>{
    const scene=new Group(), parent=new Group(), node=new Object3D();
    scene.position.x=9;
    scene.add(parent);
    parent.rotation.y=Math.PI/2;
    parent.add(node);
    node.name="Socket_Arm";
    const assembly={scene,...collectCanonicalSockets(scene)};
    placeAssemblySockets(assembly,{Socket_Arm:[3,1,0]});
    assert.deepEqual(assembly.sockets.Arm,[3,1,0]);
    assert.ok(node.getWorldPosition(new Vector3()).distanceTo(new Vector3(12,1,0))<1e-10);
});

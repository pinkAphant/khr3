import test from 'node:test';
import assert from 'node:assert/strict';
import { connectBranch, connectRoad, connectCrossing, buildRoadNetwork } from '@khr3/roads';
import { edgeSpan, latticePose, worldSockets } from '@khr3/c12';
import { segment2 } from 'math/shapes';

const terminal = (steps, side) => edgeSpan(worldSockets('Street', latticePose(0,steps))[side], side === 2);
const main = connectRoad(terminal(-126,0),terminal(126,2));
function crossing(angle=0,y=0,options={}) {
  const span = s => [-2,2].map(v=>[s*Math.cos(angle)+v*Math.sin(angle),
    typeof y==='function'?y(s):y,s*Math.sin(angle)-v*Math.cos(angle)]);
  return connectRoad(span(-30),span(30),options);
}

function verifyMesh(mesh) {
  const { positions,indices } = mesh;
  const point = i=>[positions[3*i],positions[3*i+2]];
  const edgeCounts = new Map(), edges = [];
  for(let i=0;i<indices.length;i+=3) {
    const ids = Array.from(indices.slice(i,i+3));
    const [a,b,c] = ids.map(point);
    const area = (b[1]-a[1])*(c[0]-a[0])-(b[0]-a[0])*(c[1]-a[1]);
    assert.ok(area>1e-8,'upward nonzero triangle');
    const x=(a[0]+b[0]+c[0])/3, z=(a[1]+b[1]+c[1])/3;
    const y=ids.reduce((sum,j)=>sum+positions[j*3+1],0)/3;
    const heights=mesh.heightsAt(x,z);
    assert.equal(heights.length,1);
    assert.ok(Math.abs(heights[0]-y)<1e-6);
    for(let j=0;j<3;j++) {
      const p=ids[j],q=ids[(j+1)%3];
      const key=[Math.min(p,q),Math.max(p,q)].join('/');
      if(!edgeCounts.has(key)) edges.push([p,q]);
      edgeCounts.set(key,(edgeCounts.get(key)??0)+1);
    }
  }
  const degree=new Map();
  for (const [key,n] of edgeCounts) {
    assert.ok(n<=2,'non-manifold edge');
    if(n===1) for (const v of key.split('/')) degree.set(v,(degree.get(v)??0)+1);
  }
  assert.ok([...degree.values()].every(n=>n===2),'unpaired seam');
  assert.equal(positions.length/3-edges.length+indices.length/3,1,'single connected pavement disk');
  for (let i=0;i<edges.length;i++) {
    const [a,b] = edges[i];
    for (let j=0;j<i;j++) {
      const [c,d]=edges[j];
      if(a===c || a===d || b===c || b===d) continue;
      assert.ok(!segment2.intersects(point(a),point(b),point(c),point(d)),'overlapping triangles');
    }
  }
}

for(const mode of ['T','four-way','oblique','curved','graded and banked']) {
  test('C12 street terminals and '+mode+' junction share continuous pavement',()=>{
    const across = mode==='curved'?crossing(0,0,{wander:1,controlSpacing:15}) :
      mode==='graded and banked'?crossing(0,s=>s/25,{bank:t=>0.03*Math.sin(Math.PI*t)}) :
      crossing(mode==='oblique'?0.4:0);
    const link = mode==='T'?connectBranch(main,'left',28,32,across.at(across.length).edges):
      connectCrossing(main,across);
    const compile=()=>buildRoadNetwork([main,link.branch],[link]);
    const mesh=compile();
    verifyMesh(mesh);
    assert.deepEqual(mesh.positions,compile().positions);
    assert.deepEqual(mesh.indices,compile().indices);
    assert.ok(mesh.reachable(main).has(link.branch));
    assert.ok(mesh.contains(0,0));
    assert.ok(mesh.intersects([[-1,-1],[1,-1],[1,1],[-1,1]]));
    if (mode==='T'||mode==='four-way') {
      assert.ok(mesh.contains(1.7,2.2),'fillet fills the space between approaches');
      assert.ok(!mesh.contains(3.4,3.8));
      const footprint=[[4,10],[5,10],[5,11],[4,11]];
      assert.equal(mesh.clearance(footprint),2.5);
      assert.equal(mesh.intersects(footprint,2.5),true);
      assert.equal(mesh.intersects(footprint,2.4),false);
      const removed=buildRoadNetwork([main]);
      assert.equal(removed.contains(1.7,2.2),false);
      assert.ok(!removed.reachable(main).has(link.branch));
    }
  });
}

test('network rejects undefined crossing order, malformed footprints and Float32 overflow',()=>{
  assert.throws(()=>connectCrossing(main,crossing(),{nearS:NaN}),RangeError);
  assert.throws(()=>buildRoadNetwork([main]).clearance([[0,0],[1],[0,1]]),RangeError);
  const high=crossing(0,1e40);
  assert.throws(()=>buildRoadNetwork([high]),RangeError);
});

test('overpass preserves separate querying layers and graph components',()=>{
  const bridge=crossing(0,8);
  const network=buildRoadNetwork([main,bridge]);
  assert.deepEqual(network.heightsAt(0,0),[0,8]);
  assert.equal(network.reachable(main).has(bridge),false);
  assert.throws(()=>buildRoadNetwork([main,bridge],[connectCrossing(main,bridge)]));
});

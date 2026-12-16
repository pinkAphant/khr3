import test from 'node:test';
import assert from 'node:assert/strict';
import R from '@dimforge/rapier3d-compat';
import { connectCrossing, buildRoadNetwork, ConstraintError } from '@khr3/roads';
import { straight, curvedT, compile, crossing, fixtures } from './road-cases.mjs';

const orient=(a,b,c)=>(b[0]-a[0])*(c[2]-a[2])-(b[2]-a[2])*(c[0]-a[0]);
const cyclic=(t,i)=>t[(i+1)%3];
// Strict separating-axis test. Edge/vertex contacts are allowed.
const separated=(a,b)=>a.some((p,i)=>b.every(q=>orient(p,cyclic(a,i),q)>=-1e-9));

function checkSurface(net) {
  const {positions:p,indices:idx}=net;
  const point=i=>Array.from(p.subarray(i*3,i*3+3));
  const counts=new Map(), triangles=[];
  const key=(i,j)=>Math.min(i,j)+':'+Math.max(i,j);
  for(let j=0;j<idx.length;j+=3) {
    const ids=Array.from(idx.slice(j,j+3)), t=ids.map(point);
    assert.ok(orient(...t)<-1e-9,'upward, nondegenerate face '+j/3);
    ids.forEach((a,i)=>{ const k=key(a,cyclic(ids,i)); counts.set(k,1+(counts.get(k)??0)); });
    const [x,y,z]=[0,1,2].map(k=>(t[0][k]+t[1][k]+t[2][k])/3);
    assert.ok(net.heightsAt(x,z).some(h=>Math.abs(h-y)<1e-6));
    if(net.junctions.length) for(const other of triangles)
      assert.ok(separated(t,other)||separated(other,t),'overlapping triangle interiors');
    triangles.push(t);
  }
  assert.ok([...counts.values()].every(n=>n<=2));
  for (const j of net.junctions) for(const s of j.seams) {
    const ids=s.edges.map(edge=>{
      const matches=[];
      for(let i=0;i<p.length/3;i++)
        if(edge.every((v,k)=>Math.fround(v)===p[i*3+k])) matches.push(i);
      assert.equal(matches.length,1,'each seam endpoint has one vertex');
      return matches[0];
    });
    assert.equal(counts.get(key(...ids)),2,'seam has exactly two incident faces');
  }
}

for(const side of ['left','right']) test('curved T, '+side,()=>{
  const link=curvedT(side), net=compile(link);
  const {host,hostS,branch}=link;
  assert.equal(net.junctions[0].seams.length,3);
  assert.ok(net.reachable(host).has(branch));
  const mid=host.at(hostS);
  for(let r=0;r<8;r+=.01) {
    const [x,,z]=mid.pos.map((v,i)=>v+(side==='left'?1:-1)*r*mid.left[i]);
    assert.ok(net.contains(x,z));
    assert.ok(net.distanceToEdge(x,z)<-2.8);
  }
  checkSurface(net);
  const again=compile(link);
  assert.deepEqual(again.positions,net.positions);
  assert.deepEqual(again.indices,net.indices);
});

for(const dz of [0,44]) test('banked unequal crossing, dz='+dz,()=>{
  const link=crossing(64,dz), net=compile(link);
  assert.equal(net.junctions[0].seams.length,4);
  checkSurface(net);
  const patch=[[19,dz*20/64],[21,dz*20/64],[20,dz*20/64+1]];
  assert.ok(net.intersects(patch));
  const removed=buildRoadNetwork([link.host]);
  assert.ok(!removed.intersects(patch));
  assert.equal(removed.reachable(link.host).size,1);
  assert.ok(removed.intersects(patch,15));
  assert.deepEqual(compile(link).positions,net.positions);
});

test('short and acute crossings reject infeasible trims and keep valid approaches sealed',()=>{
  const host=straight(0,-50,0,100);
  const cross=(x,z)=>compile(connectCrossing(host,straight(-x,-z,2*x,2*z)));
  assert.throws(()=>cross(5,0),ConstraintError);
  assert.throws(()=>cross(10,50),ConstraintError);
  checkSurface(cross(6,0));
  checkSurface(cross(10,20));
});

test('bridge layers and declared links',()=>{
  const a=straight(0,-25,0,50), b=straight(-25,0,50,0,3,6);
  const net=buildRoadNetwork([a,b]);
  assert.deepEqual(net.heightsAt(0,0),[0,6]);
  assert.ok(!net.reachable(a).has(b));
  assert.throws(()=>buildRoadNetwork([a,b],[connectCrossing(a,b)]),ConstraintError);
});

test('terrain samples stay deterministic and within the grade envelope',()=>{
  const solve=()=>straight(0,0,0,100,3,3,2,{sampleHeight:(x,z)=>10*Math.sin(z),maxGrade:.08});
  const a=solve();
  assert.deepEqual(a.samples,solve().samples);
  assert.equal(a.at(0).grade,0);
  assert.equal(a.at(a.length).grade,0);
  assert.ok(a.samples.some(s=>s.pos[1]<3));
  for(let i=1;i<a.samples.length;i++) {
    const p=a.samples[i-1],q=a.samples[i];
    assert.ok(Math.abs(q.pos[1]-p.pos[1])<=.08*(q.s-p.s)+1e-8);
  }
});

test('Rapier trimesh and pavement agree through every junction',async()=>{
  await R.init();
  for(const [name,net] of Object.entries(fixtures())) {
    const w=new R.World({x:0,y:-9.81,z:0});
    try {
      w.createCollider(R.ColliderDesc.trimesh(net.positions,net.indices,R.TriMeshFlags.FIX_INTERNAL_EDGES));
      w.step();
      const [cx,,cz]=net.junctions[0]?.center??[0,0,0];
      for(let i=-9;i<9;i++) for(let k=-9;k<9;k++) {
        const x=cx+i+.13,z=cz+k+.21;
        const hit=w.castRay(new R.Ray({x,y:20,z},{x:0,y:-1,z:0}),40,true);
        const y=net.heightsAt(x,z).at(-1);
        assert.equal(!!hit,y!==undefined,name+' '+x+','+z);
        if(hit) assert.ok(Math.abs(y-(20-hit.timeOfImpact))<1e-4);
      }
    } finally { w.free(); }
  }
});

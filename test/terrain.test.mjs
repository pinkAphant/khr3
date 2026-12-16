import assert from 'node:assert/strict';
import test from 'node:test';
import R from '@dimforge/rapier3d-compat';
import { makeTerrain, height, sampleRapierHeightfield, terrainSurface, terrainMesh,
  terrainNormal, canPlaceOnTerrain } from '@khr3/world';

const grid = {columns:6,rows:4,originX:-4,originZ:5,spacing:2};
const flat = () => makeTerrain(99,{...grid,amplitude:0});
const limits = {maxSlope:.5,maxElevationDifference:.4};
const area = [[-3.8,5.1],[5.8,5.1],[5.8,10.9],[-3.8,10.9]];

test('seeded terrain shares tile borders and mesh vertices',()=>{
  const a=makeTerrain(1,grid), b=makeTerrain(1,{...grid,originX:6});
  assert.deepEqual(a,makeTerrain(1,grid));
  assert.notDeepEqual(a.heights,makeTerrain(2,grid).heights);
  const left=terrainMesh(a), right=terrainMesh(b);
  for(let i=0;i<grid.rows;i++) {
    const j=(i*6+5)*3;
    assert.deepEqual(left.positions.slice(j,j+3),right.positions.slice(i*18,i*18+3));
  }
  for(let i=0;i<left.faceNormals.length;i+=3)
    assert.ok(Math.abs(Math.hypot(...left.faceNormals.slice(i,i+3))-1)<1e-6 && left.faceNormals[i+1]>0);
});

test('interior edits affect whole-footprint checks including concave boundaries',()=>{
  const m=flat();
  assert.ok(canPlaceOnTerrain(m,area,limits));
  m.heights[8]=3;
  assert.equal(terrainSurface(m,0,7).height,3);
  assert.equal(sampleRapierHeightfield(m)[9],3);
  assert.equal(terrainMesh(m).positions[25],3);
  assert.ok(!canPlaceOnTerrain(m,area,{...limits,maxSlope:Math.PI/2}));
  assert.ok(!canPlaceOnTerrain(m,area,{...limits,maxElevationDifference:4}));
  const notch=[[-4,5],[-2,5],[-2,9],[2,9],[2,5],[6,5],[6,11],[-4,11]];
  assert.ok(canPlaceOnTerrain(m,notch,limits));
  assert.ok(!canPlaceOnTerrain(m,[[-5,5],[1,6],[0,7]],limits));
  assert.throws(()=>canPlaceOnTerrain(m,area,{...limits,maxSlope:-1}),RangeError);
  assert.throws(()=>canPlaceOnTerrain(m,[[0,6],[2,8],[2,6],[0,8]],limits),RangeError);
  m.heights[8]=0;
  assert.ok(canPlaceOnTerrain(m,area,limits));
});

test('nonplanar cells use Rapier diagonal, exact clipping and column order',async()=>{
  await R.init();
  const m=flat();
  m.heights[7]=4;
  m.heights[15]=-1;
  m.heights[23]=2;
  assert.equal(height(m,-3,6),0);
  assert.equal(terrainSurface(m,-3,6).height,0);
  assert.equal(terrainNormal(m,-3.5,5.5)[1],1);
  assert.ok(canPlaceOnTerrain(m,[[-4,5],[-2.1,5],[-4,6.9]],limits));
  assert.ok(!canPlaceOnTerrain(m,[[-4,5],[-2.1,5],[-2.1,6.9]],limits));
  const w=new R.World({x:0,y:-9.81,z:0});
  try {
    w.createCollider(R.ColliderDesc.heightfield(3,5,sampleRapierHeightfield(m),{x:10,y:1,z:6})
      .setTranslation(1,0,8));
    w.step();
    for (let x=-3.9;x<6;x+=.37) for(let z=5.17;z<11;z+=.49) {
      const hit=w.castRayAndGetNormal(new R.Ray({x,y:10,z},{x:0,y:-1,z:0}),20,true);
      const s=terrainSurface(m,x,z);
      assert.equal(height(m,x,z),s.height);
      assert.ok(Math.abs(s.height-10+hit.timeOfImpact)<1e-5);
      if(Math.abs((x+4)%2+(z-5)%2-2)>1e-5 && Math.abs((x+4)%2)>1e-5 && Math.abs((z-5)%2)>1e-5)
        assert.ok(Math.hypot(...['x','y','z'].map((k,i)=>hit.normal[k]-s.normal[i]))<1e-5);
    }
  } finally { w.free(); }
});

test('Rapier samples require whole grid dimensions even when the buffer length matches', () => {
  for (const [columns, rows] of [[1.5, 4], [4, 1.5], [1, 6], [6, 1], [2, 0]]) {
    const map = {...grid, columns, rows, heights:new Float32Array(columns * rows)};
    assert.throws(() => sampleRapierHeightfield(map), RangeError);
  }
});

test('terrain meshes reject overflow and coincident Float32 columns before emitting faces', () => {
  for (const originX of [1e40, 2**28]) assert.throws(()=>terrainMesh({...flat(),originX}),RangeError);
  assert.throws(()=>terrainMesh({...flat(),originZ:2**28}),RangeError);
  assert.throws(()=>terrainMesh({...flat(),columns:1.5,rows:16}),RangeError);
});

test('nonfinite edits cannot reach Rapier', () => {
  const m = flat();
  m.heights[3] = NaN;
  assert.throws(() => sampleRapierHeightfield(m), RangeError);
  assert.throws(() => terrainMesh(m), RangeError);
});

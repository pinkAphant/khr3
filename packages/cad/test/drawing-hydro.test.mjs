import test from 'node:test';
import assert from 'node:assert/strict';
import { createDrawingCompiler } from '@khr3/cad/ascii';
import { Submerged, sphereSubmerged } from '@khr3/cad/hydro';
import { buildHullLoft, hullStations } from '@khr3/cad/hull';
import { cadBox } from '@khr3/cad/parts';
import { recipeMassKg } from '@khr3/cad/mass';
import { Mesh } from 'three';

test('a bisected sphere displaces a hemisphere about its own pressure axis', () => {
  const out = sphereSubmerged(2, 1, 0, 0, 0, new Submerged());
  assert.equal(out.volume, 16 * Math.PI / 3);
  assert.equal(out.cx, -0.75);
  assert.equal(out.capArea, 4 * Math.PI);
  assert.equal(sphereSubmerged(2, 1, 0, 0, -2, out).volume, 0);
  assert.equal(out.cx, 0);
});

test('beam edits propagate to hull displacement cells and preserve deck height', () => {
  const stock = [-1, 0, 1].map(z => ({z, width: 1, chineWidth: 0.7, bottomY: -1, chineY: -0.6, sheerY: 0.25}));
  const volume = (beamScale, lengthScale = 1) => {
    const stations = hullStations(stock, { beamScale, lengthScale });
    assert.equal(stations[1].sheerY, 0.25);
    const hull = buildHullLoft({id:'barge', stations});
    return hull.displacementCells.reduce((total, cell) => total + cell.volume, 0);
  };
  const v = volume(1);
  // Station widths snap independently to the fabrication grid. Length is
  // exactly representable, so doubling it must double the volume exactly.
  assert.equal(volume(1, 2), 2 * v);
  assert.equal(v, 3.5194091796875);
  assert.equal(volume(2), 7.0152587890625);
});

test('closed colored parts retain density under dimensional edits', () => {
  const box = width => new Mesh(cadBox(width, 1, 1, 0, 0, 0, 0xff0000));
  assert.ok(Math.abs(recipeMassKg(200, box(1), box(3)) - 600) < 1e-6);
});

test('isolated drawing libraries lower semantic glyphs into CAD at the requested pitch', () => {
  let radius;
  const compiler = createDrawingCompiler({'🔵':{name:'ball',ascii:['(o)'], solids(scale) {
    radius = scale;
    return [{kind:'sphere', radius}];
  }}});
  const report = compiler.compileAsc2KhrWithReport('🔵', {cellWidthM:0.2});
  assert.equal(report.expandedAscii, '(o)');
  assert.equal(radius, 0.2 * 1.15);
  assert.equal(createDrawingCompiler().expandEmojiMacrosToAscii('🔵'), '🔵');
});

import { buildCells, equilibriumWaterline, submergedDiskFraction } from '@khr3/cad/hydro';
test('waterline accounts for mass, density and reserve displacement', () => {
    const cells = buildCells([{shape:{type:'box',size:[1,2,1]}}]);
    assert.ok(Math.abs(equilibriumWaterline(cells,500)+0.5)<1e-10);
    assert.ok(Math.abs(equilibriumWaterline(cells,500,500))<1e-10);
    assert.throws(()=>equilibriumWaterline(cells,2100),/displacement/);
});
test('inclined disk immersion uses the actual circular segment', () => {
    assert.equal(submergedDiskFraction(0,1),0.5);
    assert.equal(submergedDiskFraction(-0.1,1,1),0);
    assert.equal(submergedDiskFraction(0.1,1,-1),1);
    assert.ok(Math.abs(submergedDiskFraction(-1,2)-(1/3-Math.sqrt(3)/(4*Math.PI)))<1e-12);
    assert.throws(()=>submergedDiskFraction(1,0));
});

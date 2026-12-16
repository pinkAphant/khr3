import { createServer } from 'vite';
import { chromium } from 'playwright';
import { readFileSync, existsSync } from 'node:fs';
import { resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import assert from 'node:assert/strict';
const assets = resolve(process.env.KHR3_ASSETS ?? '../Kolmo/site/public/house');
const root = resolve(process.argv[2] || fileURLToPath(new URL('.', import.meta.url)));
const server = await createServer({
  root, configFile:false, publicDir:false, server:{host:'127.0.0.1',port:process.env.KHR3_SERVE ? 5184 : 0},
  resolve:process.argv[2] ? {} : { alias: { '/examples':resolve('examples'), './road-cases.mjs':resolve('test/road-cases.mjs'), '@khr3/core/react':resolve('dist/react.js') } },
  plugins:[{ name:'fixtures', configureServer(s) {
    s.middlewares.use((req, res, next) => {
      if (!/^\/c12_elevator_(3x3|6x6)\.glb$/.test(req.url)) return next();
      const file = resolve(assets, req.url.slice(1));
      if (!existsSync(file)) {
        console.error('Missing GLB fixture:', file);
        res.statusCode = 404;
        return res.end('Missing GLB fixture. Check KHR3_ASSETS.');
      }
      res.setHeader('Content-Type','model/gltf-binary');
      res.end(readFileSync(file));
    });
  }}],
});
await server.listen();
const url = server.resolvedUrls.local[0];
console.log(url);
if (process.env.KHR3_SERVE) await new Promise(() => {});
let browser;
try {
  browser = await chromium.launch({
    executablePath: process.env.KHR3_CHROME,
    channel: !process.env.KHR3_CHROME && !existsSync(chromium.executablePath()) ? 'chrome' : undefined,
    args:['--enable-unsafe-swiftshader'],
  });
  const roads = await browser.newPage({viewport:{width:1320,height:900}});
  const roadErrors = [];
  roads.on('pageerror', e => { console.error(e); roadErrors.push(e.message); });
  await roads.goto(url+'roads.html');
  for (const mode of ['Overhead','Wireframe','Grazing']) {
    await roads.getByRole('button',{name:mode}).click();
    await roads.waitForFunction(view=>document.querySelector('main').dataset.mode===view,mode);
    assert.equal(await roads.locator('section').count(),6);
    if (process.env.KHR3_SHOTS)
      await roads.screenshot({path:resolve(process.env.KHR3_SHOTS,'roads-'+mode+'.png')});
  }
  assert.deepEqual(roadErrors,[]);
  await roads.close();
  const playground = await browser.newPage({viewport:{width:1080,height:740}});
  const issues = [];
  playground.on('pageerror', error => { console.error(error); issues.push(error.message); });
  playground.on('console', msg => {
    if (msg.type() === 'error') { console.error(msg.text()); issues.push(msg.text()); }
    if (msg.type() === 'warning') console.warn(msg.text());
  });
  await playground.goto(url);
  const click = name => playground.getByRole('button',{name,exact:true}).click();
  // Read the composited canvas. DOM controls and live physics can both work with a blank scene.
  async function checkPreview(label) {
    const png = await playground.locator('canvas').screenshot();
    if (process.env.KHR3_SHOTS)
      await playground.screenshot({path:resolve(process.env.KHR3_SHOTS,label+'.png')});
    const visible = await playground.evaluate(async data => {
      const bitmap = await createImageBitmap(await (await fetch(data)).blob());
      const ctx = new OffscreenCanvas(128, 96).getContext('2d');
      ctx.drawImage(bitmap, 0, 0, 128, 96);
      bitmap.close();
      const pixels = ctx.getImageData(0, 0, 128, 96).data;
      let count = 0;
      for (let i = 0; i < pixels.length; i += 4)
        if (Math.abs(pixels[i] - pixels[0]) + Math.abs(pixels[i+1] - pixels[1]) +
            Math.abs(pixels[i+2] - pixels[2]) > 48) count++;
      return count;
    }, 'data:image/png;base64,' + png.toString('base64'));
    assert.ok(visible > 120, label + ' rendered only ' + visible + ' foreground pixels');
  }
  for (const [name, component] of Object.entries({core:'Elevator',c12:'Construction',roads:'Roads',world:'Terrain'})) {
    await click(name);
    await click('Source');
    assert.match(await playground.locator('code').innerText(),new RegExp('function '+component));
    await click('Source');
    if (name === 'core') {
      await click('3 m');
      await playground.waitForFunction(()=>parseFloat(document.querySelector('output').value)>2.5);
      await checkPreview('core-small');
      await click('Doors');
      const loaded = playground.waitForResponse(url+'c12_elevator_6x6.glb');
      await playground.getByRole('combobox').selectOption('6x6');
      assert.ok((await loaded).ok());
      await playground.waitForFunction(()=>parseFloat(document.querySelector('output').value)<1);
      await playground.waitForFunction(()=>parseFloat(document.querySelector('output').value)>2.5);
    }
    if (name === 'roads') await click('Crossing');
    if (name === 'world' || name === 'roads') {
      assert.equal(await playground.getByRole('button',{name:'Wireframe'}).getAttribute('aria-pressed'),'false');
      await checkPreview(name+'-solid');
      await click('Wireframe');
    }
    if (name !== 'core') await playground.getByRole('slider').first().press('ArrowLeft');
    await click('Reset view');
    await checkPreview(name);
  }
  assert.deepEqual(issues,[]);
  await playground.close();
  for (const size of ['3x3','6x6']) {
    const page = await browser.newPage({ viewport:{width:1000,height:720} });
    page.on('pageerror', e=>console.error(e));
    page.on('console', m=> { if (m.type()==='error') console.error(m.text()); });
    let requests = 0;
    const errors = [];
    page.on('request', r => { if (r.url().endsWith('.glb')) requests++; });
    page.on('pageerror', e=>errors.push(e.message));
    const file = 'c12_elevator_'+size+'.glb';
    const response = page.waitForResponse(url+file);
    await page.goto(url+'?test&size='+size);
    await page.waitForFunction(()=>window.bench?.counts?.()[1]===2);
    const counts = async n => {
      await page.evaluate(n=>bench.mount(n),n);
      await page.waitForFunction(n=>bench.counts()[2]===15*n,n);
      assert.deepEqual(await page.evaluate(()=>bench.counts()),[2+16*n,2+44*n,15*n]);
    };
    await counts(1);
    assert.ok((await (await response).body()).equals(readFileSync(resolve(assets,file))),
      'Browser GLB should match the selected asset on disk');
    await page.mouse.move(570,450);
    await page.mouse.down();
    await page.mouse.move(570,370,{steps:8});
    await page.mouse.up();
    assert.ok(await page.evaluate(() => bench.camera.position.y >= 0.1), 'Orbit went under the floor');
    await page.getByRole('button',{name:'Reset view'}).click();
    const trip = await page.evaluate(() => {
      const {step, travel, rider, lift, handles, api} = bench;
      step(90);
      const box = rider.current;
      const platform = handles[0].current.getBody('elevator_lift').collider(0);
      const legs = [];
      for (const stop of [6,0,3,6,3,0]) {
        lift(stop);
        let minGap = Infinity, maxGap = -Infinity, missed = 0;
        for (let frame = 0; frame < 360; frame++) {
          step(1);
          const gap = box.translation().y - travel() - 0.4;
          minGap = Math.min(minGap,gap);
          maxGap = Math.max(maxGap,gap);
          let touching = false;
          api.world.contactPair(box.collider(0),platform,m => {
            if (m.numSolverContacts() > 0) touching = true;
          });
          if (!touching) missed++;
        }
        legs.push({stop, minGap, maxGap, missed, y:travel()});
      }
      return legs;
    });
    for (const leg of trip) {
      assert.equal(leg.missed,0,JSON.stringify(leg));
      assert.ok(leg.minGap > -0.003 && leg.maxGap < 0.001,JSON.stringify(leg));
      assert.ok(Math.abs(leg.y-leg.stop) < 0.04,JSON.stringify(leg));
    }
    console.log(size,trip);
    const result = await page.evaluate(()=>{
      const {api,handles,bundles,step,travel,lift,alignment} = bench;
      const body = handles[0].current.getBody('elevator_lift');
      const liftJoint = handles[0].current.getJoint('elevator_lift');
      const geometry = bundles[0].bodies.find(b=>b.nodeName==='elevator_lift').object.geometry;
      if (!geometry || !geometry.attributes.position.count) throw Error('Missing floor mesh');
      bench.geometry = geometry;
      bench.disposed = 0;
      geometry.addEventListener('dispose',()=>bench.disposed++);
      api.world.numSolverIterations=4;
      lift(3);
      step(540);
      const atRest=travel();
      api.world.gravity.y=0;
      api.world.forEachRigidBody(b=>b.wakeUp());
      step(360);
      const zeroG=travel();
      api.world.gravity.y=-9.81;
      api.world.numSolverIterations=32;
      api.world.forEachRigidBody(b=>b.wakeUp());
      step(360);
      return { atRest, zeroG, refined:travel(), mass:body.mass(),error:alignment(0),
        limits:[liftJoint.limitsMin(),liftJoint.limitsMax()], joints:handles[0].current.jointNames.length };
    });
    console.log(size,result);
    assert.deepEqual(result.limits,[0,6]);
    assert.equal(result.joints,15);
    assert.ok(Math.abs(result.atRest-3)<0.3 && Math.abs(result.zeroG-3)<0.002);
    assert.ok(Math.abs(result.refined-3) <= Math.abs(result.atRest-3)+0.001);
    assert.ok(Math.abs(result.refined-3)<0.04 && result.error<0.001);
    await counts(2);
    const ride = await page.evaluate(()=>{
      const {api, handles, rider, lift, doors, step, alignment, travel} = bench;
      const b = rider.current;
      step(60);
      const start=b.translation().y;
      lift(6);
      lift(3,1);
      doors(true,1);
      step(420);
      const high=travel(), end=b.translation().y;
      const second=travel(1);
      const opened = {};
      const h=handles[1].current;
      for (const name of h.jointNames.filter(n=>n.includes('door'))) {
        const j=h.getJoint(name);
        const goal=j.limitsMin() || j.limitsMax();
        const p=h.getBody(name).translation();
        opened[name]={goal, x:p.x,z:p.z};
      }
      const error=Math.max(alignment(0),alignment(1));
      doors(false,1);
      lift(0);
      step(420);
      const deltas=Object.entries(opened).map(([name,{goal,x,z}])=>{
        const p=h.getBody(name).translation();
        return [goal,p.z-z,p.x-x];
      });
      bench.old = [handles[0].current,handles[0].current.getBody('elevator_lift'),h.getJoint('elevator_lift')];
      return {start,end,high,second,low:travel(),other:travel(1),deltas,error};
    });
    console.log(size,ride);
    assert.ok(ride.high>5.95 && ride.high<6.02 && Math.abs(ride.low)<0.02);
    assert.ok(ride.end-ride.start>2.9 && Math.abs(ride.end-ride.high-0.4)<0.05);
    assert.ok(Math.abs(ride.second-3)<0.04 && Math.abs(ride.other-ride.second)<0.01);
    assert.ok(ride.error<0.002);
    assert.equal(ride.deltas.length,8);
    for (const [goal,dz,dx] of ride.deltas) {
      assert.ok(Math.abs(dz-goal)<0.01 && Math.abs(dx)<0.01);
      assert.ok(Math.abs(Math.abs(goal)-(size==='3x3'?0.6:1.2))<0.001);
    }
    await counts(0);
    assert.ok(await page.evaluate(()=>!bench.old[0].getBody('elevator_lift') && !bench.old[0].jointNames.length &&
      !bench.old[1].isValid() && !bench.old[2].isValid() && !bench.handles[0].current));
    await counts(1);
    assert.equal(requests,1);
    assert.ok(await page.evaluate(()=> {
      const current = bench.bundles[0].bodies.find(b=>b.nodeName==='elevator_lift').object.geometry;
      if (current !== bench.geometry || bench.disposed !== 0) return false;
      bench.clear();
      return bench.disposed === 0 && bench.handles[0].current.getBody('elevator_lift').isValid();
    }), 'Clearing the loader cache must keep the current mesh alive');
    assert.equal(await page.evaluate(()=>bench.disposed),0);
    await counts(0);
    await page.waitForFunction(()=>bench.disposed===1);
    await counts(1);
    assert.equal(requests,2);
    if (process.env.KHR3_SHOTS) {
      await page.evaluate(()=>{bench.lift(3);bench.step(250);});
      await page.waitForTimeout(250);
      await page.screenshot({path:resolve(process.env.KHR3_SHOTS,size+'.png')});
    }
    await counts(0);
    assert.deepEqual(errors,[]);
    await page.close();
  }
} finally { await browser?.close(); await server.close(); }

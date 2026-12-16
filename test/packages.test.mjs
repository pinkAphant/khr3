import test from 'node:test';
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdirSync, cpSync, copyFileSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

test('isolated npm consumers load every packaged entry and run integration tests', t => {
  const cwd = mkdtempSync(join(tmpdir(), 'khr3-consumer-'));
  t.after(() => rmSync(cwd, {recursive:true, force:true}));
  const lock = JSON.parse(readFileSync('package-lock.json')).packages;
  const version = name => name + '@' + lock['node_modules/' + name].version;
  const report = JSON.parse(execFileSync('npm', ['pack', '--json', '--ignore-scripts',
    '--workspaces', '--include-workspace-root', '--pack-destination', cwd]));
  // npm 12 keys workspace reports by package name. Earlier versions return an array.
  const packed = Object.values(report);
  assert.deepEqual(packed.map(p => p.name).sort(), ['@khr3/c12','@khr3/core','@khr3/roads','@khr3/world']);
  const roads = packed.find(p => p.name === '@khr3/roads');
  assert.ok(!roads.files.some(f => f.path.includes('/frontage.')), 'Roads must not ship lot planning');
  writeFileSync(join(cwd,'package.json'), '{"private":true,"type":"module"}');
  const run = (cmd, args, dir = cwd) => execFileSync(cmd, args, {cwd:dir, stdio:'inherit'});
  function runSuite(file) {
    // An inherited runner context makes Node skip nested --test invocations.
    const env = {...process.env};
    delete env.NODE_TEST_CONTEXT;
    const tap = execFileSync(process.execPath, ['--test', '--test-reporter=tap', file],
      {cwd, env, encoding:'utf8', stdio:['ignore','pipe','inherit']});
    assert.match(tap, /^# pass [1-9]\d*$/m, file + ' ran no passing tests');
    t.diagnostic(file + ' in packed consumer ' + tap.match(/^# pass .+$/m)[0]);
  }
  const install = (dir, ...args) => run('npm', ['install','--ignore-scripts','--no-audit','--no-fund','--prefer-offline', ...args], dir);
  // Each workspace must resolve in its own install without a sibling node_modules.
  for (const pkg of packed) {
    const paths = pkg.files.map(f => f.path);
    assert.ok(!paths.some(path => /(?:^|\/)(settlements|frontage)\./.test(path)), pkg.name);
    if (pkg.name === '@khr3/core') {
      assert.ok(!paths.some(path => /^dist\/(?:building|rapier|c12|core\/(?:bodyMass|assemblyPlan)|react\/(?:SceneSlots|context))[/\.]/.test(path)));
      continue;
    }
    const dir = join(cwd, pkg.name.split('/')[1]);
    mkdirSync(dir);
    writeFileSync(join(dir,'package.json'), '{"private":true,"type":"module"}');
    install(dir, '../' + pkg.filename);
    run(process.execPath, ['--input-type=module','-e', `
      import assert from 'node:assert/strict';
      const api = await import(${JSON.stringify(pkg.name)});
      for (const name of ${JSON.stringify(packed.filter(p=>p!==pkg).map(p=>p.name))})
        assert.throws(() => import.meta.resolve(name), {code:'ERR_MODULE_NOT_FOUND'});
      assert.equal(api.planSettlement,undefined);
      assert.equal(api.frontage,undefined);
    `],dir);
  }
  for (const file of ['glb.test.mjs','physics.test.mjs','workspaces.test.mjs','construction.test.mjs','street-network.test.mjs','pavement.test.mjs','terrain.test.mjs','road-cases.mjs'])
    copyFileSync(join('test',file), join(cwd,file));
  const core = packed.find(p => p.name === '@khr3/core');
  install(cwd, './' + core.filename, version('three'));
  run(process.execPath, ['--input-type=module','-e', `
    import assert from 'node:assert/strict';
    for (const name of ['@khr3/c12','react','@dimforge/rapier3d-compat','@react-three/rapier'])
      assert.throws(() => import.meta.resolve(name), {code:'ERR_MODULE_NOT_FOUND'});
    const api = await import('@khr3/core');
    assert.equal(typeof api.loadKhrGlb,'function');
    for (const path of ['@khr3/core/building','@khr3/core/rapier'])
      await assert.rejects(import(path), {code:'ERR_PACKAGE_PATH_NOT_EXPORTED'});
  `]);
  runSuite('glb.test.mjs');
  install(cwd, ...packed.filter(p => p.name !== '@khr3/core').map(p => './' + p.filename),
    ...['@types/react','@types/react-dom','@types/three','@types/node','react','react-dom','@react-three/fiber','@react-three/rapier','@react-three/drei',
      '@dimforge/rapier3d-compat','@react-three/test-renderer'].map(version));
  run(process.execPath, ['--input-type=module','-e', `
    import assert from 'node:assert/strict';
    import { createRequire } from 'node:module';
    const require = createRequire(import.meta.url);
    for (const name of ['@khr3/core','@khr3/c12','@khr3/roads','@khr3/world']) {
      const pkg = require(name + '/package.json');
      for (const key of Object.keys(pkg.exports)) {
        if (key !== './package.json') await import(name + key.slice(1));
      }
    }
    const world = await import('@khr3/world');
    for (const name of ['height','makeTerrain','sampleRapierHeightfield'])
      assert.equal(typeof world[name], 'function');
    await assert.rejects(import('@khr3/world/terrain'), {code:'ERR_PACKAGE_PATH_NOT_EXPORTED'});
  `]);
  // Compile the actual published examples, so README drift breaks release checks.
  const examples=[];
  for (const path of ['core/README.md','core/docs/api-reference.md','c12/README.md','roads/README.md','world/README.md']) {
    const markdown=readFileSync(join(cwd,'node_modules/@khr3',path),'utf8');
    for (const [,lang,code] of markdown.matchAll(/\x60{3}(tsx?)\n([\s\S]*?)\x60{3}/g)) {
      const file='example'+examples.length+'.'+lang;
      writeFileSync(join(cwd,file),code);
      examples.push(file);
    }
  }
  assert.ok(examples.length >= 9);
  cpSync('examples',join(cwd,'examples'),{recursive:true, filter: path => !path.endsWith('tsconfig.json')});
  for (const name of ['Construction','Elevator','Roads','Terrain','Playground'])
    examples.push('examples/'+name+'.tsx');
  copyFileSync('test/consumer/public.mts', join(cwd, 'public.mts'));
  run(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc')),
    '--strict', '--module', 'NodeNext', '--target', 'ES2022', 'public.mts']);
  run(process.execPath, ['public.mjs']);
  // Rapier 0.19 ships extensionless relative imports in its declarations.
  // Match the R3F application's bundler settings for this entry alone.
  copyFileSync('test/consumer/react.mts', join(cwd,'react.mts'));
  run(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc')),
    '--strict', '--module', 'ESNext', '--moduleResolution', 'Bundler',
    '--target', 'ES2022', '--skipLibCheck', '--jsx', 'react-jsx', resolve('node_modules/vite/client.d.ts'), 'react.mts', ...examples]);
  for (const file of examples.filter(f=>f.endsWith('.ts'))) {
    const js=file.replace(/\.ts$/,'.js');
    if (!readFileSync(join(cwd,js),'utf8').includes('fetch(')) run(process.execPath,[js]);
  }
  run(process.execPath, ['react.mjs']);
  runSuite('physics.test.mjs');
  runSuite('workspaces.test.mjs');
  runSuite('construction.test.mjs');
  runSuite('street-network.test.mjs');
  runSuite('pavement.test.mjs');
  runSuite('terrain.test.mjs');

  if (process.env.KHR3_BROWSER_TEST === '1') {
    for (const file of ['index.html','scene.jsx','roads.html','roads.js'])
      copyFileSync(join('test','browser',file), join(cwd,file));
    run(process.execPath, [resolve('test/browser/run.mjs'),cwd], process.cwd());
  }

  // Release jobs publish these exact archives after the entire test run passes.
  const out = process.env.KHR3_RELEASE_DIR;
  if (out) {
    mkdirSync(out);
    for (const {filename} of packed)
      copyFileSync(join(cwd, filename), join(out, filename));
  }
});

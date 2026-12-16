import test from 'node:test';
import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { mkdirSync, copyFileSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

test('isolated npm consumers load every packaged entry and run integration tests', t => {
  const cwd = mkdtempSync(join(tmpdir(), 'khr3-consumer-'));
  t.after(() => rmSync(cwd, {recursive:true, force:true}));
  const lock = JSON.parse(readFileSync('package-lock.json')).packages;
  const version = name => name + '@' + lock['node_modules/' + name].version;
  const packed = JSON.parse(execFileSync('npm', ['pack', '--json', '--ignore-scripts',
    '--workspaces', '--include-workspace-root', '--pack-destination', cwd]));
  assert.deepEqual(packed.map(p => p.name).sort(), ['@khr3/c12','@khr3/core','@khr3/roads','@khr3/world']);
  writeFileSync(join(cwd,'package.json'), '{"private":true,"type":"module"}');
  const run = (cmd, args) => execFileSync(cmd, args, {cwd, stdio:'inherit'});
  function runSuite(file) {
    // An inherited runner context makes Node skip nested --test invocations.
    const env = {...process.env};
    delete env.NODE_TEST_CONTEXT;
    const tap = execFileSync(process.execPath, ['--test', '--test-reporter=tap', file],
      {cwd, env, encoding:'utf8', stdio:['ignore','pipe','inherit']});
    assert.match(tap, /^# pass [1-9]\d*$/m, file + ' ran no passing tests');
    t.diagnostic(file + ' in packed consumer ' + tap.match(/^# pass .+$/m)[0]);
  }
  const install = (...args) => run('npm', ['install','--ignore-scripts','--no-audit','--no-fund','--prefer-offline', ...args]);
  for (const file of ['glb.test.mjs','physics.test.mjs','workspaces.test.mjs'])
    copyFileSync(join('test',file), join(cwd,file));
  // Exercise the bundled building entry before installing any sibling workspace.
  const core = packed.find(p => p.name === '@khr3/core');
  assert.equal(JSON.parse(readFileSync('package.json')).dependencies?.['@khr3/c12'], undefined,
    'Core must be installable before the standalone C12 package is released');
  install('./' + core.filename, version('three'));
  run(process.execPath, ['--input-type=module','-e', `
    import assert from 'node:assert/strict';
    for (const name of ['@khr3/c12','react','@dimforge/rapier3d-compat','@react-three/rapier'])
      assert.throws(() => import.meta.resolve(name), {code:'ERR_MODULE_NOT_FOUND'});
    await import('@khr3/core');
  `]);
  copyFileSync('test/consumer/building.mts', join(cwd, 'building.mts'));
  run(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc')),
    '--strict', '--module', 'NodeNext', '--target', 'ES2022',
    '--typeRoots', resolve('node_modules/@types'), '--types', 'node', 'building.mts']);
  run(process.execPath, ['building.mjs']);
  runSuite('glb.test.mjs');
  install(...packed.filter(p => p.name !== '@khr3/core').map(p => './' + p.filename),
    ...['react','react-dom','@react-three/fiber','@react-three/rapier',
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
  runSuite('physics.test.mjs');
  runSuite('workspaces.test.mjs');

  // Release jobs publish these exact archives after the entire test run passes.
  const out = process.env.KHR3_RELEASE_DIR;
  if (out) {
    mkdirSync(out);
    for (const {filename} of packed)
      copyFileSync(join(cwd, filename), join(out, filename));
  }
});

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const cwd = mkdtempSync(join(tmpdir(), 'khr3-check-'));
try {
  const published = process.argv[2] === '--published';
  const version = JSON.parse(readFileSync('package.json', 'utf8')).version;
  const report = execFileSync('npm', ['pack', '--json', '--ignore-scripts',
    ...(published ? [`@khr3/core@${version}`] : []), '--pack-destination', cwd]);
  const packages = Object.values(JSON.parse(report));
  assert.equal(packages.length, 1);
  const [pkg] = packages;
  assert.equal(pkg.name, '@khr3/core');
  assert.equal(pkg.version, version);
  const core = join(cwd, pkg.filename);
  const lock = JSON.parse(readFileSync('package-lock.json', 'utf8')).packages;
  const peers = [...Object.keys(lock[''].peerDependencies), '@types/node', '@types/react', '@types/three', '@react-three/test-renderer'];
  writeFileSync(join(cwd, 'package.json'), '{"private":true,"type":"module"}');
  const options = { cwd, stdio: 'inherit' };
  execFileSync('npm', ['install', '--prefer-offline', '--ignore-scripts', '--no-audit', '--no-fund',
    core, 'three@' + lock['node_modules/three'].version], options);
  writeFileSync(join(cwd, 'core-only.mjs'), `
    import assert from 'node:assert/strict';
    import { parseGlbJson, packJsonToGlb } from '@khr3/core';
    assert.throws(() => import.meta.resolve('react'), { code: 'ERR_MODULE_NOT_FOUND' });
    for (const path of ['c12', 'roads', 'world']) {
      await import('@khr3/core/' + path);
      assert.throws(() => import.meta.resolve('@khr3/' + path), { code: 'ERR_MODULE_NOT_FOUND' });
    }
    for (const path of ['vehicles', 'cars', 'body']) {
      assert.throws(() => import.meta.resolve('@khr3/core/' + path), { code: 'ERR_PACKAGE_PATH_NOT_EXPORTED' });
    }
    const scene = { asset: { version: '2.0' } };
    assert.deepEqual(parseGlbJson(packJsonToGlb(scene)), scene);
  `);
  execFileSync(process.execPath, ['core-only.mjs'], options);
  execFileSync('npm', ['install', '--prefer-offline', '--ignore-scripts', '--no-audit', '--no-fund',
    ...peers.map(name => name + '@' + lock['node_modules/' + name].version)], options);
  // Compile each published example as a standalone module against the installed archive.
  const examples = [];
  for (const section of ['', 'c12', 'roads', 'world']) {
    const name = join(pkg.name, section);
    for (const file of ['README.md', 'docs/api-reference.md']) {
      const markdown = readFileSync(join(cwd, 'node_modules', name, file), 'utf8');
      const blocks = [...markdown.matchAll(/^```(tsx?)\r?\n([\s\S]*?)^```\s*$/gm)];
      assert.ok(blocks.length, `${name}/${file} has no TypeScript examples`);
      for (const [i, [, ext, source]] of blocks.entries()) {
        const path = `${section || 'core'}-${file === 'README.md' ? 'readme' : 'api'}-${i + 1}.${ext}`;
        writeFileSync(join(cwd, path), source);
        examples.push(path);
      }
    }
  }
  copyFileSync('scripts/consumer.mts', join(cwd, 'consumer.mts'));
  writeFileSync(join(cwd, 'tsconfig.json'), JSON.stringify({
    compilerOptions: {
      strict: true, module: 'ESNext', moduleResolution: 'Bundler', target: 'ES2022', jsx: 'react-jsx',
    },
    files: ['consumer.mts', ...examples],
  }));
  execFileSync(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc'))], options);
  // Run top-level code too. React examples define components without mounting them.
  for (const example of examples) {
    execFileSync(process.execPath, [example.replace(/\.tsx?$/, '.js')], { cwd });
  }
  console.log(`Compiled and loaded ${examples.length} examples from all four guides in @khr3/core.`);
  execFileSync(process.execPath, ['consumer.mjs'], options);
  for (const test of ['assembly', 'articulation', 'joints', 'formats', 'filtering']) {
    copyFileSync(`scripts/${test}.mjs`, join(cwd, `${test}.mjs`));
    execFileSync(process.execPath, [`${test}.mjs`], options);
  }

  // Only hand off the exact archive that passed the consumer check.
  const output = published ? undefined : process.argv[2];
  if (output) {
    mkdirSync(output);
    copyFileSync(core, join(output, pkg.filename));
  }
  console.log(`${published ? 'Published' : 'Local'} @khr3/core@${version} passed isolated verification.`);
} finally {
  rmSync(cwd, { recursive: true, force: true });
}

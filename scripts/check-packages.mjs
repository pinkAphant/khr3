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
    ...(published ? ['core', 'c12', 'roads', 'world'].map(name => `@khr3/${name}@${version}`)
      : ['--workspaces', '--include-workspace-root']), '--pack-destination', cwd]);
  const packages = Object.values(JSON.parse(report));
  assert.deepEqual(packages.map(p => p.name).sort(), ['@khr3/c12', '@khr3/core', '@khr3/roads', '@khr3/world']);
  assert.ok(packages.every(p => p.version === version));
  const archives = packages.map(p => join(cwd, p.filename));
  const lock = JSON.parse(readFileSync('package-lock.json', 'utf8')).packages;
  const peers = [...Object.keys(lock[''].peerDependencies), '@types/node', '@types/react', '@types/three', '@react-three/test-renderer'];
  writeFileSync(join(cwd, 'package.json'), '{"private":true,"type":"module"}');
  const options = { cwd, stdio: 'inherit' };
  const core = archives[packages.findIndex(p => p.name === '@khr3/core')];
  execFileSync('npm', ['install', '--prefer-offline', '--ignore-scripts', '--no-audit', '--no-fund',
    core, 'three@' + lock['node_modules/three'].version], options);
  writeFileSync(join(cwd, 'core-only.mjs'), `
    import assert from 'node:assert/strict';
    import { parseGlbJson, packJsonToGlb } from '@khr3/core';
    assert.throws(() => import.meta.resolve('react'), { code: 'ERR_MODULE_NOT_FOUND' });
    const scene = { asset: { version: '2.0' } };
    assert.deepEqual(parseGlbJson(packJsonToGlb(scene)), scene);
  `);
  execFileSync(process.execPath, ['core-only.mjs'], options);
  execFileSync('npm', ['install', '--prefer-offline', '--ignore-scripts', '--no-audit', '--no-fund',
    ...archives, ...peers.map(name => name + '@' + lock['node_modules/' + name].version)], options);
  // Compile each published example as a standalone module against the installed packages.
  const examples = [];
  for (const { name } of packages) {
    for (const file of ['README.md', 'docs/api-reference.md']) {
      const markdown = readFileSync(join(cwd, 'node_modules', name, file), 'utf8');
      const blocks = [...markdown.matchAll(/^```(tsx?)\r?\n([\s\S]*?)^```\s*$/gm)];
      assert.ok(blocks.length, `${name}/${file} has no TypeScript examples`);
      for (const [i, [, ext, source]] of blocks.entries()) {
        const path = `${name.split('/')[1]}-${file === 'README.md' ? 'readme' : 'api'}-${i + 1}.${ext}`;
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
  console.log(`Compiled and loaded ${examples.length} examples from all four installed READMEs and API guides.`);
  execFileSync(process.execPath, ['consumer.mjs'], options);
  copyFileSync('scripts/assembly.mjs', join(cwd, 'assembly.mjs'));
  execFileSync(process.execPath, ['assembly.mjs'], options);
  copyFileSync('scripts/articulation.mjs', join(cwd, 'articulation.mjs'));
  execFileSync(process.execPath, ['articulation.mjs'], options);
  copyFileSync('scripts/joints.mjs', join(cwd, 'joints.mjs'));
  execFileSync(process.execPath, ['joints.mjs'], options);
  copyFileSync('scripts/formats.mjs', join(cwd, 'formats.mjs'));
  execFileSync(process.execPath, ['formats.mjs'], options);
  copyFileSync('scripts/filtering.mjs', join(cwd, 'filtering.mjs'));
  execFileSync(process.execPath, ['filtering.mjs'], options);

  // Only hand off the exact archives that passed the consumer check.
  const output = published ? undefined : process.argv[2];
  if (output) {
    mkdirSync(output);
    for (const { filename } of packages) copyFileSync(join(cwd, filename), join(output, filename));
  }
  console.log(`${published ? 'Published' : 'Local'} ${version} package verification passed for all four archives.`);
} finally {
  rmSync(cwd, { recursive: true, force: true });
}

import assert from 'node:assert/strict';
import { execFileSync } from 'node:child_process';
import { copyFileSync, mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { fileURLToPath } from 'node:url';

const cwd = mkdtempSync(join(tmpdir(), 'khr3-check-'));
try {
  const report = execFileSync('npm', ['pack', '--json', '--ignore-scripts',
    '--workspaces', '--include-workspace-root', '--pack-destination', cwd]);
  const packages = Object.values(JSON.parse(report));
  assert.deepEqual(packages.map(p => p.name).sort(), ['@khr3/c12', '@khr3/core', '@khr3/roads', '@khr3/world']);
  const archives = packages.map(p => join(cwd, p.filename));
  const lock = JSON.parse(readFileSync('package-lock.json', 'utf8')).packages;
  const peers = [...Object.keys(lock[''].peerDependencies), '@types/node', '@types/react', '@types/three'];
  writeFileSync(join(cwd, 'package.json'), '{"private":true,"type":"module"}');
  const options = { cwd, stdio: 'inherit' };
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
  execFileSync(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc')),
    '--strict', '--module', 'ESNext', '--moduleResolution', 'Bundler', '--target', 'ES2022',
    '--skipLibCheck', '--jsx', 'react-jsx', 'consumer.mts', ...examples], options);
  // Run top-level code too. React examples define components without mounting them.
  for (const example of examples) {
    execFileSync(process.execPath, [example.replace(/\.tsx?$/, '.js')], { cwd });
  }
  console.log(`Compiled and loaded ${examples.length} examples from all four installed READMEs and API guides.`);
  execFileSync(process.execPath, ['consumer.mjs'], options);

  // Only hand off the exact archives that passed the consumer check.
  const output = process.argv[2];
  if (output) {
    mkdirSync(output);
    for (const { filename } of packages) copyFileSync(join(cwd, filename), join(output, filename));
  }
} finally {
  rmSync(cwd, { recursive: true, force: true });
}

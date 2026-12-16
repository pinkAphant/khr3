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
  copyFileSync('scripts/consumer.mts', join(cwd, 'consumer.mts'));
  execFileSync(process.execPath, [fileURLToPath(import.meta.resolve('typescript/bin/tsc')),
    '--strict', '--module', 'ESNext', '--moduleResolution', 'Bundler', '--target', 'ES2022',
    '--skipLibCheck', 'consumer.mts'], options);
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

import { defineConfig } from '@playwright/test';

export default defineConfig({
  testDir: './scripts', testMatch: 'browser.spec.mjs', timeout: 90000,
  use: { baseURL: 'http://127.0.0.1:5197', launchOptions: { args: ['--enable-unsafe-swiftshader'] } },
  webServer: { command: 'npm run serve:test', url: 'http://127.0.0.1:5197/scripts/preload.html', reuseExistingServer: false },
});

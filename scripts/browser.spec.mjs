import { test, expect } from '@playwright/test';

test('compressed KTX2 production loading, GPU upload, preload and mounted hook', async ({ page }) => {
  const errors = [];
  page.on('pageerror', error => errors.push(error.message));
  await page.goto('/scripts/preload.html');
  await expect(page.locator('pre')).toHaveText(/^PASS — /, { timeout: 60000 });
  expect(errors).toEqual([]);
});

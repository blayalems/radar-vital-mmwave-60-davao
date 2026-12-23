import { test, expect, type Page } from '@playwright/test';
import { seedFirstRunComplete } from './helpers/first-run';

async function seedUnlockedOperator(page: Page): Promise<void> {
  await seedFirstRunComplete(page);
  await page.addInitScript(() => {
    const token = 'mock-settings-token';
    const operator = { operator_id: 'op_settings', display_name: 'Settings Tester', initials: 'ST', pin: '123456' };
    const setup = JSON.parse(localStorage.getItem('rvt-setup') || '{}');

    sessionStorage.setItem('rvt-operator-token', token);
    sessionStorage.setItem('demo:rvt-operator-sessions', JSON.stringify({
      [token]: {
        operator_id: operator.operator_id,
        expires_at: Date.now() + 8 * 60 * 60 * 1000
      }
    }));
    localStorage.setItem('rvt-demo-mode', '1');
    localStorage.setItem('demo:rvt-operator-profiles', JSON.stringify({
      schema_version: 'rvt-sandbox-operator-profiles-v12.0',
      profiles: [operator]
    }));
    setup.operator_label = 'Settings Tester';
    localStorage.setItem('rvt-setup', JSON.stringify(setup));
  });
  await page.route('**/api/auth/validate', route => route.fulfill({
    status: 200,
    contentType: 'application/json',
    body: JSON.stringify({
      ok: true,
      operator: { operator_id: 'op_settings', display_name: 'Settings Tester', initials: 'ST' }
    })
  }));
  await page.route('**/api/help/schema', route => route.fulfill({
    status: 200,
    contentType: 'application/json',
    body: JSON.stringify({ version: 'test-schema', glossary: [], faq: [], tooltips: {}, dsp_steps: [], troubleshooting: [] })
  }));
}

async function gotoUnlocked(page: Page, path: string): Promise<void> {
  await page.goto(path, { waitUntil: 'domcontentloaded' });
  await expect(page.locator('app-layout')).toBeVisible({ timeout: 8000 });
  await expect(page.locator('.idle-lock-overlay')).toHaveCount(0, { timeout: 8000 });
}

test.use({ serviceWorkers: 'block' });

test.describe('Settings support cards and help links', () => {
  test.beforeEach(async ({ page }) => {
    await seedUnlockedOperator(page);
  });

  test('inserts privacy, about, and issue cards in semantic settings order', async ({ page }) => {
    await gotoUnlocked(page, '/settings');
    // The screen title is provided by the topbar (the duplicate in-page
    // <h2 class="settings-title"> was removed); assert it there.
    await expect(page.locator('app-topbar .crumb-title')).toHaveText('Settings');

    const groupTitles = page.locator('.settings-grid > .settings-card > mat-card-header mat-card-title');
    const titles = (await groupTitles.allTextContents()).map(title => title.trim());
    expect(titles).toEqual([
      'Source mode',
      'Python server',
      'BLE reference scanner',
      'Disconnect behavior',
      'Appearance',
      'Material You dynamic color',
      'Privacy & idle lock',
      'Haptic feedback',
      'Preferences portability',
      'Alert thresholds',
      'Audio alerts',
      'Live rendering',
      'Updates & version info',
      'Data & diagnostics',
      'About & legal'
    ]);

    const search = page.getByLabel('Search settings');
    await expect(search).toBeVisible();
    await search.fill('privacy');
    await expect(groupTitles).toHaveText(['Privacy & idle lock']);
    await search.fill('');
    await expect(groupTitles).toHaveCount(15);

    await expect(page.getByRole('button', { name: /Review diagnostics toggle/i })).toBeVisible();
    await expect(page.getByRole('link', { name: /View terms/i })).toHaveAttribute('href', /TERMS\.md$/);
    await expect(page.getByRole('link', { name: /View privacy/i })).toHaveAttribute('href', /PRIVACY\.md$/);
    await expect(page.getByRole('button', { name: /Withdraw consent/i })).toBeVisible();
  });

  test('keeps the text-scale control readable and accessibly named', async ({ page }) => {
    await gotoUnlocked(page, '/settings');

    const slider = page.getByRole('slider', { name: 'Text scale' });
    const sliderHost = slider.locator('xpath=ancestor::mat-slider');
    const output = page.locator('.text-scale-control output');
    await expect(slider).toBeVisible();
    await expect(output).toHaveText('100%');

    const sliderBox = await sliderHost.boundingBox();
    const outputBox = await output.boundingBox();
    expect(sliderBox).not.toBeNull();
    expect(outputBox).not.toBeNull();
    expect(sliderBox!.width).toBeGreaterThan(120);
    expect(sliderBox!.x + sliderBox!.width).toBeLessThanOrEqual(outputBox!.x + 1);

    await slider.press('End');
    await expect(output).toHaveText('125%');
    await expect(slider).toHaveAttribute('aria-valuetext', '125%');
    await expect.poll(() => page.evaluate(() => localStorage.getItem('rvt-font-scale'))).toBe('1.25');

    const exitDemo = page.getByRole('button', { name: /Exit demo/i });
    const exitDemoBox = await exitDemo.boundingBox();
    expect(exitDemoBox).not.toBeNull();
    expect(exitDemoBox!.height).toBeGreaterThanOrEqual(24);
  });

  test('keeps Settings card icons and titles inset from rounded card edges', async ({ page }) => {
    await gotoUnlocked(page, '/settings');

    for (const selector of ['.appearance-card', '.connection-card']) {
      const card = page.locator(selector);
      const avatar = card.locator('mat-card-header [mat-card-avatar]');
      const title = card.locator('mat-card-title');
      const [cardBox, avatarBox, titleBox] = await Promise.all([
        card.boundingBox(),
        avatar.boundingBox(),
        title.boundingBox()
      ]);

      expect(cardBox).not.toBeNull();
      expect(avatarBox).not.toBeNull();
      expect(titleBox).not.toBeNull();
      expect(avatarBox!.x - cardBox!.x).toBeGreaterThanOrEqual(15);
      expect(avatarBox!.y - cardBox!.y).toBeGreaterThanOrEqual(15);
      expect(titleBox!.x - (avatarBox!.x + avatarBox!.width)).toBeGreaterThanOrEqual(10);
    }
  });

  test('exposes support commands in the command palette', async ({ page }) => {
    await gotoUnlocked(page, '/settings');
    await page.keyboard.press('Control+K');

    const dialog = page.getByRole('dialog');
    await expect(dialog).toContainText('Command Palette');

    await page.getByLabel('Search commands').fill('Report an issue');
    await expect(dialog.getByRole('button', { name: /Report an issue/i })).toBeVisible();

    await page.getByLabel('Search commands').fill('About legal');
    await expect(dialog.getByRole('button', { name: /About & legal/i })).toBeVisible();

    await page.getByLabel('Search commands').fill('Install app');
    await expect(dialog.getByRole('button', { name: /Install app/i })).toBeVisible();

    await page.getByLabel('Search commands').fill('Replay tutorial');
    await dialog.getByRole('button', { name: /Replay tutorial/i }).dispatchEvent('click');
    await expect(page.locator('app-onboarding-tutorial')).toBeVisible({ timeout: 8000 });
  });

  test('adds replay tutorial and legal links to Help', async ({ page }) => {
    await gotoUnlocked(page, '/help');

    await expect(page.getByRole('button', { name: /Replay tutorial/i })).toBeVisible();
    await expect(page.getByRole('link', { name: /Terms of Use/i })).toHaveAttribute('href', /TERMS\.md$/);
    await expect(page.getByRole('link', { name: /Privacy Policy/i })).toHaveAttribute('href', /PRIVACY\.md$/);
    await expect(page.getByRole('link', { name: /License/i })).toHaveAttribute('href', /LICENSE$/);
  });
});

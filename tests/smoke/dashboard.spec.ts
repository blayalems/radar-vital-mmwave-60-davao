import { test, expect, type Page } from '@playwright/test';
import { seedFirstRunComplete } from './helpers/first-run';

const DASHBOARD = '/radar_vital_live_dashboard.html';
const TRAINER_ORIGIN = `http://127.0.0.1:${process.env.RVT_TEST_PORT || '8989'}`;

async function leaveActiveSessionIfPrompted(page: Page): Promise<void> {
  const dialog = page.getByRole('dialog').filter({ hasText: 'Leave active session?' });
  const prompted = await dialog.waitFor({ state: 'visible', timeout: 5000 }).then(() => true).catch(() => false);
  if (prompted) {
    await dialog.getByRole('button', { name: /Leave view/ }).click();
  }
}

async function waitForUnlockedShell(page: Page): Promise<void> {
  await page.locator('#rvtLoadingOverlay').waitFor({ state: 'hidden', timeout: 15000 }).catch(() => {});
  await page.locator('app-layout').waitFor({ state: 'visible', timeout: 15000 }).catch(() => {});
  const overlay = page.locator('section.idle-lock-overlay');
  let createdProfile = false;
  for (let attempt = 0; attempt < 2 && await overlay.isVisible({ timeout: 1000 }).catch(() => false); attempt++) {
    if (await overlay.getByRole('heading', { name: /Create Operator/ }).isVisible().catch(() => false)) {
      createdProfile = true;
      await overlay.getByLabel('Display Name').fill('Operator A');
      await overlay.getByLabel('Initials').fill('OA');
      for (const digit of ['1', '2', '3', '4', '5', '6']) {
        await overlay.getByRole('button', { name: digit }).click();
      }
      await overlay.getByRole('button', { name: /Create Profile/ }).click();
    } else {
      if (await overlay.getByRole('heading', { name: /Select Operator/ }).isVisible().catch(() => false)) {
        await overlay.getByRole('button', { name: /Operator A/ }).first().click();
      }
      if (await overlay.getByRole('heading', { name: /Enter PIN/ }).isVisible().catch(() => false)) {
        for (const digit of ['1', '2', '3', '4', '5', '6']) {
          await overlay.getByRole('button', { name: digit }).click();
        }
      }
    }
    await overlay.waitFor({ state: 'hidden', timeout: 5000 }).catch(() => {});
  }
  await expect(page.locator('section.idle-lock-overlay')).toHaveCount(0, { timeout: 15000 });
  if (createdProfile) {
    const recoveryConfirm = page.getByRole('button', { name: /I saved my recovery code/i });
    if (await recoveryConfirm.isVisible({ timeout: 4000 }).catch(() => false)) {
      await recoveryConfirm.click();
      await expect(recoveryConfirm).toBeHidden({ timeout: 5000 });
      await page.locator('.cdk-overlay-backdrop').waitFor({ state: 'hidden', timeout: 5000 }).catch(() => {});
    }
  }
}

async function seedDemoMode(page: Page): Promise<void> {
  await page.addInitScript(() => {
    sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
    localStorage.setItem('rvt-demo-mode', '1');
    const setup = JSON.parse(localStorage.getItem('rvt-setup') || '{}');
    setup.operator_label = 'Operator A';
    localStorage.setItem('rvt-setup', JSON.stringify(setup));
  });
}

// The Live screen lands in the Simple (zen) view to match the redesign
// prototype. Switch to Advanced to reveal the tab strip, the full 4-KPI grid
// and the lock-state/readiness chips that the diagnostics specs exercise.
async function enterLiveAdvanced(page: Page): Promise<void> {
  const advanced = page.locator('.live-mode-segment mat-button-toggle').filter({ hasText: 'Advanced' });
  if (await advanced.isVisible({ timeout: 8000 }).catch(() => false)) {
    await advanced.click();
    await expect(page.getByRole('tab', { name: 'Waves' })).toBeVisible({ timeout: 10000 });
  }
}

async function mockDemoReportSession(page: Page): Promise<void> {
  const session = {
    session_id: 'session-demo-report',
    started_at: '2026-05-24T00:00:00Z',
    duration_s: 60,
    subject: 'Sandbox',
    subject_label: 'Sandbox',
    operator_label: 'Operator A',
    summary: 'Simulated trace for report review.',
    verdict: {
      verdict: 'ready',
      readiness_kind: 'ready',
      categories: [
        { id: 'firmware', label: 'Firmware contract', status: 'pass', detail: '222-column contract intact; 207-column prefix preserved.', remediation: '' },
        { id: 'reference', label: 'Reference coverage', status: 'warn', detail: 'BLE coverage 72%.', remediation: 'Keep the oximeter within range for the full session.' }
      ]
    },
    signal_quality: { pqi_lock_pct: 84.2, session_quality_score: 8.7, internal_consistency_score: 9.1, coverage_locked: 81.5, coverage_settling: 11.2 },
    hr_metrics: { rmse: 2.41, mae: 1.92, bias: -0.4, coverage_pct: 88.1 },
    rr_metrics: { rmse: 0.82, mae: 0.61, bias: 0.1, coverage_pct: 90.4 },
    gates: { primary: { passed: true, status: 'pass' }, secondary: { passed: false, status: 'deferred' } },
    sandbox: true,
    message: 'Demo report data for operator review.',
    downloads: []
  };
  const rows = [
    { t: 0, reported_hr: 72, reported_rr: 14 },
    { t: 1, reported_hr: 73, reported_rr: 15 }
  ];

  await page.route('**/api/sessions**', async (route) => {
    const url = new URL(route.request().url());
    const path = url.pathname;
    if (path === '/api/sessions') {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({ items: [session] })
      });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/summary`) {
      await route.fulfill({ status: 200, contentType: 'application/json', body: JSON.stringify(session) });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/data`) {
      await route.fulfill({ status: 200, contentType: 'application/json', body: JSON.stringify({ rows }) });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/compare`) {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({ selected: session, previous: null, best: session })
      });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/analyse/status`) {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({ status: 'complete', progress_pct: 100, last_line: 'Demo analysis complete.' })
      });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/notes`) {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({ review_summary: route.request().method() === 'PUT' ? 'Reviewed simulated trace only.' : '' })
      });
      return;
    }
    if (path === `/api/sessions/${session.session_id}/signoff`) {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          session_id: session.session_id,
          operator_name: 'Field Operator',
          initials: 'FO',
          validation_comment: 'Simulation marked non-clinical.',
          signed_at: '2026-05-24T00:01:00Z'
        })
      });
      return;
    }
    await route.fallback();
  });
}

async function gotoDashboardRoute(page: Page, route: '/home' | '/live' | '/report' | '/settings'): Promise<void> {
  if (page.url() === 'about:blank') {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
  }
  await waitForUnlockedShell(page);
  const names: Record<typeof route, RegExp> = {
    '/home': /Home/,
    '/live': /Live monitoring/,
    '/report': /Report review/,
    '/settings': /Settings/
  };
  if (!new URL(page.url()).pathname.endsWith(route)) {
    const navLink = page.getByRole('link', { name: names[route] }).first();
    if (await navLink.isVisible().catch(() => false)) {
      await navLink.click();
      await leaveActiveSessionIfPrompted(page);
    } else {
      await page.goto(route, { waitUntil: 'domcontentloaded' });
    }
    await expect(page).toHaveURL(new RegExp(`${route}$`));
    await waitForUnlockedShell(page);
  }
}

async function expectNoHorizontalOverflow(page: Page): Promise<void> {
  const overflow = await page.evaluate(() => {
    const viewportWidth = document.documentElement.clientWidth;
    const documentOverflow = Math.max(document.documentElement.scrollWidth, document.body.scrollWidth) - viewportWidth;
    const offenders = Array.from(document.querySelectorAll('body *'))
      .filter((element) => element.getClientRects().length > 0)
      .filter((element) => !element.matches('.skip-link:not(:focus), [aria-hidden="true"], [aria-hidden="true"] *'))
      .filter((element) => {
        const style = getComputedStyle(element);
        return style.visibility !== 'hidden' && style.display !== 'none' && Number(style.opacity || '1') !== 0;
      })
      .map((element) => {
        const rect = element.getBoundingClientRect();
        return {
          selector: element.tagName.toLowerCase() + (element.className ? `.${String(element.className).trim().split(/\s+/).join('.')}` : ''),
          left: Math.round(rect.left),
          right: Math.round(rect.right),
          width: Math.round(rect.width)
        };
      })
      .filter((rect) => rect.width > 0 && (rect.left < -2 || rect.right > viewportWidth + 2))
      .slice(0, 8);
    return { documentOverflow, offenders };
  });
  expect(overflow.documentOverflow, `document overflow: ${JSON.stringify(overflow)}`).toBeLessThanOrEqual(2);
  expect(overflow.offenders, `horizontal overflow offenders: ${JSON.stringify(overflow.offenders)}`).toEqual([]);
}

test.describe('Dashboard smoke', () => {
  test.use({ serviceWorkers: 'block' });

  test.beforeEach(async ({ page }) => {
    page.on('console', msg => console.log(`[BROWSER CONSOLE] ${msg.type()}: ${msg.text()}`));
    page.on('pageerror', err => console.error(`[BROWSER ERROR] ${err.message}`));
    page.on('request', req => console.log(`[REQUEST] ${req.method()} ${req.url()}`));
    page.on('response', res => console.log(`[RESPONSE] ${res.status()} ${res.url()}`));
    // Clear any service workers and caches to prevent cross-test isolation leaks
    await page.addInitScript(() => {
      if ('serviceWorker' in navigator) {
        navigator.serviceWorker.getRegistrations().then(registrations => {
          for (const registration of registrations) {
            registration.unregister();
          }
        });
      }
      if ('caches' in window) {
        caches.keys().then(keys => {
          for (const key of keys) {
            caches.delete(key);
          }
        });
      }
    });
    await page.route('**/api/auth/validate', async (route) => {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          ok: true,
          operator: {
            operator_id: 'op_test',
            display_name: 'Operator A',
            initials: 'OA'
          }
        })
      });
    });
    await page.route('**/api/auth/login', async (route) => {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          ok: true,
          token: 'mock-test-operator-token',
          operator: {
            operator_id: 'op_test',
            display_name: 'Operator A',
            initials: 'OA'
          }
        })
      });
    });
    await page.route('**/api/operator-profiles', async (route) => {
      if (route.request().method() === 'POST') {
        await route.fulfill({
          status: 200,
          contentType: 'application/json',
          body: JSON.stringify({
            ok: true,
            operator: {
              operator_id: 'op_test',
              display_name: 'Operator A',
              initials: 'OA'
            }
          })
        });
        return;
      }
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          schema_version: 'rvt-operator-profiles-v12.0',
          profiles: [{ operator_id: 'op_test', display_name: 'Operator A', initials: 'OA' }]
        })
      });
    });
    await seedFirstRunComplete(page);
    await page.addInitScript((origin) => {
      sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
      localStorage.setItem('rvt.server.url', origin);
      const setup = JSON.parse(localStorage.getItem('rvt-setup') || '{}');
      setup.operator_label = 'Operator A';
      localStorage.setItem('rvt-setup', JSON.stringify(setup));
    }, TRAINER_ORIGIN);
  });

  test('loads without console errors', async ({ page }) => {
    const consoleErrors: string[] = [];
    const pageErrors: string[] = [];
    page.on('console', (msg) => {
      if (msg.type() === 'error') {
        const source = msg.location().url ? ` (${msg.location().url})` : '';
        consoleErrors.push(`${msg.text()}${source}`);
      }
    });
    page.on('pageerror', (err) => {
      const message = err.message || '';
      // WebKit can report aborted same-origin API probes during reload/SW startup as
      // page errors even when the dashboard catches the failed fetch and keeps running.
      if (/\/api\/.* due to access control checks\.$/.test(message)) return;
      pageErrors.push(message);
    });

    const resp = await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    expect(resp?.status(), 'dashboard HTML status').toBeLessThan(400);

    await page.waitForLoadState('networkidle', { timeout: 15_000 }).catch(() => { /* tolerate long-poll SSE */ });
    await page.waitForTimeout(1500);

    const relevantConsoleErrors = consoleErrors.filter((message) =>
      !message.includes('Viewport argument key "interactive-widget" not recognized and ignored.')
    );
    expect(pageErrors, `uncaught errors: ${pageErrors.join(' | ')}`).toEqual([]);
    expect(relevantConsoleErrors, `console errors: ${relevantConsoleErrors.join(' | ')}`).toEqual([]);
  });

  test('PWA manifest link is reachable and well-formed', async ({ page, request }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    const manifestUrl = await page.locator('link[rel="manifest"]').first().getAttribute('href');
    expect(manifestUrl, 'dashboard advertises a manifest').toBeTruthy();
    const resolved = new URL(manifestUrl!, page.url()).toString();
    const resp = await request.get(resolved);
    expect(resp.status()).toBe(200);
    const json = await resp.json();
    expect(json.name).toBeTruthy();
    expect(json.start_url).toBeTruthy();
    expect(Array.isArray(json.icons)).toBe(true);
    expect(json.icons.length).toBeGreaterThan(0);
  });


  test('viewport meta enables PWA install on mobile', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    const viewport = await page.locator('meta[name="viewport"]').first().getAttribute('content');
    expect(viewport).toContain('viewport-fit=cover');
    expect(viewport).toMatch(/width=device-width/);
  });

  test('theme-color and apple-touch-icon present', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    const themeColor = await page.locator('meta[name="theme-color"]').first().getAttribute('content');
    expect(themeColor).toBeTruthy();
    const appleIcon = await page.locator('link[rel="apple-touch-icon"]').first().getAttribute('href');
    expect(appleIcon).toBeTruthy();
  });

  test('applies persisted themes and opens the Material command palette', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.evaluate(() => localStorage.setItem('rvt-theme', 'night'));
    await page.reload({ waitUntil: 'domcontentloaded' });
    await expect(page.locator('html')).toHaveAttribute('data-theme', 'night');
    await waitForUnlockedShell(page);

    await page.keyboard.press('Control+K');
    await expect(page.getByRole('dialog')).toContainText('Command Palette');
    await page.getByRole('button', { name: /Operator playbook/ }).click();
    await leaveActiveSessionIfPrompted(page);
    await expect(page).toHaveURL(/\/help$/);
  });

  test('exposes keyboard navigation and live status semantics without stealing text input shortcuts', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    const skipLink = page.getByRole('link', { name: 'Skip to main content' });
    await skipLink.focus();
    await page.keyboard.press('Enter');
    await expect(page.locator('#mainContent')).toBeFocused();

    await page.evaluate(() => localStorage.setItem('rvt-demo-mode', '1'));
    await gotoDashboardRoute(page, '/live');
    const heartRateKpi = page.locator('.kpi-hr');
    await expect(heartRateKpi).toHaveJSProperty('tagName', 'BUTTON');
    await expect(heartRateKpi).not.toHaveAttribute('aria-live', /.+/);
    await expect(heartRateKpi).toHaveAttribute('aria-keyshortcuts', 'Alt+ArrowLeft Alt+ArrowRight');
    await expect(page.locator('.kpi-hr canvas')).toHaveAttribute('role', 'img');
    await expect(page.locator('.kpi-grid > [role="status"][aria-live="polite"]')).toHaveCount(1);
    await expect(page.locator('.kpi-grid > [role="alert"]')).toHaveCount(0);

    await heartRateKpi.focus();
    await page.keyboard.press('Alt+ArrowRight');
    await expect(page.locator('.kpi-grid .kpi-metric-card').first()).toHaveClass(/kpi-rr/);
    await expect.poll(() => page.evaluate(() => localStorage.getItem('rvt-kpi-order'))).toContain('["rr","hr"');

    const notes = page.locator('textarea.notes-textarea');
    await notes.focus();
    await page.keyboard.press('Control+K');
    await expect(page.getByRole('dialog')).toHaveCount(0);
  });

  test('restores v11 live keyboard workflows in the Angular operator console', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/live');
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });
    await enterLiveAdvanced(page);

    await page.keyboard.press('?');
    await expect(page.getByRole('dialog')).toContainText('Tag motion, cough, speaking or baseline');
    await page.keyboard.press('Escape');

    await page.keyboard.press('m');
    await expect(page.locator('textarea.notes-textarea')).toHaveValue(/\[\d{2}:\d{2}:\d{2}\] Motion/);
    await page.keyboard.press('p');
    await page.keyboard.press('Alt+5');
    await expect(page.locator('.snap-card')).toHaveCount(1);

    await page.keyboard.press('Alt+3');
    await page.keyboard.press('Alt+8');
    await expect(page.getByText('Viewing 60 seconds')).toBeVisible();

    const initialTheme = await page.locator('html').getAttribute('data-theme');
    await page.keyboard.press('t');
    await expect.poll(() => page.locator('html').getAttribute('data-theme')).not.toBe(initialTheme);
    await page.keyboard.press('Shift+F');
    await expect(page.locator('body')).toHaveClass(/zen-mode/);
  });

  test('allocates legible height to Live overview graphs', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/live');
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });
    await enterLiveAdvanced(page);

    const graphHeights = await page.locator('.kpi-card-spark').evaluateAll(elements =>
      elements.map(element => element.getBoundingClientRect().height)
    );
    expect(graphHeights).toHaveLength(4);
    // v17 advanced KPI cards use a 42px spark strip (prototype drawSpark spec).
    expect(Math.min(...graphHeights)).toBeGreaterThanOrEqual(40);
  });

  test('labels zero-only trend history as no valid samples', async ({ page }) => {
    await page.route('**/api/events/subscribe**', route => route.fulfill({
      status: 200,
      contentType: 'text/event-stream',
      headers: { 'Cache-Control': 'no-cache', Connection: 'keep-alive' },
      body: 'event: ping\ndata: {"ok":true}\n\n'
    }));
    await page.route('**/api/status', route => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({
        ok: true,
        active_session: { session_id: 'session-empty-trend', subject: 'Trend QA' }
      })
    }));
    await page.route('**/api/session/current/live_dashboard.json**', route => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({
        meta: { status: 'running', session_id: 'session-empty-trend', elapsed_s: 3, remaining_s: 27 },
        radar: { reported_hr: 0, reported_rr: 0 },
        ble: {},
        faults: [],
        events: [],
        series: { reported_hr: [0, 0, 0], reported_rr: [0, 0, 0] }
      })
    }));

    await gotoDashboardRoute(page, '/live');
    await enterLiveAdvanced(page);
    await page.getByRole('tab', { name: 'HR funnel' }).click();

    const trend = page.locator('trend-canvas [data-sample-state="empty"]').first();
    await expect(trend).toBeVisible();
    await expect(trend.getByText('No trend samples yet')).toBeVisible();
    await expect(trend.locator('canvas')).toHaveAttribute('aria-label', /No trend samples yet/);
  });

  test('keeps primary navigation available in simple view and collapses the desktop rail', async ({ page }) => {
    if ((page.viewportSize()?.width || 0) >= 1024) {
      await page.setViewportSize({ width: 1280, height: 720 });
    }
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/live');

    const viewportWidth = page.viewportSize()?.width || 0;
    const simpleView = page.getByTitle('Simple view');
    if (await simpleView.isVisible()) {
      await simpleView.click();
      await expect(page.locator('body')).toHaveClass(/zen-mode/);
      // Assert clean Simple View layouts hide diagnostics double column, tracking, and quad grids
      await expect(page.locator('.tracking-card')).toHaveCount(0);
      await expect(page.locator('.diagnostics-double-column')).toHaveCount(0);
      await expect(page.locator('.quad-grid-diagnostics')).toHaveCount(0);
    }

    if (viewportWidth >= 1024) {
      const rail = page.locator('.rail');
      await expect(rail).toBeVisible();
      const expandedWidth = await rail.evaluate(element => element.getBoundingClientRect().width);
      await page.getByRole('button', { name: 'Collapse sidebar' }).click();
      await expect(page.locator('body')).toHaveAttribute('data-rail-collapsed', '1');
      await expect(page.getByRole('button', { name: 'Expand sidebar' })).toBeVisible();
      const collapsedWidth = await rail.evaluate(element => element.getBoundingClientRect().width);
      expect(collapsedWidth).toBeLessThan(expandedWidth - 100);
      await expect.poll(async () => page.evaluate(() => {
        const railRect = document.querySelector('.rail')?.getBoundingClientRect();
        const mainRect = document.querySelector('.main-wrapper')?.getBoundingClientRect();
        if (!railRect || !mainRect) return false;
        const controls = Array.from(document.querySelectorAll(
          '.rail .brand-mark, .rail .rail-collapse-btn, .rail .r-item, .rail .operator'
        ));
        const contained = controls.every(control => {
          const rect = control.getBoundingClientRect();
          return rect.left >= railRect.left - 1 && rect.right <= railRect.right + 1;
        });
        const visibleIcons = Array.from(document.querySelectorAll('.rail .r-item .material-symbols-rounded'))
          .every(icon => {
            const rect = icon.getBoundingClientRect();
            const centerOffset = Math.abs((rect.left + rect.width / 2) -
              (railRect.left + railRect.width / 2));
            return rect.width > 0 && rect.left >= railRect.left - 1 &&
              rect.right <= railRect.right + 1 && centerOffset <= 2;
          });
        const hiddenLabels = Array.from(document.querySelectorAll('.rail .r-label'))
          .every(label => getComputedStyle(label).display === 'none');
        const railElement = document.querySelector('.rail');
        const railInner = railElement?.querySelector('.mat-drawer-inner-container');
        const clippedOverflow = !!railElement && !!railInner &&
          railElement.scrollWidth <= railElement.clientWidth + 1 &&
          railElement.scrollHeight <= railElement.clientHeight + 1 &&
          railInner.scrollHeight <= railInner.clientHeight + 1;
        return contained && visibleIcons && hiddenLabels && clippedOverflow &&
          mainRect.left <= railRect.right + 1;
      })).toBe(true);
    } else if (viewportWidth >= 600) {
      // Tablet band (600–1023px, e.g. iPad): Simple/zen mode keeps the
      // collapsed M3 icon rail visible without reintroducing bottom nav.
      const rail = page.locator('.rail');
      await expect(rail).toBeVisible();
      await expect(page.locator('.bottom-nav')).toBeHidden();
      await expect.poll(async () => page.evaluate(() => {
        const railRect = document.querySelector('.rail')?.getBoundingClientRect();
        const mainRect = document.querySelector('.main-wrapper')?.getBoundingClientRect();
        if (!railRect || !mainRect) return false;
        const hiddenLabels = Array.from(document.querySelectorAll('.rail .r-label'))
          .every(label => getComputedStyle(label).display === 'none');
        const visibleIcons = Array.from(document.querySelectorAll('.rail .r-item .material-symbols-rounded'))
          .every(icon => {
            const rect = icon.getBoundingClientRect();
            return rect.width > 0 && rect.left >= railRect.left - 1 && rect.right <= railRect.right + 1;
          });
        return railRect.width <= 96 && hiddenLabels && visibleIcons &&
          mainRect.left >= railRect.right - 2 && mainRect.left <= railRect.right + 2;
      })).toBe(true);
      await expectNoHorizontalOverflow(page);
    } else {
      await expect(page.locator('.bottom-nav')).toBeVisible();
      await expectNoHorizontalOverflow(page);
    }
  });

  test('keeps compact Live controls touch-sized without horizontal overflow', async ({ page }) => {
    await page.setViewportSize({ width: 390, height: 844 });
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/live');

    const headerGeometry = await page.evaluate(() => {
      const rect = (selector: string) => {
        const box = document.querySelector(selector)?.getBoundingClientRect();
        return box ? { top: box.top, bottom: box.bottom, width: box.width, height: box.height } : null;
      };
      return {
        banner: rect('#demoBanner'),
        topbar: rect('.topbar'),
        command: rect('.command-strip-card'),
        timer: rect('.session-timer-group'),
        chips: rect('.signal-status-chips'),
        actions: rect('.command-actions'),
        mode: rect('.live-mode-toolbar'),
        firstKpi: rect('.kpi-metric-card')
      };
    });
    expect(headerGeometry.banner?.height, 'demo provenance remains visible').toBeGreaterThan(0);
    expect(headerGeometry.command?.height, 'Live status/actions stay compact').toBeLessThanOrEqual(170);
    expect(headerGeometry.mode?.height, 'mode selector stays on one compact row').toBeLessThanOrEqual(56);
    expect(headerGeometry.firstKpi?.top, 'first KPI remains in the mobile first-screen hierarchy').toBeLessThan(500);
    await expect(page.getByRole('button', { name: 'Stop Session' })).toBeVisible();

    const targets = page.locator([
      '.demo-banner-action',
      '.command-actions .cmd-btn',
      '.live-mode-segment .mat-button-toggle-button',
      '.quick-tags-toolbar .tag-btn'
    ].join(','));
    const boxes = await targets.evaluateAll(elements => elements.map(element => {
      const rect = element.getBoundingClientRect();
      return {
        label: element.getAttribute('aria-label') || element.textContent?.trim() || element.tagName,
        width: rect.width,
        height: rect.height
      };
    }));

    expect(boxes.length).toBeGreaterThanOrEqual(10);
    for (const box of boxes) {
      expect(box.width, `${box.label} width`).toBeGreaterThanOrEqual(44);
      expect(box.height, `${box.label} height`).toBeGreaterThanOrEqual(44);
    }
    await expectNoHorizontalOverflow(page);
  });

  test('renders desktop topbar controls without duplicate surfaces or selection indicators', async ({ page }) => {
    await page.setViewportSize({ width: 1600, height: 900 });
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/live');
    await expect(page.locator('.topbar-status')).toBeVisible();

    const hasUnboxedGroups = await page.evaluate(() =>
      ['.topbar-status', '.topbar-actions'].every(selector => {
        const element = document.querySelector(selector);
        if (!element) return false;
        const style = getComputedStyle(element);
        return style.backgroundColor === 'rgba(0, 0, 0, 0)' &&
          style.borderTopWidth === '0px' &&
          style.boxShadow === 'none';
      })
    );
    expect(hasUnboxedGroups).toBe(true);
    await expect(page.locator('.tb-live-mode')).toHaveCount(0);
    await expect(page.locator('.tb-density')).toHaveCount(0);

    const liveMode = page.locator('.live-mode-segment');
    await expect(liveMode).toBeVisible();
    const hasVisiblePseudoCheckbox = await liveMode.locator('.mat-pseudo-checkbox').evaluateAll(elements =>
      elements.some(element => {
        const rect = element.getBoundingClientRect();
        const style = getComputedStyle(element);
        return rect.width > 0 && rect.height > 0 && style.visibility !== 'hidden' && style.display !== 'none';
      })
    );
    expect(hasVisiblePseudoCheckbox).toBe(false);
    const liveModeBounds = await liveMode.evaluate(element => {
      const rect = element.getBoundingClientRect();
      return { width: rect.width, height: rect.height };
    });
    expect(liveModeBounds.height).toBeLessThanOrEqual(56);
    expect(liveModeBounds.width).toBeGreaterThanOrEqual(220);
  });

  test('restores Material icons and the blurred command palette backdrop', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.waitForTimeout(500);

    const iconFont = await page.locator('mat-icon').first().evaluate((element) =>
      getComputedStyle(element).fontFamily
    );
    expect(iconFont).toContain('Material Symbols Rounded');

    await page.keyboard.press('Control+K');
    const backdrop = page.locator('.rvt-palette-backdrop');
    await expect(backdrop).toBeVisible();
    const backdropFilter = await backdrop.evaluate((element) => {
      const style = getComputedStyle(element) as CSSStyleDeclaration & { webkitBackdropFilter?: string };
      return style.backdropFilter || style.webkitBackdropFilter || '';
    });
    expect(backdropFilter).toContain('blur');
    await expect(page.getByRole('button', { name: /Audit log/ })).toBeVisible();
    await page.getByLabel('Search commands').fill('preflight');
    await expect(page.getByRole('button', { name: /Run hardware preflight/ })).toBeVisible();
  });

  test('keeps Angular home cards and desktop topbar inside the visible content area', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.getByRole('link', { name: /Home/ }).first().click();
    await leaveActiveSessionIfPrompted(page);
    await expect(page.getByText('Session setup').first()).toBeVisible();
    await expect(page.locator('.setup-config-card')).toBeVisible();
    await expect(page.locator('.radar-scope-card')).toBeVisible();
    await expect(page.locator('.preflight-card-stack')).toBeVisible();
    await expect(page.locator('.sessions-history-card')).toBeVisible();

    const cardsContained = await page.evaluate(() => {
      const content = document.querySelector('.home-container')?.getBoundingClientRect();
      if (!content) return false;
      return ['.setup-config-card', '.radar-scope-card', '.preflight-card-stack', '.sessions-history-card']
        .map((selector) => document.querySelector(selector)?.getBoundingClientRect())
        .every((card) => !!card && card.left >= content.left - 1 && card.right <= content.right + 1);
    });
    expect(cardsContained).toBe(true);

    if ((page.viewportSize()?.width || 0) < 1024) {
      await expectNoHorizontalOverflow(page);
      const mobileGeometry = await page.evaluate(() => {
        const viewportWidth = document.documentElement.clientWidth;
        const topbar = document.querySelector('.topbar')?.getBoundingClientRect();
        const banner = document.querySelector('#demoBanner')?.getBoundingClientRect();
        const firstChromeTop = banner && banner.height > 0 ? banner.top : topbar?.top;
        const shellStartsAtTop = firstChromeTop !== undefined && firstChromeTop <= 2;
        const setupCard = document.querySelector('.setup-config-card')?.getBoundingClientRect();
        const setupControls = Array.from(document.querySelectorAll(
          '.setup-config-card .setup-card-content, .setup-config-card .setup-field, .setup-config-card .field-controls, .setup-config-card .form-field-full, .setup-config-card .pair-sensor-btn, .setup-config-card .setup-card-actions, .setup-config-card .start-session-btn'
        ));
        const controlOverflow = setupControls
          .filter((element) => element.getClientRects().length > 0)
          .filter((element) => {
            const rect = element.getBoundingClientRect();
            return rect.left < (setupCard?.left ?? 0) - 2 ||
              rect.right > (setupCard?.right ?? viewportWidth) + 2 ||
              rect.left < -2 ||
              rect.right > viewportWidth + 2;
          })
          .map((element) => element.className);
        return { shellStartsAtTop, controlOverflow };
      });
      expect(mobileGeometry.shellStartsAtTop, `blank top band geometry: ${JSON.stringify(mobileGeometry)}`).toBe(true);
      expect(mobileGeometry.controlOverflow, `Home setup overflow: ${JSON.stringify(mobileGeometry.controlOverflow)}`).toEqual([]);

      await page.locator('.main-content-scroll').evaluate((element) => { element.scrollTop = element.scrollHeight; });
      const bottomClearance = await page.evaluate(() => {
        const nav = document.querySelector('.bottom-nav')?.getBoundingClientRect();
        const startButton = document.querySelector('.start-session-btn')?.getBoundingClientRect();
        return !!nav && !!startButton && startButton.bottom <= nav.top - 4;
      });
      expect(bottomClearance).toBe(true);
    }

    if ((page.viewportSize()?.width || 0) >= 1024) {
      await page.getByRole('link', { name: /Live/ }).first().click();
      const headerContained = await page.evaluate(() => {
        const main = document.querySelector('.main-wrapper')?.getBoundingClientRect();
        const title = document.querySelector('.crumb-title')?.getBoundingClientRect();
        const actions = document.querySelector('.topbar-actions')?.getBoundingClientRect();
        return !!main && !!title && !!actions &&
          title.left >= main.left - 1 && actions.right <= main.right + 1;
      });
      expect(headerContained).toBe(true);
    }
  });

  test('restores searchable help topics from the trainer schema', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await page.getByRole('link', { name: /Help/ }).first().click();
    await leaveActiveSessionIfPrompted(page);
    await expect(page.getByText('Operator Playbook & Field Dictionary')).toBeVisible();

    const reveal = page.getByRole('button', { name: 'Browse all topics' });
    await expect(reveal).toBeVisible();
    await reveal.click();
    expect(await page.locator('.faq-panel').count()).toBeGreaterThan(3);

    await page.getByPlaceholder(/stale, BLE coverage/).fill('BLE');
    await expect(page.locator('mat-expansion-panel-header').filter({ hasText: 'BLE coverage' })).toBeVisible();
    await expect(page.getByText('Context Labels')).toBeVisible();
  });

  test('keeps the Material playbook and recovery tools functional without a trainer help schema', async ({ page }) => {
    await page.route('**/api/help/schema', async (route) => {
      await route.fulfill({ status: 503, contentType: 'application/json', body: '{"error":"schema unavailable"}' });
    });
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await page.getByRole('link', { name: /Help/ }).first().click();
    await leaveActiveSessionIfPrompted(page);

    for (const topic of ['Getting started', 'Hardware', 'Recovery', 'Reports', 'Firmware']) {
      await expect(page.getByRole('button', { name: new RegExp(topic, 'i') }).first()).toBeVisible();
    }

    await page.locator('.topic-links button').filter({ hasText: 'Firmware' }).click();
    await page.locator('[data-help-topic="firmware_truthfulness"]').getByRole('button').click();
    await expect(page.getByText(/Firmware, trainer and dashboard contracts/)).toBeVisible();
    await page.getByRole('switch', { name: /Advanced detail/ }).click();
    await expect(page.getByText(/serial DATA header is a fixed contract/)).toBeVisible();

    await page.getByRole('checkbox', { name: /Confirm source mode/ }).check();
    await page.getByRole('checkbox', { name: /Check sensor links/ }).check();
    await expect(page.getByText('2 / 5 complete')).toBeVisible();

    await page.reload({ waitUntil: 'domcontentloaded' });
    await expect(page.getByText('2 / 5 complete')).toBeVisible();
    await page.getByRole('button', { name: 'Reset' }).click();
    await expect(page.getByText('0 / 5 complete')).toBeVisible();

    await page.getByRole('button', { name: /Copy support summary/ }).click();
    await expect(page.locator('simple-snack-bar').last()).toContainText(/Support summary copied|Clipboard unavailable/);

    const helpContained = await page.evaluate(() => {
      const content = document.querySelector('.help-container')?.getBoundingClientRect();
      if (!content) return false;
      return ['.help-header-card', '.help-search-card', '.recovery-card', '.checklist-card']
        .map((selector) => document.querySelector(selector)?.getBoundingClientRect())
        .every((card) => !!card && card.left >= content.left - 1 && card.right <= content.right + 1);
    });
    expect(helpContained).toBe(true);

    const responsiveLayout = await page.evaluate(() => {
      const viewportWidth = window.innerWidth;
      const help = document.querySelector('.help-container')?.getBoundingClientRect();
      const main = document.querySelector('.help-accordion-content')?.getBoundingClientRect();
      const support = document.querySelector('.support-column')?.getBoundingClientRect();
      const search = document.querySelector('.search-field')?.getBoundingClientRect();
      if (!help || !main || !support || !search) return false;
      if (viewportWidth <= 600) return search.width >= help.width * 0.8;
      if (viewportWidth >= 1024) return main.width > support.width * 1.5;
      return true;
    });
    expect(responsiveLayout).toBe(true);
  });

  test('imports all portable Material settings with bounded values', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    // Wait for the loading overlay to disappear so the layout is stable and event listeners are bound
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await page.locator('a[aria-label="Settings"]:visible, a[aria-label="Settings view"]:visible').first().click();
    await leaveActiveSessionIfPrompted(page);

    await page.locator('input[type="file"]').setInputFiles({
      name: 'preferences.json',
      mimeType: 'application/json',
      buffer: Buffer.from(JSON.stringify({
        theme: 'hc',
        density: 'compact',
        fontScale: 1.2,
        zenMode: true,
        hxMode: 'off',
        thresholds: { hrLow: 33, hrHigh: 172, rrLow: 7, rrHigh: 32 },
        liveBufferSeconds: 120,
        freezeOnStale: false,
        audioAlertsEnabled: true,
        voiceAlertsEnabled: true,
        audioVolume: 0.45,
        autoDemoOnDisconnect: true
      }))
    });

    await expect(page.locator('html')).toHaveAttribute('data-theme', 'hc');
    const stored = await page.evaluate(() => ({
      density: localStorage.getItem('rvt-density'),
      fontScale: localStorage.getItem('rvt-font-scale'),
      buffer: localStorage.getItem('rvt-live-buffer-seconds'),
      thresholds: localStorage.getItem('rvt-kpi-thresholds'),
      audio: localStorage.getItem('rvt-audio-alerts'),
      voice: localStorage.getItem('rvt-voice-alerts')
    }));
    expect(stored.density).toBe('compact');
    expect(stored.fontScale).toBe('1.2');
    expect(stored.buffer).toBe('120');
    expect(JSON.parse(stored.thresholds || '{}')).toEqual({ hrLow: 33, hrHigh: 172, rrLow: 7, rrHigh: 32 });
    expect(stored.audio).toBe('1');
    expect(stored.voice).toBe('1');
  });

  test('applies compact density to Angular settings spacing', async ({ page }) => {
    await gotoDashboardRoute(page, '/settings');
    const settingsGrid = page.locator('.settings-grid');
    const comfortableGap = await settingsGrid.evaluate(element => parseFloat(getComputedStyle(element).gap));

    await page.getByRole('radio', { name: 'Compact' }).click();
    await expect(page.locator('html')).toHaveAttribute('data-density', 'compact');
    const compactGap = await settingsGrid.evaluate(element => parseFloat(getComputedStyle(element).gap));
    expect(compactGap).toBeLessThan(comfortableGap);
  });

  test('does not render the phone access sharing card/toggle in browser-served non-Tauri settings', async ({ page }) => {
    await gotoDashboardRoute(page, '/settings');
    await expect(page.locator('.sharing-qr-container')).toHaveCount(0);
    await expect(page.getByText('Phone access — share on local network', { exact: false })).toHaveCount(0);
  });

  test('scans and applies a BLE reference device from Material settings', async ({ page }) => {
    // Keep this API-mock flow on direct browser requests; PWA behavior is covered by the service-worker tests above.
    await page.route('**/sw.js', route => route.abort());
    await page.route('**/api/ble/scan*', async route => {
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          ok: true,
          devices: [
            { name: 'AiLink QA Oximeter', address: 'AA:BB:CC:DD:EE:01', rssi: -54 },
            { name: 'Backup Reference', id: 'backup-reference', rssi: -71 }
          ]
        })
      });
    });
    await gotoDashboardRoute(page, '/settings');
    await page.getByRole('button', { name: /Scan BLE/ }).click();
    await expect(page.getByText('2 devices found.')).toBeVisible();
    await page.getByRole('button', { name: /Use BLE device AiLink QA Oximeter/ }).click();
    await expect(page.getByText('AA:BB:CC:DD:EE:01').first()).toBeVisible();
  });

  test('labels trainer sandbox mode truthfully and does not write unscoped telemetry stores', async ({ page }) => {
    await page.route('**/api/status', route => route.fulfill({ status: 503, body: '{"error":"offline"}' }));
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await expect(page.locator('#demoBanner')).toBeVisible();
    await expect(page.locator('#demoBanner')).toContainText('TRAINER SANDBOX');
    await expect(page.locator('#demoBanner')).toContainText('restart the trainer without --sandbox for live data');
    const legacyKeys = await page.evaluate(() => [
      'rvt-snaps',
      'rvt-snap-notes',
      'rvt-alert-history',
      'rvt-session-notes',
      'rvt-sandbox-sessions'
    ].filter(key => localStorage.getItem(key) !== null));
    expect(legacyKeys).toEqual([]);
  });

  test('keeps recovery navigation available while initial status detection is pending', async ({ page }) => {
    let releaseStatus!: () => void;
    const statusReleased = new Promise<void>(resolve => { releaseStatus = resolve; });
    await page.route('**/api/status', async route => {
      await statusReleased;
      await route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({ ok: true, active_session: { session_id: 'late-live-session' } })
      });
    });

    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await expect(page.locator('#mainContent')).toBeVisible();
    await expect(page.locator('a[aria-label="Settings"]:visible, a[aria-label="Settings view"]:visible').first()).toBeVisible();
    await expect(page.getByRole('button', { name: /Bypass to Sandbox Mode/ })).toBeVisible();
    await page.getByRole('button', { name: /Bypass to Sandbox Mode/ }).click();
    await expect(page.locator('#demoBanner')).toBeVisible();

    releaseStatus();
    await page.waitForTimeout(100);
    await expect(page.locator('#demoBanner')).toBeVisible();
  });

  test('exposes the native BLE acceptance probe and receives an allowlisted Tauri notification', async ({ page }) => {
    await page.addInitScript(() => {
      type NativeInvokeRequest = {
        origin: string;
        path: string;
        method: string;
        headers?: Record<string, string>;
        body?: string;
      };
      type NativeNotificationEvent = { payload: { device_id: string; data_base64: string } };
      type TauriMockWindow = Window & {
        __TAURI_INTERNALS__?: Record<string, unknown>;
        __TAURI__?: {
          core: {
            invoke: (
              command: string,
              args?: { request?: NativeInvokeRequest }
            ) => Promise<unknown>;
          };
          event: {
            listen: (
              event: string,
              listener: ((event: NativeNotificationEvent) => void) | null
            ) => Promise<() => void>;
          };
        };
      };
      let notify: ((event: NativeNotificationEvent) => void) | null = null;
      const tauriWindow = window as TauriMockWindow;
      tauriWindow.__TAURI_INTERNALS__ = {};
      tauriWindow.__TAURI__ = {
        core: {
          invoke: async (command: string, args?: { request?: NativeInvokeRequest }) => {
            if (command === 'native_ble_scan') return [{ id: 'native-ailink', name: 'AiLink QA' }];
            if (command === 'native_ble_start_notifications') {
              setTimeout(() => notify?.({ payload: { device_id: 'native-ailink', data_base64: 'AQI=' } }), 0);
              return null;
            }
            if (command === 'native_pair_request') {
              return { status: 503, data: { error: 'trainer unavailable in native probe test' } };
            }
            if (command === 'native_trainer_status') {
              return { running: true, origin: window.location.origin };
            }
            if (command === 'native_set_paired_origin') {
              return null;
            }
            if (command === 'native_http_request') {
              const req = args?.request;
              if (!req) return { status: 400, data: { error: 'Missing request payload' } };
              try {
                const url = req.origin + req.path;
                const res = await fetch(url, {
                  method: req.method,
                  headers: req.headers,
                  body: req.body
                });
                const isJson = res.headers.get('content-type')?.includes('application/json');
                const data = isJson ? await res.json() : await res.text();
                return { status: res.status, data };
              } catch (err) {
                return { status: 500, data: { error: String(err) } };
              }
            }
            if (command === 'native_download') {
              const req = args?.request;
              if (!req) return { status: 400, body_base64: '', content_type: 'text/plain' };
              try {
                const url = req.origin + req.path;
                const res = await fetch(url, {
                  method: req.method,
                  headers: req.headers,
                  body: req.body
                });
                const blob = await res.blob();
                const reader = new FileReader();
                const base64Promise = new Promise<string>((resolve) => {
                  reader.onloadend = () => {
                    const result = reader.result as string;
                    const base64 = result.split(',')[1];
                    resolve(base64);
                  };
                });
                reader.readAsDataURL(blob);
                const body_base64 = await base64Promise;
                return { status: res.status, body_base64, content_type: res.headers.get('content-type') || 'application/octet-stream' };
              } catch {
                return { status: 500, body_base64: '', content_type: 'application/octet-stream' };
              }
            }
            return null;
          }
        },
        event: {
          listen: async (_event: string, listener: typeof notify) => {
            notify = listener;
            return () => { notify = null; };
          }
        }
      };
    });
    await gotoDashboardRoute(page, '/home');
    await page.getByRole('button', { name: /Validate native GATT/ }).click();
    // Scope to the probe's own status element — Home now has multiple role="status" regions.
    await expect(page.locator('.native-ble-result')).toContainText(/Native GATT verified: received 2 bytes from AiLink QA/);
    await expect(page.locator('.native-ble-result')).toContainText(/trainer telemetry remains the session source/i);
  });

  test('exposes trainer LAN pairing controls in Settings', async ({ page }) => {
    await gotoDashboardRoute(page, '/settings');
    await expect(page.getByLabel('Six-digit LAN pairing PIN')).toBeVisible();
    const pairButton = page.getByRole('button', { name: /Pair with PIN/ });
    await expect(pairButton).toBeVisible();
    await expect(pairButton).toBeDisabled();
    await page.getByLabel('Six-digit LAN pairing PIN').fill('123456');
    await expect(pairButton).toBeEnabled();
    await expect(page.locator('.lan-pin-box')).toHaveCount(0);
  });

  test('persists demo report review and structured sign-off through Material controls', async ({ page }) => {
    await mockDemoReportSession(page);
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/report');
    await expect(page.getByText(/DEMO MODE.*simulated vitals only/i)).toBeVisible();
    await page.getByLabel('Operator report notes').fill('Reviewed simulated trace only.');
    await page.getByRole('button', { name: /Save Report Notes/ }).click();
    await page.getByLabel('Operator name').fill('Field Operator');
    await page.getByLabel('Initials').fill('FO');
    await page.getByLabel('Validation comments').fill('Simulation marked non-clinical.');
    await page.getByRole('button', { name: /Record sign-off/ }).click();
    await expect(page.getByText(/Signed/).first()).toBeVisible();
  });

  test('shows subject placement zone guidance on the Home radar scope', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/home');

    const chip = page.locator('.placement-zone-chip');
    await expect(chip).toBeVisible();
    // Demo telemetry oscillates around 50 cm — inside the optimal band.
    await expect(chip).toHaveText('Sweet spot');
    await expect(chip).toHaveAttribute('data-zone', 'optimal');
    await expect(page.locator('.placement-hint')).not.toBeEmpty();
  });

  test('wires Ctrl+H handoff, Ctrl+Z undo feedback and the guarded D demo shortcut', async ({ page }) => {
    await page.route('**/api/events/subscribe**', route => route.fulfill({
      status: 200,
      contentType: 'text/event-stream',
      body: 'event: ping\ndata: {"ok":true}\n\n'
    }));
    await page.route('**/api/status**', route => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({
        ok: true,
        mode: 'live',
        active_session: { session_id: 'active-shortcut-session' }
      })
    }));
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.evaluate(() => {
      sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
      localStorage.setItem('rvt-demo-mode', '1');
    });
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await waitForUnlockedShell(page);
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });

    // Ctrl+H opens the operator handoff brief instead of a placeholder snackbar.
    await page.keyboard.press('Control+h');
    await expect(page.getByRole('heading', { name: 'Operator handoff' })).toBeVisible();
    await page.keyboard.press('Escape');
    await expect(page.getByRole('heading', { name: 'Operator handoff' })).toHaveCount(0);

    // Ctrl+Z reports the undo state truthfully (empty stack here).
    await page.keyboard.press('Control+z');
    await expect(page.locator('simple-snack-bar').last()).toContainText(/Nothing to undo|Undid/);

    // D can leave demo mode, but an active live session must block switching
    // simulated data back on until the operator stops that session.
    await page.keyboard.press('d');
    await expect(page.locator('simple-snack-bar').last()).toContainText('Demo mode off');
    await page.keyboard.press('d');
    await expect(page.locator('simple-snack-bar').last()).toContainText(
      'Stop the live session before switching to simulated data.'
    );
  });

  test('renders the session quality scorecard from the summary payload', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/report');

    const card = page.locator('.quality-card');
    await expect(card).toBeVisible();
    await expect(card.getByText('PQI lock')).toBeVisible();
    await expect(card.getByText('84.2%')).toBeVisible();
    await expect(card.locator('.quality-metrics-table tbody tr')).toHaveCount(2);
    await expect(card.locator('.quality-gate-chip[data-passed="true"]')).toHaveText([
      /Coverage gate/,
      /Agreement gate/,
      /Motion gate/,
      /Reference gate/
    ]);
    await expect(card.locator('.quality-gate-chip[data-passed="false"]')).toHaveCount(0);
  });

  test('overlays an operator-selected comparison session with a delta table', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/report');

    const picker = page.getByLabel('Compare against another session');
    await picker.click();
    // Demo mode seeds two sandbox sessions; pick the one that is not selected.
    await page.locator('.cdk-overlay-pane mat-option').filter({ hasNotText: 'None' }).first().click();

    await expect(page.locator('.compare-overlay-note')).toContainText('dashed line');
    const table = page.locator('.compare-delta-table');
    await expect(table).toBeVisible();
    await expect(table).toContainText('Mean HR (bpm)');
    await expect(table).toContainText('Verdict');

    // Switching the selected session clears the stale overlay.
    await page.locator('.session-chip[aria-pressed="false"]').first().click();
    await expect(table).toHaveCount(0);
  });

  test('keeps simulated provenance visible when printing a demo report', async ({ page }) => {
    await seedDemoMode(page);
    await gotoDashboardRoute(page, '/report');
    await page.emulateMedia({ media: 'print' });
    await expect(page.locator('#demoBanner')).toBeVisible();
    await expect(page.locator('#demoBanner')).toContainText('simulated vitals only');
  });

  test('exposes command search in the condensed mobile action menu', async ({ page }) => {
    if ((page.viewportSize()?.width || 0) > 760) return;
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await waitForUnlockedShell(page);
    await page.getByRole('button', { name: 'More console actions' }).click();
    await page.getByRole('menuitem', { name: /Search commands/ }).click();
    const dialog = page.getByRole('dialog');
    await expect(dialog).toContainText('Command Palette');
    await expect(page.getByRole('button', { name: 'Close' })).toBeVisible();
    await expectNoHorizontalOverflow(page);
    const paletteGeometry = await page.evaluate(() => {
      const viewportWidth = document.documentElement.clientWidth;
      const viewportHeight = window.innerHeight;
      const dialog = document.querySelector('[role="dialog"]')?.getBoundingClientRect();
      const close = Array.from(document.querySelectorAll('button'))
        .find((button) => button.textContent?.trim() === 'Close')
        ?.getBoundingClientRect();
      const rows = Array.from(document.querySelectorAll('.command-row')).slice(0, 8);
      const rowOverflow = rows
        .filter((row) => {
          const rect = row.getBoundingClientRect();
          return rect.left < (dialog?.left ?? 0) - 2 ||
            rect.right > (dialog?.right ?? viewportWidth) + 2 ||
            rect.right > viewportWidth + 2;
        })
        .map((row) => row.textContent?.trim().slice(0, 80));
      const leftAligned = rows.every((row) => {
        const rowRect = row.getBoundingClientRect();
        const mainRect = row.querySelector('.command-main')?.getBoundingClientRect();
        return !!mainRect && Math.abs(mainRect.left - rowRect.left) <= 2;
      });
      const list = document.querySelector('.palette-content mat-nav-list');
      const listScrolls = !!list && list.scrollHeight > list.clientHeight;
      return {
        dialogContained: !!dialog && dialog.top >= -2 && dialog.left >= -2 &&
          dialog.right <= viewportWidth + 2 && dialog.bottom <= viewportHeight + 2,
        closeVisible: !!close && close.bottom <= viewportHeight + 2 && close.right <= viewportWidth + 2,
        rowOverflow,
        leftAligned,
        listScrolls
      };
    });
    expect(paletteGeometry.dialogContained, JSON.stringify(paletteGeometry)).toBe(true);
    expect(paletteGeometry.closeVisible, JSON.stringify(paletteGeometry)).toBe(true);
    expect(paletteGeometry.rowOverflow, JSON.stringify(paletteGeometry.rowOverflow)).toEqual([]);
    expect(paletteGeometry.leftAligned).toBe(true);
    expect(paletteGeometry.listScrolls).toBe(true);
  });

  test('hydrates active-session actions and home history from trainer APIs', async ({ page }) => {
    let active = true;
    await page.route('**/sw.js', (route) => route.abort());
    await page.route('**/api/events/subscribe**', (route) => route.fulfill({
      status: 200,
      contentType: 'text/event-stream',
      headers: {
        'Cache-Control': 'no-cache',
        Connection: 'keep-alive'
      },
      body: active
        ? 'event: ping\ndata: {"ok":true}\n\n'
        : 'event: stopped\ndata: {"session_id":"session-active","reason":"completed"}\n\n'
    }));
    await page.route('**/api/status', (route) => {
      console.log(`[TEST ROUTE MOCK] api/status active variable is: ${active}`);
      return route.fulfill({
        status: 200,
        contentType: 'application/json',
        body: JSON.stringify({
          ok: true,
          active_session: active ? { session_id: 'session-active', subject: 'Subject A' } : null
        })
      });
    });
    await page.route('**/api/session/current/live_dashboard.json**', (route) => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({
        meta: active
          ? { status: 'running', session_id: 'session-active', elapsed_s: 5, remaining_s: 25 }
          : { status: 'idle', session_id: null, elapsed_s: 0, remaining_s: 0 },
        radar: {},
        ble: {},
        faults: [],
        events: [],
        series: {}
      })
    }));
    await page.route('**/api/sessions', (route) => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({
        items: [{
          session_id: 'session-active',
          started_at: '2026-05-24T00:00:00Z',
          duration_s: 30,
          subject: 'Subject A',
          verdict: { verdict: 'ready' }
        }]
      })
    }));

    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await expect(page.locator('.stop-btn:visible')).toBeEnabled();
    await page.getByRole('link', { name: /Home/ }).first().click();
    await expect(page.getByRole('dialog')).toContainText('Leave active session?');
    await page.getByRole('dialog').getByRole('button', { name: /Leave view/ }).click();
    await expect(page.getByText('Subject A', { exact: true })).toBeVisible();
    await expect(page.locator('.session-verdict-badge')).toHaveText('READY');

    active = false;
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await expect(page.getByText(/Standby — polling stream/i)).toBeVisible();
  });

  test('stopping through the command palette clears the active-session navigation guard', async ({ page }) => {
    // Keep this component-flow test on browser fetch; PWA routing is covered separately.
    await page.route('**/sw.js', route => route.abort());
    await page.route('**/api/events/subscribe**', route => route.fulfill({
      status: 200,
      contentType: 'text/event-stream',
      body: 'event: ping\ndata: {"ok":true}\n\n'
    }));
    await page.route('**/api/status', route => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({ ok: true, active_session: { session_id: 'session-active' } })
    }));
    await page.route('**/api/session/stop', route => route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({ ok: true })
    }));

    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await expect(page.getByRole('button', { name: /Stop Session/ })).toBeEnabled();
    await page.keyboard.press('Control+K');
    await page.getByLabel('Search commands').fill('Stop active session');
    await page.getByRole('button', { name: /Stop active session/ }).click();
    await page.getByRole('dialog').getByRole('button', { name: /Stop session/ }).click();

    await expect(page).toHaveURL(/\/report$/);
    await expect(page.getByText('Leave active session?')).toHaveCount(0);
  });

  test('exports alert history and audit evidence through Material actions', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.locator('.initial-loading-overlay').waitFor({ state: 'hidden', timeout: 10000 }).catch(() => {});
    await page.keyboard.press('Control+K');
    await expect(page.getByRole('dialog')).toBeVisible();
    await page.getByLabel('Search commands').fill('Open alerts');
    await page.getByRole('button', { name: /Open alerts/ }).click();
    await page.getByRole('button', { name: 'Test alert' }).click();
    await page.getByRole('button', { name: 'Export' }).click();
    const alertsDownloadPromise = page.waitForEvent('download');
    await page.getByRole('menuitem', { name: /Alert history CSV/ }).click();
    expect((await alertsDownloadPromise).suggestedFilename()).toBe('radar-vital-alert-history.csv');
    await page.getByRole('button', { name: 'Done' }).click();
    await expect(page.getByRole('dialog')).toHaveCount(0);

    await page.keyboard.press('Alt+6');
    await expect(page.getByText('Active Enforcement Logs')).toBeVisible();
    const auditExportButton = page.locator('.audit-card-header').getByRole('button', { name: 'Export' });
    const auditJsonItem = page.getByRole('menuitem', { name: /Audit JSON/ });
    await expect(async () => {
      if ((await auditExportButton.getAttribute('aria-expanded')) !== 'true') {
        await auditExportButton.scrollIntoViewIfNeeded();
        await auditExportButton.click();
      }
      await expect(auditJsonItem).toBeVisible({ timeout: 2000 });
    }).toPass({ timeout: 15000 });
    const auditDownloadPromise = page.waitForEvent('download');
    await auditJsonItem.click();
    expect((await auditDownloadPromise).suggestedFilename()).toBe('radar-vital-audit.json');
  });

  test('explicit demo mode streams telemetry and preserves snapshot capture', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.evaluate(() => {
      sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
      localStorage.setItem('rvt-demo-mode', '1');
    });
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await waitForUnlockedShell(page);

    await expect(page.locator('#demoBanner')).toBeVisible();
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });
    await enterLiveAdvanced(page);
    await expect(page.getByRole('button', { name: 'Capture snapshot instantly' })).toHaveCount(0);
    await page.getByRole('button', { name: /Pin Snapshot/ }).first().click();
    await page.getByRole('tab', { name: 'Snaps' }).click();
    await expect(page.getByText('Pinned Telemetry Snapshots')).toBeVisible();
    await expect(page.locator('.snap-card')).toHaveCount(1);
  });

  test('surfaces signal lock-state, confidence and readiness chips in demo mode', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.evaluate(() => {
      sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
      localStorage.setItem('rvt-demo-mode', '1');
    });
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await waitForUnlockedShell(page);
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });
    await enterLiveAdvanced(page);

    // Phase chip renders one of the firmware lock-state labels.
    const phaseChip = page.locator('.signal-status-chips .phase-chip');
    await expect(phaseChip).toBeVisible();
    await expect(phaseChip).toHaveText(
      /No subject detected|Warming up|Settling|Signal locked|Recovering after motion|Subject leaving/
    );

    // HR confidence badge renders a percentage from the demo payload.
    await expect(page.locator('.kpi-hr .kpi-conf-badge')).toContainText(/\d+%/);

    // Demo analysis advertises a readiness verdict chip.
    await expect(page.locator('.signal-status-chips .verdict-chip')).toContainText('Readiness:');

    // Waves tab renders the time-segmented SQI ribbons from PQI history.
    await page.getByRole('tab', { name: 'Waves' }).click();
    await expect(page.locator('.sqi-ribbon').first()).toBeVisible();
    expect(await page.locator('.sqi-ribbon .sqi-seg').count()).toBeGreaterThan(0);
  });

  test('restores live diagnostics and functional Material actions in demo mode', async ({ page }) => {
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await page.evaluate(() => {
      sessionStorage.setItem('rvt-operator-token', 'mock-test-operator-token');
      localStorage.setItem('rvt-demo-mode', '1');
    });
    await page.goto(DASHBOARD, { waitUntil: 'domcontentloaded' });
    await waitForUnlockedShell(page);
    await expect(page.locator('.kpi-hr .kpi-card-value strong')).not.toHaveText('--', { timeout: 5000 });
    await enterLiveAdvanced(page);
    const demoHeaderContained = await page.evaluate(() => {
      const banner = document.querySelector('#demoBanner')?.getBoundingClientRect();
      const topbar = document.querySelector('.topbar')?.getBoundingClientRect();
      return !!banner && !!topbar && topbar.top >= banner.bottom - 1;
    });
    expect(demoHeaderContained).toBe(true);
    if ((page.viewportSize()?.width || 0) <= 760) {
      const tabsContained = await page.evaluate(() => {
        const header = document.querySelector('.live-tabs-group .mat-mdc-tab-header')?.getBoundingClientRect();
        const tabs = Array.from(document.querySelectorAll('.live-tabs-group .mat-mdc-tab'))
          .map(element => element.getBoundingClientRect());
        return !!header && tabs.length === 6 &&
          tabs.every(tab => tab.left >= header.left - 1 && tab.right <= header.right + 1);
      });
      expect(tabsContained).toBe(true);
    }

    const notes = page.locator('textarea.notes-textarea');
    const expectVisibleCardsContained = async () => {
      await page.waitForTimeout(550);
      const overflowCards = await page.evaluate(() => {
        const main = document.querySelector('.main-content-scroll')?.getBoundingClientRect();
        if (!main) return ['main-content-scroll unavailable'];
        return Array.from(document.querySelectorAll('app-live .mat-mdc-card'))
          .filter(card => card.getClientRects().length > 0)
          .filter(card => {
            const rect = card.getBoundingClientRect();
            return rect.left < main.left - 1 || rect.right > main.right + 1;
          })
          .map(card => `${card.className}: ${Math.round(card.getBoundingClientRect().left)}..${Math.round(card.getBoundingClientRect().right)} outside ${Math.round(main.left)}..${Math.round(main.right)}`);
      });
      expect(overflowCards).toEqual([]);
    };
    await notes.fill('Baseline seated');
    await page.getByRole('button', { name: /Position/ }).click();
    const customTag = page.getByLabel('Custom tag');
    const addTag = page.getByRole('button', { name: /Add Tag/ });
    await customTag.fill('Calibration');
    await expect(customTag).toHaveValue('Calibration');
    await expect(addTag).toBeEnabled();
    await addTag.dispatchEvent('click');
    await expect(notes).toHaveValue(/Position change/);
    await expect(notes).toHaveValue(/Calibration/);

    const notesDownload = page.waitForEvent('download');
    await page.getByRole('button', { name: /Export session notes as text/ }).dispatchEvent('click');
    expect((await notesDownload).suggestedFilename()).toMatch(/^session-notes-.+\.txt$/);
    await expect(page.getByText('Target Tracking')).toBeVisible();
    await page.getByRole('button', { name: /Pin Frame/ }).dispatchEvent('click');

    await page.getByRole('tab', { name: 'Waves' }).click();
    await expect(page.getByText(/SQI \d+%/).first()).toBeVisible();
    await expectVisibleCardsContained();
    const waveDownload = page.waitForEvent('download');
    await page.getByRole('button', { name: /Download breathing waveform image/ }).dispatchEvent('click');
    expect((await waveDownload).suggestedFilename()).toMatch(/^breathing_waveform_\d+\.png$/);

    await page.getByRole('tab', { name: 'HR funnel' }).click();
    await expect(page.getByText('HR Funnel Telemetry')).toBeVisible();
    await expect(page.getByText('HR Stage Values')).toBeVisible();
    await expectVisibleCardsContained();
    await page.getByRole('radio', { name: '30s' }).dispatchEvent('click');
    await expect(page.getByText('Viewing 30 seconds')).toBeVisible();
    await page.getByRole('button', { name: /Reset heart rate chart window/ }).dispatchEvent('click');
    await expect(page.getByText('Viewing 120 seconds')).toBeVisible();

    await page.getByRole('tab', { name: 'RR funnel' }).click();
    await expect(page.getByText('RR Funnel Telemetry')).toBeVisible();
    await expect(page.getByText('RR Recovery Diagnostics')).toBeVisible();
    await expect(page.getByText('No RR-specific warnings')).toBeVisible();
    await expectVisibleCardsContained();
    const rrDownload = page.waitForEvent('download');
    await page.getByRole('button', { name: /Download respiration trend image/ }).dispatchEvent('click');
    expect((await rrDownload).suggestedFilename()).toMatch(/^respiration_trend_\d+\.png$/);

    await page.getByRole('tab', { name: 'Audit' }).click();
    await expect(page.getByText('Live Validation')).toBeVisible();
    await expect(page.getByText('Reason Histograms')).toBeVisible();
    await expect(page.getByText('BLE Reference Quality')).toBeVisible();
    await expect(page.getByText('Loop mean / max')).toBeVisible();
    await expect(page.getByText('Heap free / min')).toBeVisible();
    await expect(page.getByText('Firmware uptime')).toBeVisible();
    await expect(page.getByText('Radar UART overflow')).toBeVisible();
    await expect(page.getByText('Command RX / errors')).toBeVisible();
    await expectVisibleCardsContained();
    await page.getByRole('tab', { name: 'Snaps' }).click();
    await expect(page.locator('.snap-card')).toHaveCount(1);
    await expectVisibleCardsContained();
  });
});

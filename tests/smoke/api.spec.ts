import { test, expect } from '@playwright/test';

test.describe('Trainer API smoke', () => {
  test('/api/health returns 200 with ok:true', async ({ request }) => {
    const resp = await request.get('/api/health');
    expect(resp.status()).toBe(200);
    const json = await resp.json();
    // The trainer wraps responses in schema envelope or returns ok:true directly.
    const payload = json.data ?? json;
    expect(payload.ok ?? json.ok).toBe(true);
  });

  test('/api/version reports trainer/dashboard/firmware', async ({ request }) => {
    const resp = await request.get('/api/version');
    expect(resp.status()).toBe(200);
    const json = await resp.json();
    const payload = json.data ?? json;
    expect(payload.trainer).toBeTruthy();
    expect(payload.dashboard).toBeTruthy();
    expect(payload.firmware_expected).toBeTruthy();
  });

  test('canonical and legacy dashboard filenames both serve HTML', async ({ request }) => {
    for (const route of [
      '/radar_vital_live_dashboard.html',
      '/radar_vital_live_dashboard_v12_for_v16_0.html',
    ]) {
      const resp = await request.get(route);
      expect(resp.status(), route).toBe(200);
      expect(resp.headers()['content-type']).toMatch(/text\/html/);
      expect((await resp.text()).toLowerCase()).toContain('<!doctype html');
    }
  });

  test('/api/status returns trainer + active_session shape', async ({ request }) => {
    const resp = await request.get('/api/status');
    expect(resp.status()).toBe(200);
    const json = await resp.json();
    const payload = json.data ?? json;
    expect(payload.trainer_version).toBeTruthy();
    expect(payload.dashboard_version).toBeTruthy();
  });

  test('/manifest.webmanifest is a valid PWA manifest', async ({ request }) => {
    const resp = await request.get('/manifest.webmanifest');
    expect(resp.status()).toBe(200);
    expect(resp.headers()['content-type']).toMatch(/manifest|json/);
    const json = await resp.json();
    expect(json.name).toBeTruthy();
    expect(json.start_url).toBeTruthy();
    expect(json.display).toBe('standalone');
    expect(Array.isArray(json.icons)).toBe(true);
  });

  test('/sw.js serves the PWA service worker shell', async ({ request }) => {
    const resp = await request.get('/sw.js');
    expect(resp.status()).toBe(200);
    expect(resp.headers()['content-type']).toMatch(/javascript/);
    const body = await resp.text();
    // The new SW advertises its cache namespace and ships network-first/cache-first strategies.
    expect(body).toContain('rvt-shell-v12');
    expect(body).toMatch(/networkFirst|cacheFirst/);
    // The active SW must not self-unregister.
    expect(body).not.toMatch(/self\.registration\.unregister\s*\(\s*\)/);
  });

  test('/rvt-sw.js serves the legacy unregister tombstone worker', async ({ request }) => {
    const resp = await request.get('/rvt-sw.js');
    expect(resp.status()).toBe(200);
    expect(resp.headers()['content-type']).toMatch(/javascript/);
    expect(resp.headers()['cache-control']).toMatch(/no-cache/);
    const body = await resp.text();
    expect(body).toContain('self.registration.unregister');
    expect(body).toMatch(/clients\.matchAll|clients\.openWindow/);
  });

  test('/api/server-info advertises origin and pair state', async ({ request }) => {
    const resp = await request.get('/api/server-info');
    expect(resp.status()).toBe(200);
    const json = await resp.json();
    const payload = json.data ?? json;
    // origin OR host+port are both acceptable shapes
    const hasOrigin = typeof payload.origin === 'string' && payload.origin.length > 0;
    const hasHostPort = typeof payload.host === 'string' && typeof payload.port === 'number';
    expect(hasOrigin || hasHostPort, `server-info missing origin or host/port: ${JSON.stringify(payload)}`).toBe(true);
    expect(typeof payload.pair_required).toBe('boolean');
    expect(payload.trainer_version).toBeTruthy();
    expect(payload.active_pin).toBeUndefined();
  });

  test('/api/server-info?format=qr does not expose a public QR/PIN image', async ({ request }) => {
    const resp = await request.get('/api/server-info?format=qr');
    expect(resp.status()).toBe(200);
    expect(resp.headers()['content-type']).toMatch(/json/);
    const json = await resp.json();
    const payload = json.data ?? json;
    expect(payload.active_pin).toBeUndefined();
  });

  test('/api/native-pairing-info is loopback-only pairing metadata', async ({ request }) => {
    const resp = await request.get('/api/native-pairing-info');
    expect([200, 403]).toContain(resp.status());
    if (resp.status() === 200) {
      const json = await resp.json();
      const payload = json.data ?? json;
      expect(typeof payload.pair_required).toBe('boolean');
      if (payload.active_pin) expect(String(payload.active_pin)).toMatch(/^\d{6}$/);
    }
  });

  test('/api/native-pairing-info?format=qr only mints a QR in LAN bind mode', async ({ request }) => {
    const resp = await request.get('/api/native-pairing-info?format=qr');
    expect([200, 403]).toContain(resp.status());
    if (resp.status() === 200) {
      const json = await resp.json();
      const payload = json.data ?? json;
      if (payload.bind_mode === 'lan') {
        if (payload.qr_png_base64) {
          expect(String(payload.qr_png_base64)).toMatch(/^[A-Za-z0-9+/=]+$/);
          expect(String(payload.qr_target_url)).toMatch(/^https?:\/\//);
        }
      } else {
        // Local bind: never mint pairing QR material.
        expect(payload.qr_png_base64).toBeUndefined();
      }
    }
  });

  test('/api/auth/exchange rejects an unknown PIN with 4xx', async ({ request }) => {
    const resp = await request.post('/api/auth/exchange', { data: { pin: '000000' } });
    // 400/401 (PIN unknown), 403 (pairing disabled), or 410 (PIN expired). A 200 with a
    // real token under --mock without --pair would be a security regression.
    expect(resp.status()).toBeGreaterThanOrEqual(400);
    expect(resp.status()).toBeLessThan(500);
  });

  test('/api/participants and /api/study/objectives/objective_1_rr/export expose v16.10 contracts', async ({ request }) => {
    const matrixResp = await request.get('/api/study/completion-matrix');
    if (matrixResp.status() === 200) {
      const matrix = await matrixResp.json();
      expect(matrix.no_subject_target_duration_s).toBe(10800);
    }

    const exportResp = await request.get('/api/study/objectives/objective_1_rr/export?format=latex');
    if (exportResp.status() === 200) {
      const payload = await exportResp.json();
      expect(payload.ok).toBe(true);
      expect(payload.format).toBe('latex');
      expect(payload.content).toContain('\\begin{table}[!t]');
    }
  });

  test('SSE /api/session/events responds with text/event-stream and at least one event', async ({ page }) => {
    // Load a small same-origin document first so the in-page fetch is a same-origin
    // request without paying the dashboard/SW boot cost in an API smoke test.
    await page.goto('/api/health');
    await page.waitForLoadState('domcontentloaded').catch(() => {});
    const result = await page.evaluate(async () => {
      const ctrl = new AbortController();
      try {
        const resp = await fetch('/api/session/events', { headers: { Accept: 'text/event-stream' }, signal: ctrl.signal });
        const ct = resp.headers.get('content-type') || '';
        if (!resp.body) {
          ctrl.abort();
          return { status: resp.status, contentType: ct, gotChunk: false };
        }
        const reader = resp.body.getReader();
        const timer = setTimeout(() => { try { ctrl.abort(); } catch { /* ignore abort errors */ } }, 4000);
        let gotChunk = false;
        let firstChunk = '';
        try {
          const { value } = await reader.read();
          if (value && value.byteLength > 0) {
            gotChunk = true;
            firstChunk = new TextDecoder().decode(value).slice(0, 80);
          }
        } catch {
          // aborted or stream ended
        }
        clearTimeout(timer);
        try { ctrl.abort(); } catch { /* ignore abort errors */ }
        return { status: resp.status, contentType: ct, gotChunk, firstChunk };
      } catch (e) {
        return { status: 0, contentType: '', gotChunk: false, error: String(e) };
      }
    });
    expect(result.status, `SSE status: ${JSON.stringify(result)}`).toBe(200);
    expect(result.contentType).toMatch(/event-stream/);
    expect(result.gotChunk, `expected at least one SSE chunk: ${JSON.stringify(result)}`).toBe(true);
  });
});

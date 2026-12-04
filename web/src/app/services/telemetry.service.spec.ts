import { describe, it, expect, beforeEach, afterEach, vi } from "vitest";
import { signal, type WritableSignal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { TelemetryService } from './telemetry.service';
import { StateService } from './state.service';
import { ApiRequestError, ApiService } from './api.service';
import { AudioService } from './audio.service';
import { AuthService } from './auth.service';
import { PersistenceService } from './persistence.service';
import { OPERATOR_TOKEN_KEY } from './rvt-storage-keys';
import { SourceModeService } from './source-mode.service';
import { SseDriverService } from './sse-driver.service';

let mockEventSourceInstance: MockEventSource | null = null;
let mockEventSourceInstances: MockEventSource[] = [];

class MockEventSource {
  listeners: Record<string, Function[]> = {};
  onopen: Function | null = null;
  onerror: Function | null = null;
  closed = false;

  constructor(public url: string) {
    mockEventSourceInstance = this;
    mockEventSourceInstances.push(this);
  }

  addEventListener(event: string, callback: Function) {
    if (!this.listeners[event]) {
      this.listeners[event] = [];
    }
    this.listeners[event].push(callback);
  }

  close() {
    this.closed = true;
  }

  triggerEvent(event: string, data: any) {
    if (this.listeners[event]) {
      this.listeners[event].forEach(cb => cb(data));
    }
  }
}

describe('TelemetryService', () => {
  let service: TelemetryService;
  let mockPersistence: Partial<PersistenceService>;
  let mockAudio: Partial<AudioService>;
  let mockApi: Partial<ApiService>;
  let mockAuth: Pick<AuthService, 'isLocked' | 'lock'>;
  let authLockedSignal: WritableSignal<boolean>;
  let originalEventSource: any;

  beforeEach(() => {
    localStorage.clear();
    sessionStorage.clear();
    mockEventSourceInstance = null;
    mockEventSourceInstances = [];
    originalEventSource = window.EventSource;
    (window as any).EventSource = MockEventSource;

    mockPersistence = {
      quarantineLegacyLocalStorage: vi.fn().mockResolvedValue(undefined),
      get: vi.fn().mockResolvedValue(undefined),
      put: vi.fn().mockResolvedValue(undefined)
    };

    mockAudio = {
      playAlertBeep: vi.fn(),
      speakAlert: vi.fn()
    };

    mockApi = {
      currentApiBase: vi.fn().mockReturnValue(''),
      detectControlMode: vi.fn().mockResolvedValue(undefined),
      request: vi.fn().mockResolvedValue(undefined),
      hasPairToken: vi.fn().mockReturnValue(false),
      pairToken: vi.fn().mockReturnValue('')
    };
    authLockedSignal = signal(false);
    mockAuth = {
      isLocked: authLockedSignal,
      lock: vi.fn()
    };

    TestBed.configureTestingModule({
      providers: [
        TelemetryService,
        StateService,
        { provide: PersistenceService, useValue: mockPersistence },
        { provide: AudioService, useValue: mockAudio },
        { provide: ApiService, useValue: mockApi },
        { provide: AuthService, useValue: mockAuth }
      ]
    });
  });

  afterEach(() => {
    service?.stop();
    localStorage.clear();
    sessionStorage.clear();
    window.EventSource = originalEventSource;
    vi.restoreAllMocks();
  });

  it('should be created', () => {
    service = TestBed.inject(TelemetryService);
    expect(service).toBeTruthy();
  });

  it('should handle invalid JSON gracefully in SSE live event', async () => {
    const consoleWarnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});

    service = TestBed.inject(TelemetryService);

    // We need to wait for the effect to call startSse
    // Because effect() is scheduled. Since we mock detectControlMode(), we can await its resolution
    await new Promise(resolve => setTimeout(resolve, 0));

    // Force startSse if not started
    (service as any).startSse();

    expect(mockEventSourceInstance).toBeTruthy();

    const badDataEvent = new MessageEvent('live', { data: '{ invalid: json }' });

    // Trigger the event
    mockEventSourceInstance!.triggerEvent('live', badDataEvent);

    expect(consoleWarnSpy).toHaveBeenCalledWith('SSE live parse failed', expect.any(Error));
  });

  it('does not alert for standby zero vitals', () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);

    (service as any).applyLivePayload({
      meta: { status: 'waiting', active: false },
      radar: { reported_hr: 0, reported_rr: 0 }
    });

    expect(state.alertHistory()).toEqual([]);
    expect(mockAudio.playAlertBeep).not.toHaveBeenCalled();
    expect(mockAudio.speakAlert).not.toHaveBeenCalled();
  });

  it('keeps a status-witnessed session active while its first payload is unavailable', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    service.stop();
    (service as any).running = true;
    state.ctlStatus.set({
      ok: true,
      mode: 'live',
      active_session: { session_id: 'session-witness' }
    });
    state.sessionActive.set(true);
    state.currentSessionId.set('session-witness');
    (mockApi.request as ReturnType<typeof vi.fn>).mockRejectedValueOnce(new Error('NO_LIVE_DASHBOARD: no active session'));

    await (service as any).poll();

    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-witness');
    expect(state.ctlStatus()).toMatchObject({
      mode: 'live',
      last_poll_reason: 'No active telemetry payload yet'
    });
  });

  it('creates only one EventSource while an SSE token request is in flight', async () => {
    service = TestBed.inject(TelemetryService);
    await settle();
    service.stop();
    mockEventSourceInstances = [];
    mockEventSourceInstance = null;
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token');

    const tokenRequest = deferred<{ sse_token: string }>();
    (mockApi.request as ReturnType<typeof vi.fn>).mockImplementation(() => tokenRequest.promise);

    service.start();
    void (service as any).startSse();

    expect(mockApi.request).toHaveBeenCalledTimes(1);
    expect(mockEventSourceInstances).toHaveLength(0);

    tokenRequest.resolve({ sse_token: 'sse-token-1' });
    await settle();

    expect(mockEventSourceInstances).toHaveLength(1);
    expect(mockEventSourceInstances[0].url).toContain('sse-token-1');
  });

  it('does not create an EventSource after stop cancels token minting', async () => {
    service = TestBed.inject(TelemetryService);
    await settle();
    service.stop();
    mockEventSourceInstances = [];
    mockEventSourceInstance = null;
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token');

    const tokenRequest = deferred<{ sse_token: string }>();
    (mockApi.request as ReturnType<typeof vi.fn>).mockImplementation(() => tokenRequest.promise);

    service.start();
    service.stop();
    tokenRequest.resolve({ sse_token: 'unused-token' });
    await settle();

    expect(mockEventSourceInstances).toHaveLength(0);
  });

  it('rotates the one-use SSE token at the stream deadline without clearing session state', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    service.stop();
    mockEventSourceInstances = [];
    mockEventSourceInstance = null;
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token');
    (mockApi.request as ReturnType<typeof vi.fn>)
      .mockResolvedValueOnce({ sse_token: 'sse-token-1' })
      .mockResolvedValueOnce({ sse_token: 'sse-token-2' });
    state.sessionActive.set(true);
    state.currentSessionId.set('session-live-1');

    service.start();
    await settle();
    const firstSource = mockEventSourceInstances[0];

    firstSource.triggerEvent(
      'session_warning',
      new MessageEvent('session_warning', {
        data: JSON.stringify({ reason: 'deadline_approaching' })
      })
    );
    await settle();

    expect(firstSource.closed).toBe(true);
    expect(mockEventSourceInstances).toHaveLength(2);
    expect(mockEventSourceInstances[1].url).toContain('sse-token-2');
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-live-1');
  });

  it('stays polling-only after the SSE failure threshold until manual reconnect', async () => {
    vi.useFakeTimers();
    try {
      service = TestBed.inject(TelemetryService);
      await vi.advanceTimersByTimeAsync(0);
      const sseDriver = TestBed.inject(SseDriverService);

      for (const delay of [17_000, 32_000, 62_000]) {
        const failedSource = mockEventSourceInstances.at(-1)!;
        failedSource.onerror?.();
        expect(failedSource.closed).toBe(true);
        await vi.advanceTimersByTimeAsync(delay);
      }
      const fourthSource = mockEventSourceInstances.at(-1)!;
      fourthSource.onerror?.();

      expect(fourthSource.closed).toBe(true);
      expect(sseDriver.isPollingOnly()).toBe(true);
      const instancesAfterFallback = mockEventSourceInstances.length;

      await (service as any).startSse();
      expect(mockEventSourceInstances).toHaveLength(instancesAfterFallback);

      service.reconnect();
      await vi.advanceTimersByTimeAsync(0);
      expect(sseDriver.isPollingOnly()).toBe(false);
      expect(mockEventSourceInstances).toHaveLength(instancesAfterFallback + 1);
    } finally {
      vi.useRealTimers();
    }
  });

  it('marks live telemetry stale and disconnects transport synchronously when the browser goes offline', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    const liveSource = mockEventSourceInstances.at(-1)!;
    state.sessionActive.set(true);
    state.currentSessionId.set('session-live-offline');
    (service as any).applyLivePayload({
      meta: { status: 'running', session_id: 'session-live-offline' },
      radar: { reported_hr: 72, reported_rr: 15 }
    });

    window.dispatchEvent(new Event('offline'));

    expect(state.telemetryStale()).toBe(true);
    expect(state.ctlStatus()).toMatchObject({
      ok: false,
      mode: 'live',
      reason: 'browser_offline'
    });
    expect(liveSource.closed).toBe(true);
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-live-offline');
  });

  it('reconnects online without clobbering the active session identity', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    state.sessionActive.set(true);
    state.currentSessionId.set('session-live-recover');
    const instancesBeforeOffline = mockEventSourceInstances.length;

    window.dispatchEvent(new Event('offline'));
    window.dispatchEvent(new Event('online'));
    await settle();

    expect(mockEventSourceInstances).toHaveLength(instancesBeforeOffline + 1);
    expect(state.ctlStatus()).toMatchObject({
      ok: false,
      mode: 'live',
      reason: 'browser_online'
    });
    expect(state.telemetryStale()).toBe(true);
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-live-recover');

    mockEventSourceInstances.at(-1)!.triggerEvent(
      'live',
      new MessageEvent('live', {
        data: JSON.stringify({
          meta: { status: 'running', session_id: 'session-live-recover' },
          radar: { reported_hr: 73, reported_rr: 15 }
        })
      })
    );

    expect(state.ctlStatus()?.ok).toBe(true);
    expect(state.telemetryStale()).toBe(false);
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-live-recover');
  });

  it('drops a poll response that arrives after the browser goes offline', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    const response = deferred<Record<string, unknown>>();
    (mockApi.request as ReturnType<typeof vi.fn>).mockImplementation(() => response.promise);

    const poll = (service as any).poll();
    window.dispatchEvent(new Event('offline'));
    response.resolve({
      meta: { status: 'running', session_id: 'late-session' },
      radar: { reported_hr: 88, reported_rr: 18 }
    });
    await poll;

    expect(state.telemetryStale()).toBe(true);
    expect(state.currentSessionId()).not.toBe('late-session');
    expect(state.lastLivePayload()?.radar.reported_hr).not.toBe(88);
  });

  it('marks authentication required and locks operator session on HTTP 401 during poll', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    service.stop();
    (service as any).running = true;
    TestBed.inject(SourceModeService).setAutoDemoOnDisconnect(true);
    (mockApi.request as ReturnType<typeof vi.fn>).mockRejectedValueOnce(
      new ApiRequestError('Operator session expired', 401, 'UNAUTHORIZED')
    );

    await (service as any).poll();

    expect(state.autoDemoActive()).toBe(false);
    expect(state.ctlStatus()).toMatchObject({ ok: true, mode: 'live', reason: 'unauthenticated' });
    expect(mockAuth.lock).toHaveBeenCalledOnce();
  });

  it('removes window listeners when destroyed', () => {
    const removeSpy = vi.spyOn(window, 'removeEventListener');
    service = TestBed.inject(TelemetryService);

    TestBed.resetTestingModule();

    const removedEvents = removeSpy.mock.calls.map(call => call[0]);
    expect(removedEvents).toEqual(expect.arrayContaining(['offline', 'online', 'rvt-operator-authenticated']));
  });

  it('deduplicates unlock reconnects when isLocked transitions alongside rvt-operator-authenticated', async () => {
    authLockedSignal.set(true);
    service = TestBed.inject(TelemetryService);
    await settle();
    (mockApi.detectControlMode as ReturnType<typeof vi.fn>).mockClear();
    mockEventSourceInstances = [];

    authLockedSignal.set(false);
    window.dispatchEvent(new CustomEvent('rvt-operator-authenticated'));
    TestBed.tick();
    await settle();

    expect(mockApi.detectControlMode).not.toHaveBeenCalled();
    expect(mockEventSourceInstances).toHaveLength(1);
  });

  it('derives idle and starting states cleanly from HTTP 200 live_dashboard payloads', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    await settle();
    service.stop();
    (service as any).running = true;

    (mockApi.request as ReturnType<typeof vi.fn>).mockResolvedValueOnce({
      meta: { active: true, status: 'starting', session_id: 'live-starting-1' },
      radar: { rows: 0 }
    });
    await (service as any).poll();
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('live-starting-1');
    expect(state.ctlStatus()?.['last_poll_reason']).toBe('No active telemetry payload yet');

    (mockApi.request as ReturnType<typeof vi.fn>).mockResolvedValueOnce({
      meta: { active: false, status: 'waiting', note: 'No active telemetry session.' },
      radar: { rows: 0 }
    });
    await (service as any).poll();
    expect(state.sessionActive()).toBe(false);
    expect(state.currentSessionId()).toBeNull();
    expect(state.ctlStatus()?.['last_stop_reason']).toBe('No active telemetry session.');
  });

  it('wakes polling immediately when unpaused instead of waiting liveBufferSeconds', async () => {
    vi.useFakeTimers();
    try {
      service = TestBed.inject(TelemetryService);
      const state = TestBed.inject(StateService);
      await vi.advanceTimersByTimeAsync(0);
      service.stop();
      (service as any).running = true;
      state.liveBufferSeconds.set(120);
      state.paused.set(true);
      (mockApi.request as ReturnType<typeof vi.fn>).mockResolvedValue({
        meta: { active: false, status: 'waiting', note: 'No active telemetry session.' },
        radar: { rows: 0 }
      });
      (mockApi.request as ReturnType<typeof vi.fn>).mockClear();

      await (service as any).poll();
      expect(mockApi.request).not.toHaveBeenCalled();

      await vi.advanceTimersByTimeAsync(500);
      expect(mockApi.request).not.toHaveBeenCalled();

      state.paused.set(false);
      TestBed.tick();
      await vi.advanceTimersByTimeAsync(10);
      expect(mockApi.request).toHaveBeenCalledTimes(1);
    } finally {
      service?.stop();
      vi.useRealTimers();
    }
  });

  it('hydrates the initial snapshot when SSE opens before the initial poll runs', async () => {
    vi.useFakeTimers();
    try {
      authLockedSignal.set(true);
      service = TestBed.inject(TelemetryService);
      const state = TestBed.inject(StateService);
      TestBed.tick();
      sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token');
      (mockApi.request as ReturnType<typeof vi.fn>).mockImplementation(async (path: string) => {
        if (path === '/api/auth/sse-token') {
          return { sse_token: 'sse-open-hydrate-1' };
        }
        if (path.startsWith('/api/session/current/live_dashboard.json')) {
          return {
            meta: { status: 'idle', active: false, session_id: null },
            radar: {},
            ble: {}
          };
        }
        return undefined;
      });

      authLockedSignal.set(false);
      TestBed.tick();
      for (let i = 0; i < 8; i++) {
        await Promise.resolve();
      }

      const source = mockEventSourceInstances.at(-1)!;
      expect(source).toBeTruthy();
      expect(state.lastPayload()).toBeNull();

      source.onopen?.(new Event('open'));
      for (let i = 0; i < 8; i++) {
        await Promise.resolve();
      }
      await vi.advanceTimersByTimeAsync(0);

      const dashboardCalls = (mockApi.request as ReturnType<typeof vi.fn>).mock.calls
        .filter((call) => String(call[0]).startsWith('/api/session/current/live_dashboard.json'));
      expect(dashboardCalls).toHaveLength(1);
      expect(state.lastPayload()?.meta?.status).toBe('idle');
    } finally {
      service?.stop();
      vi.useRealTimers();
    }
  });

  it('ignores NO_ACTIVE_SESSION 404 during SSE-open initial hydration without alerting or auto-demo', async () => {
    service = TestBed.inject(TelemetryService);
    const state = TestBed.inject(StateService);
    TestBed.inject(SourceModeService).setAutoDemoOnDisconnect(true);
    await settle();
    service.stop();
    (service as any).running = true;
    state.lastPayload.set(null);

    (mockApi.request as ReturnType<typeof vi.fn>).mockRejectedValueOnce(
      new ApiRequestError('NO_ACTIVE_SESSION: no active session', 404, 'NO_ACTIVE_SESSION')
    );

    await (service as any).hydrateInitialPayload();

    expect(state.lastPayload()).toBeNull();
    expect(state.alertHistory()).toEqual([]);
    expect(state.autoDemoActive()).toBe(false);
  });
});

function deferred<T>() {
  let resolve!: (value: T) => void;
  const promise = new Promise<T>((res) => {
    resolve = res;
  });
  return { promise, resolve };
}

async function settle(): Promise<void> {
  await new Promise(resolve => setTimeout(resolve, 0));
}

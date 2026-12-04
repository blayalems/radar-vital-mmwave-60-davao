import { TestBed } from '@angular/core/testing';
import { afterEach, beforeEach, describe, expect, it } from 'vitest';
import { StateService, DEFAULT_KPI_THRESHOLDS } from './state.service';
import { PersistenceService } from './persistence.service';
import { SessionStore } from './stores/session.store';

describe('StateService', () => {
  let service: StateService;
  let mockPersistence: Partial<PersistenceService>;

  beforeEach(() => {
    TestBed.resetTestingModule();
    localStorage.clear();
    mockPersistence = {
      quarantineLegacyLocalStorage: vi.fn().mockResolvedValue(undefined),
      get: vi.fn().mockResolvedValue(undefined),
      put: vi.fn().mockResolvedValue(undefined)
    };

    TestBed.configureTestingModule({
      providers: [
        StateService,
        { provide: PersistenceService, useValue: mockPersistence }
      ]
    });

    service = TestBed.inject(StateService);
  });

  afterEach(() => {
    TestBed.resetTestingModule();
    localStorage.clear();
  });

  it('should be created', () => {
    expect(service).toBeTruthy();
  });

  it('should initialize with default states', () => {
    expect(service.currentView()).toBe('live');
    expect(service.activeTab()).toBe('tab-overview');
    expect(service.ctlOn()).toBe(false);
    expect(service.paused()).toBe(false);
    // The Radar Vital Redesign prototype defaults to the light theme.
    expect(service.theme()).toBe('light');
    expect(service.kpiThresholds()).toEqual(DEFAULT_KPI_THRESHOLDS);
  });

  it('should update theme and store it', () => {
    service.theme.set('night');
    expect(service.theme()).toBe('night');
  });

  it('treats a trainer sandbox response as a demo data source', () => {
    service.ctlStatus.set({ ok: true, mode: 'sandbox' });

    expect(service.demoSourceActive()).toBe(true);
    expect(service.storageScope()).toBe('demo');
  });

  it('refuses to switch a real active session to simulated data', () => {
    const sessionStore = TestBed.inject(SessionStore);
    sessionStore.ctlStatus.set({
      ok: true,
      mode: 'live',
      active_session: { session_id: 'state-live-session' }
    });
    sessionStore.sessionActive.set(true);
    sessionStore.currentSessionId.set('state-live-session');

    expect(service.trySetDemoMode(true)).toBe(false);
    expect(service.trySetAutoDemoActive(true)).toBe(false);
    expect(service.demoMode()).toBe(false);
    expect(service.autoDemoActive()).toBe(false);
    expect(service.storageScope()).toBe('live');
  });

  it('should handle alert updates', () => {
    service.pushAlert('Test warning', 'warn', 'unit-test');
    const alerts = service.alertHistory();
    expect(alerts.length).toBe(1);
    expect(alerts[0].msg).toBe('Test warning');
    expect(alerts[0].severity).toBe('warn');
    expect(alerts[0].source).toBe('unit-test');
  });

  it('should toggle and manage alert pins', () => {
    const alertId = 'alert_12345';
    service.toggleAlertPin(alertId);
    expect(service.alertPins()).toContain(alertId);

    service.toggleAlertPin(alertId);
    expect(service.alertPins()).not.toContain(alertId);
  });

  it('should dismiss alerts and unpin them', () => {
    const alertId = 'alert_99999';
    service.alertHistory.set([{ id: alertId, ts: Date.now(), msg: 'Test warning', severity: 'warn', source: 'telemetry' }]);
    service.alertPins.set([alertId]);

    service.dismissAlert(alertId);
    expect(service.alertHistory()[0].dismissed).toBe(true);
    expect(service.alertPins()).not.toContain(alertId);
  });

  it('should snooze alerts', () => {
    const alertId = 'alert_55555';
    service.alertHistory.set([{ id: alertId, ts: Date.now(), msg: 'Test warning', severity: 'warn', source: 'telemetry' }]);
    
    service.snoozeAlert(alertId, 5);
    expect(service.alertHistory()[0].snoozedUntil).toBeGreaterThan(Date.now());
  });

  it('should respect haptic feedback mute triggers', () => {
    if (!('vibrate' in navigator)) {
      (navigator as any).vibrate = vi.fn();
    }
    const vibrateSpy = vi.spyOn(navigator, 'vibrate').mockImplementation(() => true);
    
    service.hxMode.set('off');
    service.triggerHaptic('tap');
    expect(vibrateSpy).not.toHaveBeenCalled();

    service.hxMode.set('on');
    service.triggerHaptic('tap');
    expect(vibrateSpy).toHaveBeenCalled();

    const originalDescriptor = Object.getOwnPropertyDescriptor(navigator, 'userActivation');
    Object.defineProperty(navigator, 'userActivation', {
      configurable: true,
      value: { hasBeenActive: false }
    });
    vibrateSpy.mockClear();
    service.triggerHaptic('tap');
    expect(vibrateSpy).not.toHaveBeenCalled();
    if (originalDescriptor) {
      Object.defineProperty(navigator, 'userActivation', originalDescriptor);
    } else {
      delete (navigator as any).userActivation;
    }

    vibrateSpy.mockRestore();
  });

  it('clears stale sandbox sessionItems when switching storage scope from demo to live', async () => {
    service.ctlStatus.set({ ok: true, mode: 'sandbox' });
    service.sessionItems.set([
      {
        session_id: 'sandbox_demo_1',
        started_at: '2026-12-03T00:00:00Z',
        duration_s: 120,
        subject: 'demo-A',
        operator: 'Demo',
        verdict: 'demo',
        summary: 'Demo',
        sandbox: true
      }
    ]);
    TestBed.tick();
    await new Promise(resolve => setTimeout(resolve, 0));
    expect(service.storageScope()).toBe('demo');
    expect(service.sessionItems()).toHaveLength(1);

    service.ctlStatus.set({ ok: true, mode: 'live' });
    TestBed.tick();
    await new Promise(resolve => setTimeout(resolve, 0));

    expect(service.storageScope()).toBe('live');
    expect(service.sessionItems()).toEqual([]);
  });

  it('keeps scopedHydrated fail-closed on IndexedDB read errors until retryScopedHydration succeeds', async () => {
    (mockPersistence.get as ReturnType<typeof vi.fn>).mockRejectedValue(new Error('IndexedDB unavailable'));
    const warnSpy = vi.spyOn(console, 'warn').mockImplementation(() => {});

    service.ctlStatus.set({ ok: true, mode: 'sandbox' });
    TestBed.tick();
    await new Promise(resolve => setTimeout(resolve, 0));

    expect(service.scopedHydrationError()).toBe('IndexedDB unavailable');
    service.pushAlert('Post-failure alert', 'warn', 'unit-test');
    TestBed.tick();
    await new Promise(resolve => setTimeout(resolve, 0));
    expect(mockPersistence.put).not.toHaveBeenCalled();

    (mockPersistence.get as ReturnType<typeof vi.fn>).mockResolvedValue(undefined);
    await service.retryScopedHydration();
    expect(service.scopedHydrationError()).toBeNull();

    service.pushAlert('Recovered alert', 'warn', 'unit-test');
    TestBed.tick();
    await new Promise(resolve => setTimeout(resolve, 0));
    expect(mockPersistence.put).toHaveBeenCalledWith('alert-history', 'demo', service.alertHistory());
    warnSpy.mockRestore();
  });
});

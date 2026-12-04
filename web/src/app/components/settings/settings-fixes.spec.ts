import { signal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { MatDialog } from '@angular/material/dialog';
import { MatSnackBar } from '@angular/material/snack-bar';
import { Router } from '@angular/router';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { ApiService } from '../../services/api.service';
import { AudioService } from '../../services/audio.service';
import { BluetoothService } from '../../services/bluetooth.service';
import { DynamicColorService } from '../../services/dynamic-color.service';
import { IdleLockService } from '../../services/idle-lock.service';
import { IssueReportService } from '../../services/issue-report.service';
import { ServerLifecycleService } from '../../services/server-lifecycle.service';
import { SourceModeService } from '../../services/source-mode.service';
import { StateService } from '../../services/state.service';
import { UpdateService } from '../../services/update.service';
import { SettingsComponent } from './settings.component';

describe('SettingsComponent fixes', () => {
  let state: StateService;
  let serverAddress: ReturnType<typeof signal<string>>;
  let serverStatus: ReturnType<typeof signal<'running' | 'offline'>>;
  let setServerAddress: ReturnType<typeof vi.fn>;
  let retryConnection: ReturnType<typeof vi.fn>;
  let snackOpen: ReturnType<typeof vi.fn>;
  let sourceMode: SourceModeService;
  let component: SettingsComponent;

  beforeEach(() => {
    localStorage.clear();
    serverAddress = signal('http://127.0.0.1:8765');
    serverStatus = signal<'running' | 'offline'>('offline');
    setServerAddress = vi.fn((v: string) => {
      serverAddress.set(v);
      return v;
    });
    retryConnection = vi.fn().mockResolvedValue(undefined);
    snackOpen = vi.fn();

    TestBed.configureTestingModule({
      providers: [
        SourceModeService,
        DynamicColorService,
        StateService,
        { provide: AudioService, useValue: { playAlertBeep: vi.fn(), speakAlert: vi.fn() } },
        { provide: ApiService, useValue: { request: vi.fn(), exchangePairPin: vi.fn() } },
        { provide: BluetoothService, useValue: { isSupported: vi.fn(() => false) } },
        { provide: IdleLockService, useValue: { timeoutMinutes: signal(0), setTimeoutMinutes: vi.fn(), lock: vi.fn() } },
        { provide: IssueReportService, useValue: { diagnosticsEnabled: signal(true) } },
        {
          provide: ServerLifecycleService,
          useValue: {
            serverAddress,
            status: serverStatus,
            platform: signal('exe' as const),
            bindMode: signal('local' as const),
            setServerAddress,
            retryConnection,
          },
        },
        { provide: UpdateService, useValue: { checkForUpdates: vi.fn(), installAvailable: vi.fn(), state: signal({ phase: 'idle' }), installButtonLabel: signal('Install') } },
        { provide: Router, useValue: { navigate: vi.fn() } },
        { provide: MatDialog, useValue: { open: vi.fn() } },
        { provide: MatSnackBar, useValue: { open: snackOpen } },
      ],
    });

    sourceMode = TestBed.inject(SourceModeService);
    state = TestBed.inject(StateService);
    component = TestBed.runInInjectionContext(() => new SettingsComponent());
    TestBed.tick();
  });

  afterEach(() => {
    vi.restoreAllMocks();
    TestBed.resetTestingModule();
  });

  it('syncs endpointInput when serverAddress updates and keeps user edits intact', () => {
    const exposed = component as unknown as {
      endpointInput: () => string;
      onEndpointInputChange(v: string): void;
    };

    expect(exposed.endpointInput()).toBe('http://127.0.0.1:8765');

    serverAddress.set('http://127.0.0.1:9455');
    TestBed.tick();
    expect(exposed.endpointInput()).toBe('http://127.0.0.1:9455');

    exposed.onEndpointInputChange('http://192.168.1.42:8765');
    serverAddress.set('http://127.0.0.1:9999');
    TestBed.tick();
    expect(exposed.endpointInput()).toBe('http://192.168.1.42:8765');
  });

  it('reports disconnected live telemetry when trainer is unavailable and autoDemoOnDisconnect is off', async () => {
    sourceMode.setManualDemo(false);
    sourceMode.setAutoDemoOnDisconnect(false);

    await component.reconnectTrainer();

    expect(snackOpen).toHaveBeenCalledWith(
      'Trainer unavailable; live telemetry remains disconnected.',
      'Dismiss',
      { duration: 5000 },
    );
  });

  it('clamps threshold sliders and preserves hrLow < hrHigh and rrLow < rrHigh', () => {
    component.onThresholdSliderChange('hrHigh', 60);
    component.onThresholdSliderChange('hrLow', 75);
    expect(state.kpiThresholds().hrLow).toBeLessThan(state.kpiThresholds().hrHigh);

    component.onThresholdSliderChange('rrLow', 20);
    component.onThresholdSliderChange('rrHigh', 10);
    expect(state.kpiThresholds().rrLow).toBeLessThan(state.kpiThresholds().rrHigh);
    expect(state.kpiThresholds().hrHigh).toBeGreaterThanOrEqual(60);
    expect(state.kpiThresholds().rrLow).toBeGreaterThanOrEqual(2);
  });
});

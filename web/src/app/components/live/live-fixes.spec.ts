import { signal } from '@angular/core';
import { TestBed } from '@angular/core/testing';
import { MatDialog } from '@angular/material/dialog';
import { MatSnackBar } from '@angular/material/snack-bar';
import { Router } from '@angular/router';
import { of } from 'rxjs';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { AnnotationService } from '../../services/annotation.service';
import { ApiService } from '../../services/api.service';
import { AudioService } from '../../services/audio.service';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { ServerLifecycleService } from '../../services/server-lifecycle.service';
import { StateService } from '../../services/state.service';
import { TelemetryService } from '../../services/telemetry.service';
import { LiveComponent } from './live.component';

describe('LiveComponent fixes', () => {
  let state: StateService;
  let dialogOpen: ReturnType<typeof vi.fn>;
  let snackOpen: ReturnType<typeof vi.fn>;
  let saveAnnotation: ReturnType<typeof vi.fn>;
  let loadAnnotations: ReturnType<typeof vi.fn>;
  let component: LiveComponent;

  beforeEach(() => {
    localStorage.clear();
    dialogOpen = vi.fn().mockReturnValue({ afterClosed: () => of('Deep breath') });
    snackOpen = vi.fn();
    saveAnnotation = vi.fn().mockResolvedValue(undefined);
    loadAnnotations = vi.fn().mockResolvedValue(undefined);

    TestBed.configureTestingModule({
      providers: [
        StateService,
        { provide: ApiService, useValue: { request: vi.fn() } },
        { provide: TelemetryService, useValue: { stopSession: vi.fn() } },
        { provide: AudioService, useValue: { playAlertBeep: vi.fn(), speakAlert: vi.fn() } },
        {
          provide: ServerLifecycleService,
          useValue: {
            blocksLive: signal(false),
            platform: signal('remote' as const),
            lastError: signal(''),
            startServer: vi.fn(),
            retryConnection: vi.fn(),
          },
        },
        {
          provide: AnnotationService,
          useValue: {
            currentAnnotations: signal([]),
            canAnnotate: vi.fn(() => Boolean(state.currentSessionId()) && state.sessionActive()),
            loadAnnotations,
            saveAnnotation,
          },
        },
        { provide: ChartRenderSchedulerService, useValue: { request: vi.fn(), cancel: vi.fn(), canvasVisible: vi.fn(() => true) } },
        { provide: Router, useValue: { navigate: vi.fn() } },
        { provide: MatDialog, useValue: { open: dialogOpen } },
        { provide: MatSnackBar, useValue: { open: snackOpen } },
      ],
    });

    state = TestBed.inject(StateService);
    component = TestBed.runInInjectionContext(() => new LiveComponent());
    TestBed.tick();
  });

  afterEach(() => {
    component.ngOnDestroy();
    vi.restoreAllMocks();
    TestBed.resetTestingModule();
  });

  it('deduplicates repeated telemetry ingestion across tab switches and updates baStats reactively', () => {
    const payload = {
      ts: 1700000001,
      meta: { status: 'running', seq: 1 },
      radar: { reported_hr: 72, reported_rr: 14, pqi_heart: 0.85, pqi_breath: 0.8, candidate_conf: 0.9 },
      ble: { hr: 70, rr: 15 },
    };

    state.lastPayload.set(payload as never);
    TestBed.tick();

    state.activeTab.set('tab-hr');
    state.theme.set('dark');
    state.zenMode.set(true);
    TestBed.tick();

    const exposed = component as unknown as {
      pqiHeartHist: () => number[];
      baStats: () => { meanDiff: number } | null;
    };
    expect(exposed.pqiHeartHist()).toEqual([0.85]);
    expect(exposed.baStats()).toBeNull();

    // Push a distinct second sample -> baStats updates reactively (>= 2 pairs)
    state.lastPayload.set({
      ts: 1700000002,
      meta: { status: 'running', seq: 2 },
      radar: { reported_hr: 76, reported_rr: 14, pqi_heart: 0.9, pqi_breath: 0.82, candidate_conf: 0.9 },
      ble: { hr: 70, rr: 15 },
    } as never);
    TestBed.tick();

    expect(exposed.pqiHeartHist()).toEqual([0.85, 0.9]);
    expect(exposed.baStats()?.meanDiff).toBe(4);
  });

  it('deduplicates identical snapshots normalized through TelemetryService.applyLivePayload() despite advancing receipt timestamps', () => {
    component.ngOnDestroy();
    TestBed.resetTestingModule();
    TestBed.configureTestingModule({
      providers: [
        TelemetryService,
        StateService,
        {
          provide: ApiService,
          useValue: {
            currentApiBase: vi.fn().mockReturnValue(''),
            detectControlMode: vi.fn().mockResolvedValue(undefined),
            request: vi.fn().mockResolvedValue(undefined),
            hasPairToken: vi.fn().mockReturnValue(false),
            pairToken: vi.fn().mockReturnValue(''),
          },
        },
        { provide: AudioService, useValue: { playAlertBeep: vi.fn(), speakAlert: vi.fn() } },
        {
          provide: ServerLifecycleService,
          useValue: {
            blocksLive: signal(false),
            platform: signal('remote' as const),
            lastError: signal(''),
            startServer: vi.fn(),
            retryConnection: vi.fn(),
          },
        },
        {
          provide: AnnotationService,
          useValue: {
            currentAnnotations: signal([]),
            canAnnotate: vi.fn(() => false),
            loadAnnotations: vi.fn().mockResolvedValue(undefined),
            saveAnnotation: vi.fn().mockResolvedValue(undefined),
          },
        },
        { provide: ChartRenderSchedulerService, useValue: { request: vi.fn(), cancel: vi.fn(), canvasVisible: vi.fn(() => true) } },
        { provide: Router, useValue: { navigate: vi.fn() } },
        { provide: MatDialog, useValue: { open: dialogOpen } },
        { provide: MatSnackBar, useValue: { open: snackOpen } },
      ],
    });

    const telemetry = TestBed.inject(TelemetryService);
    const live = TestBed.runInInjectionContext(() => new LiveComponent());
    TestBed.tick();

    const applyLivePayload = (telemetry as unknown as {
      applyLivePayload(payload: Record<string, unknown>): boolean;
    }).applyLivePayload.bind(telemetry);

    const snapshot = {
      meta: { status: 'running', elapsed_s: 12.5 },
      radar: { rows: 250, reported_hr: 72, reported_rr: 14, pqi_heart: 0.85, pqi_breath: 0.8, candidate_conf: 0.9 },
      ble: { hr: 70, rr: 15 },
      series: { ts: [12.0, 12.5] },
    };

    const nowSpy = vi.spyOn(Date, 'now');
    try {
      nowSpy.mockReturnValue(1700000100000);
      expect(applyLivePayload(structuredClone(snapshot))).toBe(true);
      TestBed.tick();

      nowSpy.mockReturnValue(1700000100500);
      expect(applyLivePayload(structuredClone(snapshot))).toBe(true);
      TestBed.tick();

      const exposed = live as unknown as {
        pqiHeartHist: () => number[];
        pqiBreathHist: () => number[];
        baStats: () => { meanDiff: number } | null;
      };
      expect(exposed.pqiHeartHist()).toEqual([0.85]);
      expect(exposed.pqiBreathHist()).toEqual([0.8]);
      expect(exposed.baStats()).toBeNull();

      nowSpy.mockReturnValue(1700000101000);
      expect(applyLivePayload({
        ...structuredClone(snapshot),
        meta: { status: 'running', elapsed_s: 13.0 },
        radar: { rows: 260, reported_hr: 76, reported_rr: 14, pqi_heart: 0.9, pqi_breath: 0.82, candidate_conf: 0.9 },
        series: { ts: [12.5, 13.0] },
      })).toBe(true);
      TestBed.tick();

      expect(exposed.pqiHeartHist()).toEqual([0.85, 0.9]);
      expect(exposed.pqiBreathHist()).toEqual([0.8, 0.82]);
      expect(exposed.baStats()?.meanDiff).toBe(4);
    } finally {
      live.ngOnDestroy();
      telemetry.stop();
      nowSpy.mockRestore();
    }
  });

  it('generates distinct snapshot IDs even within the same millisecond', () => {
    vi.spyOn(Date, 'now').mockReturnValue(1700000000000);
    state.lastPayload.set({
      radar: { reported_hr: 70, reported_rr: 14, distance_cm: 65 },
      ble: { hr: 71, rr: 14 },
    } as never);

    component.captureSnapshot();
    component.captureSnapshot();

    const snaps = state.snaps();
    expect(snaps).toHaveLength(2);
    expect(snaps[0].id).not.toBe(snaps[1].id);
  });

  it('blocks handleChartClick before opening dialog when no recording session is active, and falls back when crypto.randomUUID is unavailable', async () => {
    const target = {
      getBoundingClientRect: () => ({ left: 0, width: 200 }),
    } as unknown as HTMLElement;
    const clickEvent = { currentTarget: target, clientX: 100 } as unknown as MouseEvent;

    await component.handleChartClick(clickEvent, 'hr');
    expect(dialogOpen).not.toHaveBeenCalled();
    expect(snackOpen).toHaveBeenCalled();

    state.currentSessionId.set('sess-live-1');
    state.sessionActive.set(true);
    TestBed.tick();

    const cryptoSpy = vi.spyOn(globalThis, 'crypto', 'get').mockReturnValue({} as Crypto);
    await component.handleChartClick(clickEvent, 'hr');
    cryptoSpy.mockRestore();

    expect(dialogOpen).toHaveBeenCalledTimes(1);
    expect(saveAnnotation).toHaveBeenCalledWith(
      'hr',
      expect.objectContaining({
        label: 'Deep breath',
        id: expect.stringMatching(/^ann_/),
      }),
      'upsert',
    );
  });

  it('resets session-scoped Live inputs when currentSessionId transitions to null without clearing BA on note edits', () => {
    state.currentSessionId.set('sess-1');
    TestBed.tick();
    state.lastPayload.set({
      ts: 1,
      meta: { status: 'running', seq: 1 },
      radar: { reported_hr: 72, reported_rr: 14 },
      ble: { hr: 70, rr: 14 },
    } as never);
    TestBed.tick();
    state.lastPayload.set({
      ts: 2,
      meta: { status: 'running', seq: 2 },
      radar: { reported_hr: 74, reported_rr: 15 },
      ble: { hr: 70, rr: 14 },
    } as never);
    TestBed.tick();

    component.customTagInput = 'cough';
    component.saveSessionNotes('Baseline steady');
    TestBed.tick();

    const exposed = component as unknown as {
      baStats: () => { meanDiff: number } | null;
      ghostSessionActive: { set(v: boolean): void; (): boolean };
      compareSelection: { set(v: string[]): void; (): string[] };
    };
    exposed.ghostSessionActive.set(true);
    exposed.compareSelection.set(['s1']);
    expect(exposed.baStats()).not.toBeNull();

    state.currentSessionId.set(null);
    TestBed.tick();

    expect(component.sessionNotesInput).toBe('');
    expect(component.customTagInput).toBe('');
    expect(exposed.ghostSessionActive()).toBe(false);
    expect(exposed.compareSelection()).toEqual([]);
    expect(exposed.baStats()).toBeNull();
    expect(loadAnnotations).toHaveBeenCalledWith('');
  });
});

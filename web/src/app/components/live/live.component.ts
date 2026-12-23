import { ChangeDetectionStrategy, Component, inject, OnInit, OnDestroy, ElementRef, ViewChild, AfterViewInit, effect, HostListener, signal, computed, untracked } from '@angular/core';
import { Router } from '@angular/router';

// Angular Material 3 modules
import { MatCardModule } from '@angular/material/card';
import { MatTabsModule } from '@angular/material/tabs';
import { MatTabChangeEvent } from '@angular/material/tabs';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatDialog, MatDialogModule } from '@angular/material/dialog';
import { MatSnackBar, MatSnackBarModule } from '@angular/material/snack-bar';
import { MatButtonToggleModule } from '@angular/material/button-toggle';
import { MatChipsModule } from '@angular/material/chips';
import { MatProgressBarModule } from '@angular/material/progress-bar';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { firstValueFrom } from 'rxjs';

import { StateService } from '../../services/state.service';
import { I18nService } from '../../services/i18n.service';
import { TranslatePipe } from '../../i18n/translate.pipe';
import { ApiService } from '../../services/api.service';
import { TelemetryService } from '../../services/telemetry.service';
import { AudioService } from '../../services/audio.service';
import { UndoService } from '../../services/undo.service';
import { AnnotationService } from '../../services/annotation.service';
import { ServerLifecycleService } from '../../services/server-lifecycle.service';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';
import { ChartAnnotation, SnapshotRecord } from '../../models/rvt.models';
import { ConfirmDialogComponent } from '../confirm-dialog/confirm-dialog.component';
import { describePlacementZone } from '../home/placement-zone';
import { LivePromptDialogComponent } from './live-prompt-dialog.component';
import { describeLiveStatus, LiveStatusDescription } from './live-status';
import { LiveAuditTabComponent } from './tabs/live-audit-tab.component';
import { LiveHrTabComponent } from './tabs/live-hr-tab.component';
import { LiveOverviewTabComponent } from './tabs/live-overview-tab.component';
import { LiveRrTabComponent } from './tabs/live-rr-tab.component';
import { LiveSnapsTabComponent } from './tabs/live-snaps-tab.component';
import { LiveWavesTabComponent } from './tabs/live-waves-tab.component';
import {
  LiveAuditTabViewModel,
  LiveHrTabViewModel,
  LiveOverviewTabViewModel,
  LiveRrTabViewModel,
  LiveSnapsTabViewModel,
  LiveWavesTabViewModel
} from './live-tab-view-models';

type BlandAltmanMetric = 'hr' | 'rr';

interface BlandAltmanPair {
  mean: number;
  diff: number;
  pqi: number;
}
import { KpiZoomDialogComponent } from '../kpi-zoom-dialog/kpi-zoom-dialog.component';

type TrendRange = 30 | 60 | 120 | 'max';

interface BiasBucket {
  label: string;
  bias: number;
  count: number;
  width: number;
}

@Component({
  selector: 'app-live',
  imports: [
    MatCardModule,
    MatTabsModule,
    MatButtonModule,
    MatIconModule,
    MatDialogModule,
    MatSnackBarModule,
    MatButtonToggleModule,
    MatChipsModule,
    MatProgressBarModule,
    MatProgressSpinnerModule,
    LiveAuditTabComponent,
    LiveHrTabComponent,
    LiveOverviewTabComponent,
    LiveRrTabComponent,
    LiveSnapsTabComponent,
    LiveWavesTabComponent,
    TranslatePipe
  ],
  templateUrl: './live.component.html',
  styleUrl: './live.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class LiveComponent implements OnInit, OnDestroy, AfterViewInit {
  private static readonly LIVE_STATUS_DEBOUNCE_MS = 1500;

  protected readonly state = inject(StateService);
  protected readonly i18n = inject(I18nService);
  protected readonly api = inject(ApiService);
  protected readonly telemetry = inject(TelemetryService);
  protected readonly audio = inject(AudioService);
  protected readonly serverLifecycle = inject(ServerLifecycleService);
  private readonly router = inject(Router);
  private readonly dialog = inject(MatDialog);
  private readonly snackBar = inject(MatSnackBar);
  protected readonly undoService = inject(UndoService);
  protected readonly annotationService = inject(AnnotationService);
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });

  protected readonly Math = Math;
  protected readonly NaN = Number.NaN;

  protected openServerSettings(): void {
    this.router.navigate(['/settings']);
    this.state.triggerHaptic('tap');
  }

  protected retryServerFromLive(): void {
    this.state.triggerHaptic('tap');
    if (this.serverLifecycle.platform() === 'exe') {
      void this.serverLifecycle.startServer();
    } else {
      void this.serverLifecycle.retryConnection();
    }
  }

  // Canvas element references for dynamic renderers
  @ViewChild(LiveHrTabComponent) hrTab?: LiveHrTabComponent;
  @ViewChild(LiveOverviewTabComponent) overviewTab?: LiveOverviewTabComponent;
  @ViewChild(LiveRrTabComponent) rrTab?: LiveRrTabComponent;

  protected readonly trendRangeLimit = computed(() => { const val = this.trendRange(); return val === 'max' ? 240 : Number(val); });
  protected readonly showBreathTable = signal(false);
  protected readonly showHeartTable = signal(false);
  protected readonly showHrTable = signal(false);
  protected readonly showRrTable = signal(false);
  protected readonly compareSelection = signal<string[]>([]);
  protected readonly selectedCompareSnaps = computed(() => {
    const selected = new Set(this.compareSelection());
    return this.sortedSnaps().filter(snap => selected.has(snap.id));
  });
  protected readonly kpiOrder = signal<string[]>(['hr', 'rr', 'fps', 'dist']);
  protected readonly liveStatusAnnouncement = signal('');
  private announcedLiveStatusKey = '';
  private pendingLiveStatusKey = '';
  private liveStatusTimer: ReturnType<typeof setTimeout> | null = null;
  private draggedKpi: string | null = null;
  private dragStartX = 0;
  protected readonly baMetric = signal<BlandAltmanMetric>('hr');
  private readonly baHrPairs = signal<BlandAltmanPair[]>([]);
  private readonly baRrPairs = signal<BlandAltmanPair[]>([]);
  private snapshotCounter = 0;
  private annotationCounter = 0;
  private lastIngestedPayloadRef: unknown = null;
  private lastSampleSignature = '';
  protected readonly baStats = computed(() => {
    const pairs = this.baMetric() === 'hr' ? this.baHrPairs() : this.baRrPairs();
    if (pairs.length < 2) return null;
    const diffs = pairs.map(pair => pair.diff);
    const meanDiff = diffs.reduce((sum, value) => sum + value, 0) / diffs.length;
    const variance = diffs.map(value => (value - meanDiff) ** 2).reduce((sum, value) => sum + value, 0) / diffs.length;
    const sdDiff = Math.sqrt(variance) || 0;
    const thresh = this.baMetric() === 'hr' ? 2.0 : 1.0;
    return {
      meanDiff,
      lo: meanDiff - 1.96 * sdDiff,
      hi: meanDiff + 1.96 * sdDiff,
      exceeds: Math.abs(meanDiff) > thresh,
      unit: this.baMetric() === 'hr' ? 'bpm' : 'br/min',
      thresh
    };
  });
  protected readonly ghostSessionActive = signal(false);
  protected readonly ghostSessionLabel = signal<string | null>(null);
  protected readonly canStopSession = computed(() => {
    const status = this.state.ctlStatus();
    if (status && !status.active_session && !status.session) return false;
    // The trainer status is authoritative during the first live-page render;
    // the local session signal can still be one change-detection turn behind.
    return this.state.sessionActive() || Boolean(status?.active_session || status?.session);
  });
  protected readonly ghostHrData = signal<number[]>([]);
  protected readonly ghostRrData = signal<number[]>([]);

  private viewReady = false;
  
  // Local active tab selector
  readonly activeTabIndex = signal(0);
  sessionNotesInput = '';
  customTagInput = '';
  protected readonly trendRange = signal<TrendRange>(120);
  protected readonly overviewTabContext: LiveOverviewTabViewModel = {
    state: this.state,
    kpiOrder: this.kpiOrder,
    liveStatusAnnouncement: this.liveStatusAnnouncement,
    baMetric: this.baMetric,
    baStats: this.baStats,
    sessionNotes: () => this.sessionNotesInput,
    customTag: () => this.customTagInput,
    setCustomTag: value => { this.customTagInput = value; },
    openKpiZoomDialog: metric => this.openKpiZoomDialog(metric),
    onKpiKeydown: (event, kpi) => this.onKpiKeydown(event, kpi),
    onKpiDragStart: (event, kpi) => this.onKpiDragStart(event, kpi),
    onKpiDragMove: event => this.onKpiDragMove(event),
    onKpiDragEnd: event => this.onKpiDragEnd(event),
    kpiControlLabel: (label, key, unit) => this.kpiControlLabel(label, key, unit),
    kpiReorderDescription: kpi => this.kpiReorderDescription(kpi),
    kpiButtonTitle: kpi => this.kpiButtonTitle(kpi),
    hrConfidencePct: computed(() => this.hrConfidencePct()),
    hrConfidenceSource: computed(() => this.hrConfidenceSource()),
    rrConfidencePct: computed(() => this.rrConfidencePct()),
    rrConfidenceSource: computed(() => this.rrConfidenceSource()),
    hrHolding: computed(() => this.hrHolding()),
    rrHolding: computed(() => this.rrHolding()),
    hrValueDisplay: () => this.hrValueDisplay(),
    rrValueDisplay: () => this.rrValueDisplay(),
    chartLabel: (label, key, unit) => this.chartLabel(label, key, unit),
    frameRateControlLabel: () => this.frameRateControlLabel(),
    frameRateLabel: () => this.frameRateLabel(),
    computedFps: computed(() => this.computedFps()),
    targetRangeControlLabel: () => this.targetRangeControlLabel(),
    targetRangeDisplay: () => this.targetRangeDisplay(),
    targetZoneLabel: () => this.targetZoneLabel(),
    targetZoneTone: () => this.targetZoneTone(),
    signalQualityDisplay: () => this.signalQualityDisplay(),
    signalQualitySub: () => this.signalQualitySub(),
    signalQualityTone: () => this.signalQualityTone(),
    motionActive: computed(() => this.motionActive()),
    motionSummary: () => this.motionSummary(),
    motionSub: () => this.motionSub(),
    exportSessionNotes: () => this.exportSessionNotes(),
    saveSessionNotes: value => this.saveSessionNotes(value),
    addQuickTag: tag => this.addQuickTag(tag),
    recordObservation: () => this.recordObservation(),
    addCustomTag: () => this.addCustomTag(),
    captureSnapshot: () => this.captureSnapshot(),
    metricState: key => this.metricState(key),
    metricLabel: key => this.metricLabel(key),
    metricText: (key, decimals, suffix) => this.metricText(key, decimals, suffix),
    hasBleRef: () => this.hasBleRef(),
    baChartAriaLabel: () => this.baChartAriaLabel(),
    requestCanvasDraw: () => this.requestCanvasDraw(),
    formatFault: fault => this.formatFault(fault)
  };
  protected readonly snapsTabContext: LiveSnapsTabViewModel = {
    state: this.state,
    selectedCompareSnaps: this.selectedCompareSnaps,
    compareSelection: this.compareSelection,
    sortedSnaps: () => this.sortedSnaps(),
    captureSnapshot: () => this.captureSnapshot(),
    clearAllSnaps: () => this.clearAllSnaps(),
    snapDelta: key => this.snapDelta(key),
    clearCompareSelection: () => this.clearCompareSelection(),
    moveSnap: (snapId, direction) => this.moveSnap(snapId, direction),
    toggleCompareSnap: snapId => this.toggleCompareSnap(snapId),
    deleteSnap: snapId => this.deleteSnap(snapId),
    updateSnapNote: (snapId, value) => this.updateSnapNote(snapId, value)
  };
  protected readonly auditTabContext: LiveAuditTabViewModel = {
    state: this.state,
    analysisMetric: key => this.analysisMetric(key),
    analysisNested: (recordKey, key, decimals) => this.analysisNested(recordKey, key, decimals),
    metricText: (key, decimals, suffix) => this.metricText(key, decimals, suffix),
    histogramSummary: key => this.histogramSummary(key),
    exportAuditLog: format => this.exportAuditLog(format),
    eventTime: event => this.eventTime(event),
    formatEvent: event => this.formatEvent(event)
  };
  protected readonly breathSeries = computed(() => this.seriesNumbers('breath_phase', 'breath'));
  protected readonly heartSeries = computed(() => this.seriesNumbers('heart_phase', 'heart'));
  protected readonly hrSeries = computed(() => this.seriesNumbers('reported_hr', 'hr'));
  protected readonly rrSeries = computed(() => this.seriesNumbers('reported_rr', 'rr'));
  protected readonly hrTrimmedTrend = computed(() => this.trimTrend(this.hrSeries()));
  protected readonly rrTrimmedTrend = computed(() => this.trimTrend(this.rrSeries()));
  protected readonly breathAnnotations = computed(() => this.getAnnotationsFor('breath'));
  protected readonly heartAnnotations = computed(() => this.getAnnotationsFor('heart'));
  protected readonly hrAnnotations = computed(() => this.getAnnotationsFor('hr'));
  protected readonly rrAnnotations = computed(() => this.getAnnotationsFor('rr'));
  protected readonly breathRibbonSegments = computed(() => this.ribbonSegments('breath'));
  protected readonly heartRibbonSegments = computed(() => this.ribbonSegments('heart'));
  protected readonly breathRibbonLabel = computed(() => this.ribbonLabel('breath'));
  protected readonly heartRibbonLabel = computed(() => this.ribbonLabel('heart'));

  protected readonly wavesTabContext: LiveWavesTabViewModel = {
    state: this.state,
    showBreathTable: this.showBreathTable,
    showHeartTable: this.showHeartTable,
    breathSeries: this.breathSeries,
    heartSeries: this.heartSeries,
    breathChartLabel: computed(() => this.chartLabel('Breathing waveform', 'reported_rr', 'breaths per minute')),
    heartChartLabel: computed(() => this.chartLabel('Heartbeat waveform', 'reported_hr', 'beats per minute')),
    breathAnnotations: this.breathAnnotations,
    heartAnnotations: this.heartAnnotations,
    deleteAnnotation: (chartKey, annotation) => this.deleteAnnotation(chartKey, annotation),
    handleChartClick: (event, chartKey) => this.handleChartClick(event, chartKey),
    downloadChart: (canvas, label) => this.downloadChart(canvas, label),
    breathQualityPercent: computed(() => this.qualityPercent('pqi_breath')),
    heartQualityPercent: computed(() => this.qualityPercent('pqi_heart')),
    breathQualityLabel: computed(() => this.qualityLabel('pqi_breath')),
    heartQualityLabel: computed(() => this.qualityLabel('pqi_heart')),
    breathRibbonSegments: this.breathRibbonSegments,
    heartRibbonSegments: this.heartRibbonSegments,
    breathRibbonLabel: this.breathRibbonLabel,
    heartRibbonLabel: this.heartRibbonLabel,
    resetTrendRange: () => this.resetTrendRange()
  };
  private readonly trendTabContext = {
    state: this.state,
    trendRange: this.trendRange,
    trendRangeLimit: this.trendRangeLimit,
    trendRangeLabel: computed(() => this.trendRangeLabel()),
    ghostSessionActive: this.ghostSessionActive,
    ghostSessionLabel: this.ghostSessionLabel,
    ghostHrData: this.ghostHrData,
    ghostRrData: this.ghostRrData,
    deleteAnnotation: (chartKey: string, annotation: ChartAnnotation) => this.deleteAnnotation(chartKey, annotation),
    handleChartClick: (event: MouseEvent, chartKey: string) => this.handleChartClick(event, chartKey),
    downloadChart: (canvas: HTMLCanvasElement, label: string) => this.downloadChart(canvas, label),
    setTrendRange: (range: TrendRange) => this.setTrendRange(range),
    resetTrendRange: () => this.resetTrendRange(),
    toggleGhostSession: () => this.toggleGhostSession(),
    metricState: (key: string) => this.metricState(key),
    metricText: (key: string, decimals?: number, suffix?: string) => this.metricText(key, decimals, suffix),
    metricLabel: (key: string) => this.metricLabel(key)
  };
  protected readonly hrTabContext: LiveHrTabViewModel = {
    ...this.trendTabContext,
    showTable: this.showHrTable,
    trimmedData: this.hrTrimmedTrend,
    chartAnnotations: this.hrAnnotations,
    chartAriaLabel: computed(() => this.trendChartLabel('Heart rate trend', 'reported_hr', 'beats per minute', 'hr')),
    ghostSamplesCount: computed(() => this.ghostPointCount('hr')),
    ghostLegend: computed(() => this.ghostLegendText('hr')),
    biasBuckets: computed(() => this.hrBiasBuckets())
  };
  protected readonly rrTabContext: LiveRrTabViewModel = {
    ...this.trendTabContext,
    showTable: this.showRrTable,
    trimmedData: this.rrTrimmedTrend,
    chartAnnotations: this.rrAnnotations,
    chartAriaLabel: computed(() => this.trendChartLabel('Respiration trend', 'reported_rr', 'breaths per minute', 'rr')),
    ghostSamplesCount: computed(() => this.ghostPointCount('rr')),
    ghostLegend: computed(() => this.ghostLegendText('rr')),
    warnings: computed(() => this.rrWarnings())
  };

  constructor() {
    effect(() => {
      const t = this.state.activeTab();
      const tabs = ['tab-overview', 'tab-waves', 'tab-hr', 'tab-rr', 'tab-snaps', 'tab-audit'];
      const idx = tabs.indexOf(t);
      if (idx !== -1) {
        this.activeTabIndex.set(idx);
      }
    });

    // Separate telemetry ingestion from UI redraws and tab switches so identical
    // payloads never push duplicate SQI or Bland-Altman samples.
    effect(() => {
      const payload = this.state.lastPayload();
      if (!payload || this.state.paused()) return;
      if (payload === this.lastIngestedPayloadRef) return;

      const radar = payload.radar || {};
      const ble = payload.ble || {};
      const meta = payload.meta as Record<string, unknown> | undefined;
      const series = payload.series as Record<string, unknown> | undefined;
      const tsSeries = Array.isArray(series?.['ts']) ? series['ts'] : Array.isArray(series?.['t']) ? series['t'] : null;
      const latestSeriesTs = tsSeries && tsSeries.length > 0 ? tsSeries[tsSeries.length - 1] : '';
      const payloadRecord = payload as unknown as Record<string, unknown>;
      const sampleSig = [
        payloadRecord['revision'] ?? '',
        payloadRecord['ts'] ?? '',
        meta?.['seq'] ?? '',
        meta?.['elapsed_s'] ?? '',
        latestSeriesTs,
        radar.fw_uptime_s ?? '',
        radar.rows ?? ''
      ].join('|');
      const hasSampleStamp = sampleSig !== '||||||';
      if (hasSampleStamp && sampleSig === this.lastSampleSignature) return;

      this.lastIngestedPayloadRef = payload;
      this.lastSampleSignature = sampleSig;

      const radarHr = Number(radar.reported_hr);
      const radarRr = Number(radar.reported_rr);
      // Cache the last accepted publish so the "holding" state can keep
      // showing it (the firmware emits 0 while a publish is held).
      if (radarHr > 0) this.lastGoodHr.set(Math.round(radarHr));
      if (radarRr > 0) this.lastGoodRr.set(Math.round(radarRr));

      const pqiHeartNow = Number(radar.pqi_heart);
      const pqiBreathNow = Number(radar.pqi_breath);
      if (Number.isFinite(pqiHeartNow)) {
        this.pqiHeartHist.update(history => [...history.slice(-59), pqiHeartNow]);
      }
      if (Number.isFinite(pqiBreathNow)) {
        this.pqiBreathHist.update(history => [...history.slice(-59), pqiBreathNow]);
      }

      const bleHr = Number(ble.hr);
      const bleRr = Number(ble.rr);
      const pqiHr = Number((radar['candidate_conf'] !== undefined && radar['candidate_conf'] !== null && radar['candidate_conf'] !== '') ? radar['candidate_conf'] : (this.telemetryValue('candidate_hr_conf') ?? 0.5));
      const pqiRr = Number(this.telemetryValue('candidate_rr_conf') ?? 0.5);
      if (Number.isFinite(radarHr) && Number.isFinite(bleHr) && bleHr > 0) {
        this.baHrPairs.update(pairs => [...pairs.slice(-199), { mean: (radarHr + bleHr) / 2, diff: radarHr - bleHr, pqi: pqiHr }]);
      }
      if (Number.isFinite(radarRr) && Number.isFinite(bleRr) && bleRr > 0) {
        this.baRrPairs.update(pairs => [...pairs.slice(-199), { mean: (radarRr + bleRr) / 2, diff: radarRr - bleRr, pqi: pqiRr }]);
      }
    });

    effect(() => {
      this.activeTabIndex();
      this.state.lastPayload();
      this.state.spark();
      this.state.kpiThresholds();
      this.state.theme();
      this.state.palette();
      this.state.zenMode();
      this.baMetric();
      this.baHrPairs();
      this.baRrPairs();
      this.requestCanvasDraw();
    });

    effect(() => {
      this.scheduleLiveStatusAnnouncement(this.currentLiveStatus());
    });

    effect(() => {
      const sid = this.state.currentSessionId();
      const globalNotes = untracked(() => this.state.sessionNotes());
      const sessionChanged = this.lastSeenSessionId !== undefined && sid !== this.lastSeenSessionId;

      if (sessionChanged || sid === null) {
        this.baHrPairs.set([]);
        this.baRrPairs.set([]);
        this.lastGoodHr.set(null);
        this.lastGoodRr.set(null);
        this.pqiHeartHist.set([]);
        this.pqiBreathHist.set([]);
        this.lastIngestedPayloadRef = null;
        this.lastSampleSignature = '';
        this.customTagInput = '';
        this.ghostSessionActive.set(false);
        this.ghostSessionLabel.set(null);
        this.ghostHrData.set([]);
        this.ghostRrData.set([]);
        this.compareSelection.set([]);
      }

      const nextNote = sid ? (globalNotes[sid] || '') : '';
      if (this.sessionNotesInput !== nextNote) {
        this.sessionNotesInput = nextNote;
      }

      if (sessionChanged || sid) {
        void this.annotationService.loadAnnotations(sid || '');
      }
      this.lastSeenSessionId = sid;
    });
  }

  ngOnInit() {
    this.sessionNotesInput = this.state.sessionNotes()[this.state.currentSessionId() || ''] || '';
    this.initializeKpiOrder();
  }

  ngAfterViewInit() {
    this.viewReady = true;
    this.requestCanvasDraw();
  }

  ngOnDestroy() {
    this.renderScheduler.cancel(this);
    if (this.liveStatusTimer !== null) clearTimeout(this.liveStatusTimer);
  }

  onTabChange(event: MatTabChangeEvent) {
    const tabs = ['tab-overview', 'tab-waves', 'tab-hr', 'tab-rr', 'tab-snaps', 'tab-audit'];
    this.activeTabIndex.set(event.index);
    this.state.activeTab.set(tabs[event.index]);
    this.state.triggerHaptic('tap');
    this.requestCanvasDraw();
  }

  protected setLiveMode(mode: string): void {
    const simple = mode === 'simple';
    this.state.zenMode.set(simple);
    if (simple) {
      this.openLiveTab('tab-overview');
    }
    this.state.triggerHaptic('tap');
    this.requestCanvasDraw();
  }

  protected targetRangeDisplay(): string {
    return this.metricText('distance_cm', 0, ' cm');
  }

  protected targetZoneLabel(): string {
    return describePlacementZone(this.metricNumber('distance_cm')).label;
  }

  protected targetZoneTone(): 'ok' | 'warn' | 'muted' {
    return describePlacementZone(this.metricNumber('distance_cm')).tone;
  }

  protected signalQualityPct(): number | null {
    const confidence = this.hrConfidencePct();
    if (confidence !== null) return confidence;
    const values = ['candidate_conf', 'candidate_hr_conf', 'candidate_rr_conf', 'pqi_heart', 'pqi_breath']
      .map(key => this.metricNumber(key))
      .filter((value): value is number => value !== null)
      .map(value => value > 1 ? value : value * 100);
    if (!values.length) return null;
    return Math.round(values.reduce((sum, value) => sum + value, 0) / values.length);
  }

  protected signalQualityDisplay(): string {
    const pct = this.signalQualityPct();
    return pct === null ? '--' : `${pct}% locked`;
  }

  protected signalQualitySub(): string {
    const pct = this.signalQualityPct();
    if (pct === null) return 'Waiting for PQI';
    if (pct >= 80) return 'PQI gate open';
    if (pct >= 50) return 'Settling';
    return 'Weak signal';
  }

  protected signalQualityTone(): 'ok' | 'warn' | 'muted' {
    const pct = this.signalQualityPct();
    if (pct === null) return 'muted';
    return pct >= 80 ? 'ok' : 'warn';
  }

  protected motionSummary(): string {
    return this.motionActive() ? 'Active' : 'Still';
  }

  protected motionSub(): string {
    return this.motionActive() ? 'Readings hold briefly' : 'Subject steady';
  }

  initializeKpiOrder() {
    try {
      const saved = localStorage.getItem('rvt-kpi-order');
      if (saved) {
        const arr = JSON.parse(saved);
        if (Array.isArray(arr) && arr.length === 4) {
          this.kpiOrder.set(arr);
        }
      }
    } catch (_) {}
  }

  onKpiDragStart(event: PointerEvent, kpi: string) {
    this.draggedKpi = kpi;
    this.dragStartX = event.clientX;
    const target = event.currentTarget as HTMLElement;
    if (target) {
      target.setPointerCapture(event.pointerId);
    }
  }

  onKpiDragMove(event: PointerEvent) {
    if (!this.draggedKpi) return;
    const deltaX = event.clientX - this.dragStartX;
    if (Math.abs(deltaX) > 80) { // threshold to swap
      if (this.moveKpi(this.draggedKpi, deltaX > 0 ? 1 : -1)) {
        this.dragStartX = event.clientX;
      }
    }
  }

  onKpiDragEnd(event: PointerEvent) {
    this.draggedKpi = null;
    const target = event.currentTarget as HTMLElement;
    if (target) {
      try {
        target.releasePointerCapture(event.pointerId);
      } catch (_) {}
    }
  }

  onKpiKeydown(event: KeyboardEvent, kpi: string): void {
    if (!event.altKey || (event.key !== 'ArrowLeft' && event.key !== 'ArrowRight')) return;
    event.preventDefault();
    if (this.moveKpi(kpi, event.key === 'ArrowRight' ? 1 : -1)) {
      this.snackBar.open(`${this.kpiName(kpi)} card moved ${event.key === 'ArrowRight' ? 'right' : 'left'}.`, 'Dismiss', {
        duration: 2200
      });
    }
  }

  private moveKpi(kpi: string, direction: -1 | 1): boolean {
    const order = [...this.kpiOrder()];
    const index = order.indexOf(kpi);
    const targetIndex = index + direction;
    if (index === -1 || targetIndex < 0 || targetIndex >= order.length) return false;

    [order[index], order[targetIndex]] = [order[targetIndex], order[index]];
    this.kpiOrder.set(order);
    try {
      localStorage.setItem('rvt-kpi-order', JSON.stringify(order));
    } catch (_) {}
    this.state.triggerHaptic('tap');
    return true;
  }

  private kpiName(kpi: string): string {
    const names: Record<string, string> = {
      hr: 'Heart rate',
      rr: 'Respiration',
      fps: 'Frame rate',
      dist: 'Target range'
    };
    return names[kpi] || 'KPI';
  }

  hasBleRef(): boolean {
    const p = this.state.lastPayload();
    if (!p) return false;
    const ble = p.ble || {};
    const series = p.series || {};
    return (
      (ble.hr !== undefined && ble.hr !== null && Number.isFinite(Number(ble.hr))) ||
      (ble.rr !== undefined && ble.rr !== null && Number.isFinite(Number(ble.rr))) ||
      (Array.isArray(series.ble_hr) && series.ble_hr.some(v => v !== null && Number.isFinite(Number(v)))) ||
      (Array.isArray(series.ble_rr) && series.ble_rr.some(v => v !== null && Number.isFinite(Number(v))))
    );
  }

  async toggleGhostSession(): Promise<void> {
    if (this.ghostSessionActive()) {
      this.ghostSessionActive.set(false);
      this.ghostSessionLabel.set(null);
      this.ghostHrData.set([]);
      this.ghostRrData.set([]);
      this.snackBar.open('Ghost session overlay disabled.', 'Dismiss', { duration: 2000 });
      this.requestCanvasDraw();
      return;
    }

    const sessions = this.state.sessionItems();
    if (!sessions || sessions.length === 0) {
      this.snackBar.open('No historical sessions available for ghost overlay.', 'Dismiss', { duration: 3000 });
      return;
    }

    const choice = await firstValueFrom(this.dialog.open(LivePromptDialogComponent, {
      data: {
        title: 'Ghost Session Overlay',
        label: 'Session ID or prefix (optional)',
        placeholder: 'Leave blank for most recent session',
        confirmLabel: 'Load Overlay',
        allowEmpty: true
      },
      panelClass: 'm3-dialog-panel',
      restoreFocus: true
    }).afterClosed());
    if (choice === null || choice === undefined) return;

    let selectedSession = sessions[0];
    if (choice.trim()) {
      const found = sessions.find(s => String(s.session_id || s['id'] || '').includes(choice.trim()));
      if (found) {
        selectedSession = found;
      } else {
        this.snackBar.open('Session not found. Using most recent session.', 'Dismiss', { duration: 3000 });
      }
    }

    const sid = String(selectedSession.session_id || selectedSession['id'] || '');
    if (!sid) return;

    this.api.request<{ ok?: boolean; rows?: Array<Record<string, unknown>> }>(`/api/sessions/${encodeURIComponent(sid)}/data?points=120`)
      .then(resp => {
        if (resp && Array.isArray(resp.rows)) {
          const hrValues: number[] = [];
          const rrValues: number[] = [];
          resp.rows.forEach(r => {
            if (r['reported_hr'] !== undefined && r['reported_hr'] !== null) hrValues.push(Number(r['reported_hr']));
            if (r['reported_rr'] !== undefined && r['reported_rr'] !== null) rrValues.push(Number(r['reported_rr']));
          });
          this.ghostHrData.set(hrValues);
          this.ghostRrData.set(rrValues);
          this.ghostSessionLabel.set(sid.substring(0, 12));
          this.ghostSessionActive.set(true);
          this.snackBar.open(`Ghost overlay active for session: ${sid.substring(0, 12)}`, 'Dismiss', { duration: 2000 });
          this.requestCanvasDraw();
        } else {
          this.snackBar.open('No data points found in selected session.', 'Dismiss', { duration: 3000 });
        }
      })
      .catch(err => {
        console.error('Failed to load ghost session data', err);
        this.snackBar.open('Failed to load ghost session data from API.', 'Dismiss', { duration: 3000 });
      });
  }

  getAnnotationsFor(chartKey: string): ChartAnnotation[] {
    return this.annotationService.currentAnnotations().filter(a => a.chart_key === chartKey);
  }

  async deleteAnnotation(chartKey: string, ann: ChartAnnotation): Promise<void> {
    try {
      await this.annotationService.saveAnnotation(chartKey, ann, 'delete');
      this.state.triggerHaptic('tap');
      this.requestCanvasDraw();
    } catch (e) {
      this.snackBar.open('Failed to delete annotation.', 'Dismiss', { duration: 3000 });
    }
  }

  async handleChartClick(event: MouseEvent, chartKey: string): Promise<void> {
    if (!this.annotationService.canAnnotate()) {
      this.snackBar.open('Start an active recording session before adding chart annotations.', 'Dismiss', { duration: 3000 });
      return;
    }

    const element = event.currentTarget as HTMLElement;
    if (!element) return;
    const rect = element.getBoundingClientRect();
    const clickX = event.clientX - rect.left;
    const w = rect.width;

    const pad = (chartKey === 'breath' || chartKey === 'heart') ? 8 : 16;
    const innerW = w - pad * 2;
    if (innerW <= 0) return;

    let xPct = Math.max(0, Math.min(1, (clickX - pad) / innerW));

    if (chartKey === 'hr' && this.hrTab) {
      xPct = this.hrTab.mapZoomedXPctToFull(xPct);
    } else if (chartKey === 'rr' && this.rrTab) {
      xPct = this.rrTab.mapZoomedXPctToFull(xPct);
    }

    const label = await firstValueFrom(this.dialog.open(LivePromptDialogComponent, {
      data: {
        title: 'Add Chart Annotation',
        label: 'Annotation label',
        placeholder: 'Movement, Deep breath',
        confirmLabel: 'Save Annotation',
        allowEmpty: false
      },
      panelClass: 'm3-dialog-panel',
      restoreFocus: true
    }).afterClosed());
    if (!label || !label.trim()) return;

    const id = typeof globalThis.crypto?.randomUUID === 'function'
      ? globalThis.crypto.randomUUID()
      : `ann_${Date.now()}_${++this.annotationCounter}`;
    const newAnn = {
      id,
      label: label.trim(),
      xPct
    };

    this.annotationService.saveAnnotation(chartKey, newAnn, 'upsert')
      .then(() => {
        this.state.triggerHaptic('tap');
        this.requestCanvasDraw();
      })
      .catch(() => {
        this.snackBar.open('Failed to save annotation.', 'Dismiss', { duration: 3000 });
      });
  }

  @HostListener('document:keydown', ['$event'])
  onKeyboardShortcut(event: KeyboardEvent): void {
    if (event.defaultPrevented || this.state.currentView() !== 'live' || event.repeat) return;
    const target = event.target instanceof Element ? event.target : null;
    if (target?.closest('input, textarea, select, [contenteditable], [role="textbox"]')) return;

    const key = event.key.toLowerCase();
    if (event.altKey && !event.ctrlKey && !event.metaKey && !event.shiftKey) {
      const ranges: Record<string, TrendRange> = { '7': 30, '8': 60, '9': 120, '0': 'max' };
      const range = ranges[key];
      if (range !== undefined) {
        event.preventDefault();
        this.setTrendRange(range);
      }
      return;
    }
    if (event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;

    const tags: Record<string, string> = {
      m: 'Motion',
      c: 'Cough',
      s: 'Speaking',
      b: 'Baseline'
    };
    if (tags[key]) {
      event.preventDefault();
      this.addQuickTag(tags[key]);
      return;
    }
    if (key === 'p') {
      event.preventDefault();
      this.captureSnapshot();
      return;
    }
    if (key === 'i') {
      event.preventDefault();
      this.annotateLatestSnapshot();
      return;
    }
    if (key === 'o' || key === 'v') {
      event.preventDefault();
      this.openLiveTab(key === 'o' ? 'tab-overview' : 'tab-waves');
      return;
    }
    if (key === 'z') {
      event.preventDefault();
      this.resetTrendRange();
    }
  }

  togglePause() {
    this.state.paused.set(!this.state.paused());
    this.state.triggerHaptic('tap');
  }

  async stopSession() {
    this.state.triggerHaptic('confirm');
    const confirmed = await firstValueFrom(this.dialog.open(ConfirmDialogComponent, {
      data: {
        title: 'Stop monitoring session?',
        message: 'Stop telemetry capture and compile the recorded report.',
        confirmLabel: 'Stop session'
      },
      panelClass: 'm3-dialog-panel',
      restoreFocus: true
    }).afterClosed());
    if (confirmed) {
      try {
        this.state.ctlStopPending.set(true);
        const r = await this.api.stopSession();
        const stoppedOk = Boolean((r as { ok?: boolean; session_id?: string } | null)?.ok ?? r?.session_id);
        if (stoppedOk) {
          this.state.currentSessionId.set(null);
          this.state.sessionActive.set(false);
          this.audio.speakAlert('Session completed successfully.', 'ok', true);
          this.router.navigate(['/report']);
        }
      } catch (error: unknown) {
        const message = error instanceof Error ? error.message : String(error);
        this.snackBar.open(`Stop session failed: ${message}`, 'Dismiss', { duration: 7000 });
      } finally {
        this.state.ctlStopPending.set(false);
      }
    }
  }

  openKpiZoomDialog(metricKey: 'hr' | 'rr' | 'fps' | 'dist'): void {
    this.state.triggerHaptic('tap');
    let title = '';
    let unit = '';
    let color = '';

    switch (metricKey) {
      case 'hr':
        title = 'Heart Rate';
        unit = 'bpm';
        color = 'var(--rv-hr, #b62e63)';
        break;
      case 'rr':
        title = 'Respiration';
        unit = 'br/min';
        color = 'var(--rv-rr, #0e7c72)';
        break;
      case 'fps':
        title = 'Frame Rate';
        unit = 'Hz';
        color = 'var(--md-sys-color-on-surface-variant, #4d5e74)';
        break;
      case 'dist':
        title = 'Target Range';
        unit = 'cm';
        color = 'var(--md-sys-color-primary, #36618e)';
        break;
    }

    this.dialog.open(KpiZoomDialogComponent, {
      data: { metric: metricKey, title, unit, color },
      panelClass: 'm3-dialog-panel',
      restoreFocus: true
    });
  }

  captureSnapshot() {
    const payload = this.state.lastPayload();
    if (!payload) return;

    this.state.triggerHaptic('success');
    const now = Date.now();
    const snapId = `snap_${now}_${++this.snapshotCounter}`;
    const snap: SnapshotRecord = {
      id: snapId,
      ts: now,
      reported_hr: payload.radar?.reported_hr || 0,
      reported_rr: payload.radar?.reported_rr || 0,
      distance_cm: payload.radar?.distance_cm || 0,
      ble_hr: payload.ble?.hr || 0,
      ble_rr: payload.ble?.rr || 0,
      sortOrder: this.state.snaps().length
    };

    this.state.snaps.update(s => [...s, snap]);
    this.state.snapNotes.update(n => ({ ...n, [snapId]: '' }));
    this.undoService.push({
      label: 'Capture snapshot',
      undo: () => {
        this.state.snaps.update(snaps => snaps.filter(item => item.id !== snapId));
        this.state.snapNotes.update(notes => {
          const next = { ...notes };
          delete next[snapId];
          return next;
        });
      },
      redo: () => {
        this.state.snaps.update(snaps => [...snaps, snap]);
        this.state.snapNotes.update(notes => ({ ...notes, [snapId]: notes[snapId] || '' }));
      }
    });
  }

  deleteSnap(snapId: string) {
    this.state.triggerHaptic('tap');
    const before = this.state.snaps();
    const notesBefore = this.state.snapNotes();
    this.state.snaps.update(s => s.filter(x => x.id !== snapId));
    this.state.snapNotes.update(n => {
      const next = { ...n };
      delete next[snapId];
      return next;
    });
    this.compareSelection.update(ids => ids.filter(id => id !== snapId));
    this.undoService.push({
      label: 'Delete snapshot',
      undo: () => {
        this.state.snaps.set(before);
        this.state.snapNotes.set(notesBefore);
      },
      redo: () => {
        this.state.snaps.update(snaps => snaps.filter(x => x.id !== snapId));
        this.state.snapNotes.update(notes => {
          const next = { ...notes };
          delete next[snapId];
          return next;
        });
        this.compareSelection.update(ids => ids.filter(id => id !== snapId));
      }
    });
  }

  async clearAllSnaps() {
    this.state.triggerHaptic('warning');
    const confirmed = await firstValueFrom(this.dialog.open(ConfirmDialogComponent, {
      data: {
        title: 'Delete All Snapshots',
        message: 'Delete all captured snapshot frames? You can undo this action from the Undo command.'
      },
      panelClass: 'm3-dialog-panel',
      restoreFocus: true
    }).afterClosed());
    if (confirmed) {
      const before = this.state.snaps();
      const notesBefore = this.state.snapNotes();
      const compareBefore = this.compareSelection();
      this.state.snaps.set([]);
      this.state.snapNotes.set({});
      this.compareSelection.set([]);
      this.undoService.push({
        label: 'Clear snapshots',
        undo: () => {
          this.state.snaps.set(before);
          this.state.snapNotes.set(notesBefore);
          this.compareSelection.set(compareBefore);
        },
        redo: () => {
          this.state.snaps.set([]);
          this.state.snapNotes.set({});
          this.compareSelection.set([]);
        }
      });
    }
  }

  protected sortedSnaps(): SnapshotRecord[] {
    return [...this.state.snaps()].sort((a, b) => (a.sortOrder ?? 0) - (b.sortOrder ?? 0) || a.ts - b.ts);
  }

  protected moveSnap(snapId: string, direction: -1 | 1): void {
    const ordered = this.sortedSnaps();
    const index = ordered.findIndex(snap => snap.id === snapId);
    const nextIndex = index + direction;
    if (index < 0 || nextIndex < 0 || nextIndex >= ordered.length) return;
    const before = this.state.snaps();
    [ordered[index], ordered[nextIndex]] = [ordered[nextIndex], ordered[index]];
    const orderById = new Map(ordered.map((snap, order) => [snap.id, order]));
    this.state.snaps.update(snaps => snaps.map(snap => ({ ...snap, sortOrder: orderById.get(snap.id) ?? snap.sortOrder })));
    this.undoService.push({
      label: 'Reorder snapshot',
      undo: () => this.state.snaps.set(before)
    });
    this.state.triggerHaptic('tap');
  }

  protected toggleCompareSnap(snapId: string): void {
    this.compareSelection.update(ids => {
      if (ids.includes(snapId)) return ids.filter(id => id !== snapId);
      return [...ids.slice(-1), snapId];
    });
    this.state.triggerHaptic('tap');
  }

  protected clearCompareSelection(): void {
    this.compareSelection.set([]);
    this.state.triggerHaptic('tap');
  }

  protected snapDelta(key: 'reported_hr' | 'reported_rr' | 'distance_cm'): string {
    const snaps = this.selectedCompareSnaps();
    if (snaps.length !== 2) return '--';
    const delta = Number(snaps[1][key]) - Number(snaps[0][key]);
    return Number.isFinite(delta) ? `${delta >= 0 ? '+' : ''}${delta.toFixed(1)}` : '--';
  }

  protected baChartAriaLabel(): string {
    const metric = this.baMetric() === 'hr' ? 'Heart rate' : 'Respiration rate';
    const pairs = this.baMetric() === 'hr' ? this.baHrPairs() : this.baRrPairs();
    const stats = this.baStats();
    if (!stats) {
      return `${metric} Bland-Altman chart. Reference oximeter samples are required before agreement statistics are available.`;
    }
    const threshold = stats.exceeds ? `Bias exceeds the clinical threshold of ${stats.thresh} ${stats.unit}.` : `Bias is within the clinical threshold of ${stats.thresh} ${stats.unit}.`;
    return `${metric} Bland-Altman chart with ${pairs.length} matched samples. Mean bias ${stats.meanDiff.toFixed(2)} ${stats.unit}. Limits of agreement ${stats.lo.toFixed(2)} to ${stats.hi.toFixed(2)} ${stats.unit}. ${threshold}`;
  }

  updateSnapNote(snapId: string, val: string) {
    this.state.snapNotes.update(n => ({ ...n, [snapId]: val }));
  }

  saveSessionNotes(val: string) {
    this.sessionNotesInput = val;
    const sid = this.state.currentSessionId();
    if (sid) {
      this.state.sessionNotes.update(n => ({ ...n, [sid]: val }));
    }
  }

  addQuickTag(tag: string) {
    this.state.triggerHaptic('tap');
    const time = new Date().toLocaleTimeString('en-GB', { hour12: false });
    const entry = `[${time}] ${tag}`;
    const next = this.sessionNotesInput.trim()
      ? `${this.sessionNotesInput.trimEnd()}\n${entry}`
      : entry;
    this.saveSessionNotes(next);
  }

  addCustomTag(): void {
    const tag = this.customTagInput.trim();
    if (!tag) return;
    this.addQuickTag(tag.slice(0, 80));
    this.customTagInput = '';
  }

  exportSessionNotes(): void {
    const session = this.state.currentSessionId() || 'local-session';
    const content = [
      `Session: ${session}`,
      `Exported: ${new Date().toISOString()}`,
      '',
      this.sessionNotesInput.trim() || 'No operator notes recorded.'
    ].join('\n');
    this.downloadText(content, `session-notes-${session}.txt`, 'text/plain');
  }

  private openLiveTab(tab: string): void {
    const tabs = ['tab-overview', 'tab-waves', 'tab-hr', 'tab-rr', 'tab-snaps', 'tab-audit'];
    this.state.activeTab.set(tab);
    this.activeTabIndex.set(Math.max(0, tabs.indexOf(tab)));
    this.requestCanvasDraw();
  }

  private annotateLatestSnapshot(): void {
    if (this.state.snaps().length === 0) this.captureSnapshot();
    const latest = this.state.snaps().at(-1);
    if (!latest) return;
    this.state.activeSnapNoteId.set(latest.id);
    this.openLiveTab('tab-snaps');
    queueMicrotask(() => {
      document.querySelector<HTMLInputElement>(`.snap-card[data-snapshot-id="${latest.id}"] input`)?.focus();
    });
  }

  async recordObservation(): Promise<void> {
    const note = this.sessionNotesInput.trim();
    if (!note) return;
    try {
      await this.api.request<{ ok?: boolean }>('/api/session/annotate', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ note })
      });
      this.snackBar.open('Observation recorded in the active session.', 'Dismiss', { duration: 3500 });
    } catch (error: unknown) {
      const message = error instanceof Error ? error.message : 'annotation failed';
      this.snackBar.open(`Observation saved locally only: ${message}`, 'Dismiss', { duration: 6000 });
    }
  }

  formatFault(fault: string | Record<string, unknown>): string {
    if (typeof fault === 'string') return fault;
    return String(fault['message'] || fault['msg'] || fault['code'] || 'Reported sensor fault');
  }

  formatEvent(event: string | Record<string, unknown>): string {
    if (typeof event === 'string') return event;
    return String(event['message'] || event['msg'] || event['event'] || event['type'] || 'Telemetry event');
  }

  eventTime(event: string | Record<string, unknown>): string {
    if (typeof event === 'string') return '';
    return String(event['created_at'] || event['ts'] || '');
  }

  downloadChart(canvas: HTMLCanvasElement | ElementRef<HTMLCanvasElement>, label: string) {
    const target = canvas instanceof ElementRef ? canvas.nativeElement : canvas;
    const anchor = document.createElement('a');
    anchor.href = target.toDataURL('image/png');
    anchor.download = `${label}_${Date.now()}.png`;
    anchor.click();
    this.state.triggerHaptic('success');
  }

  setTrendRange(range: TrendRange): void {
    this.trendRange.set(range);
    this.state.triggerHaptic('tap');
    this.requestCanvasDraw();
  }

  resetTrendRange(): void {
    this.trendRange.set(120);
    this.hrTab?.resetZoom();
    this.rrTab?.resetZoom();
    this.snackBar.open('Chart window reset to 120 seconds.', 'Dismiss', { duration: 2500 });
    this.state.triggerHaptic('tap');
    this.requestCanvasDraw();
  }

  trendRangeLabel(): string {
    return this.trendRange() === 'max' ? 'Maximum history' : `${this.trendRange()} seconds`;
  }

  metricNumber(key: string): number | null {
    const value = this.telemetryValue(key);
    const numeric = Number(value);
    return Number.isFinite(numeric) ? numeric : null;
  }

  metricText(key: string, decimals = 1, suffix = ''): string {
    const value = this.metricNumber(key);
    return value === null ? '--' : `${value.toFixed(decimals)}${suffix}`;
  }

  readingLabel(label: string, key: string, unit: string): string {
    const value = this.metricNumber(key);
    return value === null ? `${label}: not available.` : `${label}: ${Math.round(value)} ${unit}.`;
  }

  frameRateLabel(): string {
    const fps = this.computedFps();
    return fps === '--' ? 'Frame rate: not available.' : `Frame rate: ${fps} hertz.`;
  }

  chartLabel(label: string, key: string, unit: string): string {
    return `${label} chart. ${this.readingLabel('Latest reading', key, unit)}`;
  }

  trendChartLabel(label: string, key: string, unit: string, type: 'hr' | 'rr'): string {
    const base = this.chartLabel(label, key, unit);
    const ghostCount = this.ghostPointCount(type);
    if (ghostCount < 2) return base;
    return `${base} Dashed ghost overlay shows ${ghostCount} historical samples from ${this.ghostSessionLabel() || 'the selected session'}.`;
  }

  protected ghostPointCount(type: 'hr' | 'rr'): number {
    return type === 'hr' ? this.ghostHrData().length : this.ghostRrData().length;
  }

  protected ghostLegendText(type: 'hr' | 'rr'): string {
    const count = this.ghostPointCount(type);
    const id = this.ghostSessionLabel();
    return id ? `Ghost ${id} (${count} samples)` : `Ghost session (${count} samples)`;
  }

  private currentLiveStatus(): LiveStatusDescription {
    const thresholds = this.state.kpiThresholds();
    return describeLiveStatus({
      stale: this.state.telemetryStale(),
      heartRate: this.metricNumber('reported_hr'),
      respirationRate: this.metricNumber('reported_rr'),
      heartRateLow: thresholds.hrLow,
      heartRateHigh: thresholds.hrHigh,
      respirationRateLow: thresholds.rrLow,
      respirationRateHigh: thresholds.rrHigh
    });
  }

  private scheduleLiveStatusAnnouncement(status: LiveStatusDescription): void {
    if (status.key === this.announcedLiveStatusKey) {
      if (this.liveStatusTimer !== null) clearTimeout(this.liveStatusTimer);
      this.liveStatusTimer = null;
      this.pendingLiveStatusKey = '';
      return;
    }
    if (status.key === this.pendingLiveStatusKey) return;

    if (this.liveStatusTimer !== null) clearTimeout(this.liveStatusTimer);
    this.pendingLiveStatusKey = status.key;
    this.liveStatusTimer = setTimeout(() => {
      const current = this.currentLiveStatus();
      this.liveStatusTimer = null;
      if (current.key !== this.pendingLiveStatusKey) {
        this.pendingLiveStatusKey = '';
        return;
      }
      this.announcedLiveStatusKey = current.key;
      this.pendingLiveStatusKey = '';
      this.liveStatusAnnouncement.set(current.message);
    }, LiveComponent.LIVE_STATUS_DEBOUNCE_MS);
  }

  protected kpiControlLabel(label: string, key: string, unit: string): string {
    const reading = this.readingLabel(label, key, unit);
    return `${reading} Activate to zoom.`;
  }

  protected frameRateControlLabel(): string {
    return `${this.frameRateLabel()} Activate to zoom.`;
  }

  protected targetRangeControlLabel(): string {
    return this.kpiControlLabel('Target range', 'distance_cm', 'centimetres');
  }

  protected kpiPositionLabel(kpi: string): string {
    const position = this.kpiOrder().indexOf(kpi) + 1;
    if (position <= 0) return '';
    return `Position ${position} of ${this.kpiOrder().length}.`;
  }

  protected kpiReorderDescription(kpi: string): string {
    const position = this.kpiPositionLabel(kpi);
    return `${position} Hold Alt and press Left or Right Arrow to reorder.`;
  }

  protected kpiButtonTitle(kpi: string): string {
    return `${this.kpiName(kpi)}: activate to zoom; drag or use Alt+Left/Right to reorder.`;
  }

  metricLabel(key: string): string {
    const value = this.telemetryValue(key);
    if (value === undefined || value === null || value === '') return '--';
    return String(value);
  }

  metricState(key: string): 'Yes' | 'No' | '--' {
    const value = this.telemetryValue(key);
    if (value === undefined || value === null || value === '') return '--';
    if (typeof value === 'string') {
      const normalized = value.toLowerCase();
      if (['true', 'yes', 'ok', 'pass', 'passed', '1'].includes(normalized)) return 'Yes';
      if (['false', 'no', 'fail', 'failed', '0'].includes(normalized)) return 'No';
    }
    return Number(value) >= 0.5 || value === true ? 'Yes' : 'No';
  }

  qualityPercent(key: string): number {
    const value = this.metricNumber(key);
    return value === null ? 0 : Math.max(0, Math.min(100, value * 100));
  }

  qualityLabel(key: string): string {
    const value = this.metricNumber(key);
    return value === null ? 'SQI waiting for signal' : `SQI ${(value * 100).toFixed(0)}%`;
  }

  protected readonly computedFps = computed(() => {
    const direct = this.metricNumber('fps_hz');
    if (direct !== null) return direct.toFixed(1);
    const timestamps = this.seriesNumbers('ts', 't');
    if (timestamps.length < 3) return '--';
    const deltas = timestamps.slice(1).map((value, index) => value - timestamps[index]).filter(value => value > 0);
    if (deltas.length === 0) return '--';
    deltas.sort((a, b) => a - b);
    const median = deltas[Math.floor(deltas.length / 2)];
    return median > 0 ? (1 / median).toFixed(1) : '--';
  });

  // ---- Signal lock-state / confidence / motion surfacing (fields already
  // published per second by the trainer inside the radar block) ----
  private static readonly PHASE_LABELS: Record<string, string> = {
    ABSENT: 'No subject detected',
    WARMUP: 'Warming up',
    SETTLING: 'Settling',
    LOCKED: 'Signal locked',
    POST_MOTION: 'Recovering after motion',
    LEAVING: 'Subject leaving'
  };
  private static readonly PHASE_ICONS: Record<string, string> = {
    ABSENT: 'person_off',
    WARMUP: 'hourglass_top',
    SETTLING: 'av_timer',
    LOCKED: 'gpp_good',
    POST_MOTION: 'directions_run',
    LEAVING: 'logout'
  };
  private static readonly VERDICT_LABELS: Record<string, string> = {
    ready: 'Readiness: Ready',
    conditional: 'Readiness: Conditional',
    deferred: 'Readiness: Deferred',
    degraded_signal: 'Readiness: Degraded signal',
    not_ready: 'Readiness: Not ready',
    firmware_rejected: 'Readiness: Firmware rejected',
    schema_warning: 'Readiness: Schema warning',
    provenance_warning: 'Readiness: Provenance warning'
  };

  // Per-session hold/SQI cache resets are handled inside the constructor session effect.
  private lastSeenSessionId: string | null | undefined = undefined;

  protected readonly lastGoodHr = signal<number | null>(null);
  protected readonly lastGoodRr = signal<number | null>(null);

  // Rolling 60 s SQI history feeding the time-segmented ribbons under the
  // waveforms (v11 parity). Thresholds match the Bland-Altman PQI coloring.
  protected readonly pqiHeartHist = signal<number[]>([]);
  protected readonly pqiBreathHist = signal<number[]>([]);

  protected ribbonSegments(kind: 'heart' | 'breath'): string[] {
    const history = kind === 'heart' ? this.pqiHeartHist() : this.pqiBreathHist();
    return history.map(value => (value >= 0.3 ? 'sqi-seg good' : value >= 0.15 ? 'sqi-seg warn' : 'sqi-seg bad'));
  }

  protected ribbonLabel(kind: 'heart' | 'breath'): string {
    const history = kind === 'heart' ? this.pqiHeartHist() : this.pqiBreathHist();
    const name = kind === 'heart' ? 'Heart' : 'Breath';
    if (!history.length) return `${name} signal quality ribbon: waiting for data.`;
    const good = history.filter(value => value >= 0.3).length;
    return `${name} signal quality ribbon: ${Math.round((good / history.length) * 100)}% of the last ${history.length} seconds at good quality.`;
  }

  protected hrValueDisplay(): string {
    const value = Number(this.state.lastPayload()?.radar?.reported_hr);
    if (value > 0) return String(Math.round(value));
    const held = this.lastGoodHr();
    return this.hrHolding() && held !== null ? String(held) : '--';
  }

  protected rrValueDisplay(): string {
    const value = Number(this.state.lastPayload()?.radar?.reported_rr);
    if (value > 0) return String(Math.round(value));
    const held = this.lastGoodRr();
    return this.rrHolding() && held !== null ? String(held) : '--';
  }

  protected readonly sessionPhaseName = computed(() =>
    String(this.state.lastPayload()?.radar?.session_phase_name ?? '').toUpperCase());
  protected readonly sessionPhaseLabel = computed(() =>
    LiveComponent.PHASE_LABELS[this.sessionPhaseName()] ?? '');
  protected readonly sessionPhaseIcon = computed(() =>
    LiveComponent.PHASE_ICONS[this.sessionPhaseName()] ?? 'sensors');
  protected readonly motionActive = computed(() => {
    const radar = this.state.lastPayload()?.radar;
    return Number(radar?.doppler_motion ?? 0) >= 1 || Number(radar?.motion ?? 0) >= 1;
  });
  protected readonly hrConfidencePct = computed<number | null>(() => {
    const value = Number(this.state.lastPayload()?.radar?.hr_confidence);
    return Number.isFinite(value) ? Math.max(0, Math.min(100, Math.round(value * 100))) : null;
  });
  protected readonly hrConfidenceSource = computed(() =>
    String(this.state.lastPayload()?.radar?.hr_confidence_source_name ?? ''));
  // v17 shows a matching confidence pill on the Respiration hero card.
  protected readonly rrConfidencePct = computed<number | null>(() => {
    const value = Number(this.state.lastPayload()?.radar?.['rr_confidence']);
    return Number.isFinite(value) ? Math.max(0, Math.min(100, Math.round(value * 100))) : null;
  });
  protected readonly rrConfidenceSource = computed(() =>
    String((this.state.lastPayload()?.radar as Record<string, unknown> | undefined)?.['rr_confidence_source_name'] ?? ''));
  protected readonly hrHolding = computed(() => {
    const value = this.state.lastPayload()?.radar?.logged_hr_valid;
    return value !== undefined && value !== null && Number(value) === 0;
  });
  protected readonly rrHolding = computed(() => {
    const value = this.state.lastPayload()?.radar?.logged_rr_valid;
    return value !== undefined && value !== null && Number(value) === 0;
  });
  protected readonly liveVerdict = computed(() => {
    const analysis = this.state.lastPayload()?.analysis as Record<string, unknown> | null;
    const verdictObj = analysis?.['ml_readiness_verdict'] as Record<string, unknown> | undefined;
    const verdict = typeof verdictObj?.['verdict'] === 'string' ? String(verdictObj['verdict']) : '';
    return verdict in LiveComponent.VERDICT_LABELS ? verdict : '';
  });
  protected readonly liveVerdictLabel = computed(() =>
    this.liveVerdict() ? LiveComponent.VERDICT_LABELS[this.liveVerdict()] : '');

  protected readonly hrBiasBuckets = computed(() => {
    const raw = this.seriesNumbers('raw_hr_uncorrected', 'raw_hr');
    const reference = this.seriesNumbers('ref_hr', 'ble_hr');
    const count = Math.min(raw.length, reference.length);
    if (count === 0) return [];
    const buckets = new Map<number, { sum: number; count: number }>();
    for (let index = 0; index < count; index += 1) {
      const rawValue = raw[raw.length - count + index];
      const refValue = reference[reference.length - count + index];
      if (rawValue <= 0 || refValue <= 0) continue;
      const bucket = Math.floor(refValue / 10) * 10;
      // PERFORMANCE OPTIMIZATION: Avoid unconditional object allocation and map set on every iteration.
      // Instead, fetch the existing entry. If it exists, update it in place. If it doesn't, create it once.
      // Measured impact: Reduces allocation overhead and Map.set operations, improving bucket aggregation speed.
      const entry = buckets.get(bucket);
      if (entry) {
        entry.sum += rawValue - refValue;
        entry.count += 1;
      } else {
        buckets.set(bucket, { sum: rawValue - refValue, count: 1 });
      }
    }
    const values = [...buckets.entries()].sort(([a], [b]) => a - b).slice(-6);
    const maxBias = Math.max(1, ...values.map(([, entry]) => Math.abs(entry.sum / entry.count)));
    return values.map(([bucket, entry]) => {
      const bias = entry.sum / entry.count;
      return {
        label: `${bucket}-${bucket + 9} bpm`,
        bias,
        count: entry.count,
        width: Math.max(4, Math.abs(bias) / maxBias * 100)
      };
    });
  });

  protected readonly rrWarnings = computed(() => {
    const warnings: string[] = [];
    if (this.metricState('rr_anchor_fresh') === 'No') warnings.push('RR anchor is stale; publish values may rely on aged state.');
    const age = this.metricNumber('candidate_rr_age_ms');
    if (age !== null && age > 10000) warnings.push('RR candidate is older than 10 seconds.');
    if (this.metricState('rr_midsession_raw_reanchor_blocked') === 'Yes') {
      warnings.push(`Mid-session re-anchor blocked: ${this.metricLabel('rr_midsession_raw_reanchor_reason')}.`);
    }
    if (this.state.telemetryStale()) warnings.push('Live telemetry payload is stale.');
    return warnings;
  });

  analysisMetric(key: string): string {
    const analysis = this.state.lastPayload()?.analysis;
    const value = analysis?.[key];
    if (value === undefined || value === null || value === '') return '--';
    return typeof value === 'object' ? JSON.stringify(value) : String(value);
  }

  analysisNested(recordKey: string, key: string, decimals?: number): string {
    const analysis = this.state.lastPayload()?.analysis;
    const record = analysis?.[recordKey];
    if (!record || typeof record !== 'object') return '--';
    const value = (record as Record<string, unknown>)[key];
    if (decimals !== undefined) {
      const number = Number(value);
      return Number.isFinite(number) ? number.toFixed(decimals) : '--';
    }
    return value === undefined || value === null || value === '' ? '--' : String(value);
  }

  histogramSummary(key: string): string {
    const raw = this.state.lastPayload()?.analysis?.[key];
    if (!raw || typeof raw !== 'object') return '--';
    const entries = Object.entries(raw as Record<string, unknown>)
      .map(([label, value]) => [label, Number(value)] as const)
      .filter(([, value]) => Number.isFinite(value))
      .sort((a, b) => b[1] - a[1])
      .slice(0, 3);
    return entries.length > 0 ? entries.map(([label, value]) => `${label}=${value}`).join(' | ') : '--';
  }

  exportAuditLog(format: 'json' | 'csv'): void {
    const payload = this.state.lastPayload();
    const eventRows = (payload?.events || []).map(event => ({
      timestamp: this.eventTime(event),
      kind: 'event',
      severity: '',
      message: this.formatEvent(event)
    }));
    const alertRows = this.state.alertHistory().map(alert => ({
      timestamp: new Date(alert.ts).toISOString(),
      kind: 'alert',
      severity: alert.severity,
      message: alert.msg
    }));
    const rows = [...eventRows, ...alertRows];
    const content = format === 'json'
      ? JSON.stringify({
          exported_at: new Date().toISOString(),
          connection: this.state.ctlStatus(),
          analysis: payload?.analysis || null,
          rows
        }, null, 2)
      : [
          'timestamp,kind,severity,message',
          ...rows.map(row => [row.timestamp, row.kind, row.severity, row.message]
            .map(value => `"${String(value).replaceAll('"', '""')}"`).join(','))
        ].join('\n');
    this.downloadText(content, `radar-vital-audit.${format}`, format === 'json' ? 'application/json' : 'text/csv');
  }

  private downloadText(content: string, filename: string, type: string): void {
    const href = URL.createObjectURL(new Blob([content], { type }));
    const anchor = document.createElement('a');
    anchor.href = href;
    anchor.download = filename;
    anchor.click();
    URL.revokeObjectURL(href);
    this.state.triggerHaptic('success');
  }

  private telemetryValue(key: string): unknown {
    const payload = this.state.lastPayload();
    const radarValue = payload?.radar?.[key];
    if (radarValue !== undefined && radarValue !== null && radarValue !== '') return radarValue;
    const series = payload?.series as Record<string, unknown> | undefined;
    const values = series?.[key];
    return Array.isArray(values) && values.length > 0 ? values[values.length - 1] : undefined;
  }

  protected seriesNumbers(...keys: string[]): number[] {
    const series = this.state.lastPayload()?.series as Record<string, unknown> | undefined;
    for (const key of keys) {
      const values = series?.[key];
      if (Array.isArray(values) && values.length > 0) {
        return values.map(value => Number(value)).filter(value => Number.isFinite(value));
      }
    }
    return [];
  }

  protected trimTrend(points: number[]): number[] {
    const range = this.trendRange();
    return range === 'max' ? points : points.slice(-range);
  }

  // --- Real-time Waveforms & Trends Canvas plots ---
  protected requestCanvasDraw(): void {
    if (!this.viewReady) return;
    this.renderScheduler.request(
      this,
      () => {
        this.drawTargetPosition();
        this.drawBlandAltman();
      },
      () => this.activeTabIndex() === 0 && this.overviewCanvasRefs()
        .some(ref => this.renderScheduler.canvasVisible(ref?.nativeElement)),
      100
    );
  }

  private overviewCanvasRefs(): ElementRef<HTMLCanvasElement>[] {
    return [
      this.overviewTab?.targetCanvas,
      this.overviewTab?.baCanvas
    ].filter((ref): ref is ElementRef<HTMLCanvasElement> => !!ref);
  }

  private drawTargetPosition(): void {
    const targetCanvas = this.overviewTab?.targetCanvas;
    if (this.activeTabIndex() !== 0 || !targetCanvas) return;
    const canvas = targetCanvas.nativeElement;
    const width = canvas.clientWidth;
    const height = canvas.clientHeight;
    if (width <= 0 || height <= 0) return;

    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== width * dpr || canvas.height !== height * dpr) {
      canvas.width = width * dpr;
      canvas.height = height * dpr;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.resetTransform();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, width, height);

    const originX = width / 2;
    const originY = height - 12;
    const radius = Math.min(width / 2 - 14, height - 24);
    if (radius <= 0) return;

    const gridColor = this.canvasToken(canvas, '--md-sys-color-outline-variant', '#d3dfec');
    const targetColor = this.canvasToken(canvas, '--rv-rr', this.canvasToken(canvas, '--md-sys-color-primary', '#0e7c72'));
    ctx.strokeStyle = gridColor;
    ctx.lineWidth = 1;
    for (const factor of [0.33, 0.66, 1]) {
      ctx.beginPath();
      ctx.arc(originX, originY, radius * factor, Math.PI, Math.PI * 2);
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(originX, originY);
    ctx.lineTo(originX, originY - radius);
    ctx.stroke();

    const x = this.metricNumber('primary_x');
    const y = this.metricNumber('primary_y');
    if (x === null || y === null || y < 0) return;
    const scale = radius / 3;
    const pointX = originX + x * scale;
    const pointY = originY - y * scale;

    ctx.save();
    ctx.strokeStyle = targetColor;
    ctx.globalAlpha = 0.28;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(pointX, pointY, 10, 0, Math.PI * 2);
    ctx.stroke();
    ctx.restore();

    ctx.fillStyle = targetColor;
    ctx.beginPath();
    ctx.arc(pointX, pointY, 4.5, 0, Math.PI * 2);
    ctx.fill();
  }

  private drawBlandAltman(): void {
    if (this.activeTabIndex() !== 0) return;
    const baCanvas = this.overviewTab?.baCanvas;
    if (!baCanvas) return;

    const canvas = baCanvas.nativeElement;
    const w = canvas.clientWidth;
    const h = canvas.clientHeight;
    if (w <= 0 || h <= 0) return;

    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== w * dpr || canvas.height !== h * dpr) {
      canvas.width = w * dpr;
      canvas.height = h * dpr;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.resetTransform();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, w, h);

    const pad = 30;
    const innerW = w - pad * 2;
    const innerH = h - pad * 2;
    if (innerW <= 0 || innerH <= 0) return;

    const isHc = document.documentElement.dataset['theme'] === 'hc';
    const uiFont = this.canvasToken(canvas, '--rvt-ui-font', 'system-ui, sans-serif');
    const outlineColor = this.canvasToken(canvas, '--md-sys-color-outline-variant', '#d3dfec');
    const textColor = this.canvasToken(canvas, '--md-sys-color-on-surface-variant', '#4d5e74');
    const errorColor = this.canvasToken(canvas, '--md-sys-color-error', '#ba1a1a');
    const warnColor = this.canvasToken(canvas, '--rv-warn', this.canvasToken(canvas, '--md-sys-color-warning', '#8a5a00'));
    const okColor = this.canvasToken(canvas, '--md-sys-color-success', this.canvasToken(canvas, '--rv-ok', '#256d3b'));
    const surfaceColor = this.canvasToken(canvas, '--md-sys-color-surface', '#ffffff');

    const rawPairs = this.baMetric() === 'hr' ? this.baHrPairs() : this.baRrPairs();
    const pairs = rawPairs.filter(p => Number.isFinite(p.mean) && Number.isFinite(p.diff));
    if (pairs.length === 0) {
      ctx.fillStyle = textColor;
      ctx.font = `13px ${uiFont}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('Reference oximeter data required for Bland-Altman analysis.', w / 2, h / 2);
      return;
    }

    const means = pairs.map(p => p.mean);
    const diffs = pairs.map(p => p.diff);

    const minX = Math.min(...means) - 5;
    const maxX = Math.max(...means) + 5;
    const rangeX = Math.max(1, maxX - minX);

    const maxAbsDiff = Math.max(...diffs.map(Math.abs), 5);
    const minY = -maxAbsDiff - 2;
    const maxY = maxAbsDiff + 2;
    const rangeY = Math.max(1, maxY - minY);

    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 1;

    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = textColor;
    ctx.font = `10px ${uiFont}`;

    const yZero = pad + innerH - ((0 - minY) / rangeY) * innerH;
    ctx.save();
    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(pad, yZero);
    ctx.lineTo(w - pad, yZero);
    ctx.stroke();
    ctx.restore();

    const stats = this.baStats();
    if (stats) {
      const yMean = pad + innerH - ((stats.meanDiff - minY) / rangeY) * innerH;
      const yHi = pad + innerH - ((stats.hi - minY) / rangeY) * innerH;
      const yLo = pad + innerH - ((stats.lo - minY) / rangeY) * innerH;

      ctx.save();
      ctx.strokeStyle = errorColor;
      ctx.globalAlpha = isHc ? 1 : 0.9;
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 3]);
      ctx.beginPath();
      ctx.moveTo(pad, yMean);
      ctx.lineTo(w - pad, yMean);
      ctx.stroke();

      ctx.fillStyle = errorColor;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'bottom';
      ctx.fillText(`Mean Bias: ${stats.meanDiff.toFixed(2)}`, pad + 4, yMean - 2);

      ctx.strokeStyle = warnColor;
      ctx.globalAlpha = isHc ? 1 : 0.9;
      ctx.lineWidth = 1.5;
      ctx.setLineDash(isHc ? [2, 3] : [4, 4]);
      ctx.beginPath();
      ctx.moveTo(pad, yHi);
      ctx.lineTo(w - pad, yHi);
      ctx.stroke();
      ctx.fillStyle = warnColor;
      ctx.fillText(`+1.96 SD: ${stats.hi.toFixed(2)}`, pad + 4, yHi - 2);

      ctx.beginPath();
      ctx.moveTo(pad, yLo);
      ctx.lineTo(w - pad, yLo);
      ctx.stroke();
      ctx.fillText(`-1.96 SD: ${stats.lo.toFixed(2)}`, pad + 4, yLo + 10);
      ctx.restore();
    }

    pairs.forEach(p => {
      const cx = pad + ((p.mean - minX) / rangeX) * innerW;
      const cy = pad + innerH - ((p.diff - minY) / rangeY) * innerH;

      let color = textColor;
      let shape: 'circle' | 'diamond' | 'triangle' = 'circle';
      if (Number.isFinite(p.pqi)) {
        if (p.pqi > 0.3) {
          color = okColor;
          shape = 'circle';
        } else if (p.pqi >= 0.15) {
          color = warnColor;
          shape = 'diamond';
        } else {
          color = errorColor;
          shape = 'triangle';
        }
      }

      ctx.fillStyle = color;
      ctx.beginPath();
      if (shape === 'diamond') {
        ctx.moveTo(cx, cy - 4.5);
        ctx.lineTo(cx + 4.5, cy);
        ctx.lineTo(cx, cy + 4.5);
        ctx.lineTo(cx - 4.5, cy);
        ctx.closePath();
      } else if (shape === 'triangle') {
        ctx.moveTo(cx, cy - 4.5);
        ctx.lineTo(cx + 4.5, cy + 3.5);
        ctx.lineTo(cx - 4.5, cy + 3.5);
        ctx.closePath();
      } else {
        ctx.arc(cx, cy, 4, 0, 2 * Math.PI);
      }
      ctx.fill();
      ctx.strokeStyle = isHc ? '#000000' : surfaceColor;
      ctx.lineWidth = isHc ? 1 : 0.75;
      ctx.stroke();
    });
  }

  private canvasToken(canvas: HTMLCanvasElement, token: string, fallback: string): string {
    if (this.themeTokens) return this.themeTokens.getToken(token, fallback);
    if (typeof getComputedStyle === 'undefined') return fallback;
    return getComputedStyle(canvas).getPropertyValue(token).trim() || fallback;
  }
}

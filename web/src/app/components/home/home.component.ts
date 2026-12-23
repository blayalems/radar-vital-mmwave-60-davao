import { ChangeDetectionStrategy, Component, inject, OnInit, OnDestroy, ElementRef, HostListener, ViewChild, AfterViewInit, computed, effect, signal } from '@angular/core';
import { KeyValuePipe, UpperCasePipe } from '@angular/common';
import { DurationPipe } from '../../pipes/duration.pipe';
import { FormsModule } from '@angular/forms';
import { Router, RouterModule } from '@angular/router';

// Angular Material 3 modules
import { MatCardModule } from '@angular/material/card';
import { MatButtonModule } from '@angular/material/button';
import { MatIconModule } from '@angular/material/icon';
import { MatFormFieldModule } from '@angular/material/form-field';
import { MatInputModule } from '@angular/material/input';
import { MatSelectModule } from '@angular/material/select';
import { MatCheckboxModule } from '@angular/material/checkbox';
import { MatProgressSpinnerModule } from '@angular/material/progress-spinner';
import { MatChipsModule } from '@angular/material/chips';
import { MatSnackBar, MatSnackBarModule } from '@angular/material/snack-bar';
import { MatDialog } from '@angular/material/dialog';

import { StateService } from '../../services/state.service';
import { ApiRequestError, ApiService } from '../../services/api.service';
import { AuthService } from '../../services/auth.service';
import { TelemetryService } from '../../services/telemetry.service';
import { AudioService } from '../../services/audio.service';
import { BluetoothService } from '../../services/bluetooth.service';
import { InstallPromptService } from '../../services/install-prompt.service';
import { ServerLifecycleService } from '../../services/server-lifecycle.service';
import { I18nService } from '../../services/i18n.service';
import { ChartRenderSchedulerService } from '../../services/chart-render-scheduler.service';
import { ThemeTokenCacheService } from '../../services/theme-token-cache.service';
import {
  ReleaseCompatibilityService
} from '../../services/release-compatibility.service';
import type { ClientReleaseHandshake } from '../../services/release-compatibility.service';
import { TranslatePipe } from '../../i18n/translate.pipe';
import { BleScanDevice, normalizePreflightStatus, PreflightCheck, SessionRecord, SubjectProfileRecord, SessionDataPayload, SetupState } from '../../models/rvt.models';
import {
  PreflightRequestCoordinator,
  PreflightSetup,
  preflightSetupFingerprint
} from './preflight-request-coordinator.service';
import {
  ParticipantStudySetupComponent,
  studySetupError,
  studyTrialId
} from '../participant-study-setup/participant-study-setup.component';
import { describePlacementZone } from './placement-zone';
export { preflightSetupFingerprint } from './preflight-request-coordinator.service';

const FALLBACK_RADAR_PORT = 'COM10';
const DEFAULT_RADAR_PORT_CHOICES = ['COM7', FALLBACK_RADAR_PORT, 'COM3', 'COM4', 'COM11', 'COM12', '/dev/ttyUSB0', '/dev/ttyUSB1'];
const START_BLOCKING_PREFLIGHT_IDS = new Set([
  'serial_port_list',
  'session_folder_writable',
  'disk_space',
  'schema_hash_consistency',
  'clock_monotonic_sanity'
]);

interface SessionStartPayload {
  idempotency_key: string;
  duration_s: number;
  radar_port: string;
  ble_address: string;
  subject_label: string;
  operator_label: string;
  station_label: string;
  subject_profile_id: string;
  participant_id: string;
  trial_id: string;
  study_mode: 'confirmatory' | 'exploratory';
  study_classification: 'confirmatory' | 'exploratory';
  condition_id: string;
  distance_m: number;
  barrier_type: 'none' | 'cardboard';
  trial_number: number;
  planned_duration_s: number;
  model_family: 'none' | 'gradient_boosting' | 'cnn_1d';
  model_bundle?: string;
  ble_profile: string;
  skip_countdown: boolean;
  client_handshake: ClientReleaseHandshake;
  advanced: { notify_char: string };
}

interface SessionStartIntent {
  idempotencyKey: string;
  payloadFingerprint: string;
}

export function createSessionStartIdempotencyKey(): string {
  if (typeof globalThis.crypto?.randomUUID === 'function') {
    return globalThis.crypto.randomUUID();
  }
  const bytes = new Uint8Array(16);
  globalThis.crypto?.getRandomValues?.(bytes);
  if (!bytes.some(Boolean)) {
    const timestamp = Date.now();
    for (let index = 0; index < bytes.length; index++) {
      bytes[index] = (timestamp >>> ((index % 6) * 8)) & 0xff;
    }
  }
  bytes[6] = (bytes[6] & 0x0f) | 0x40;
  bytes[8] = (bytes[8] & 0x3f) | 0x80;
  const hex = [...bytes].map(value => value.toString(16).padStart(2, '0')).join('');
  return `${hex.slice(0, 8)}-${hex.slice(8, 12)}-${hex.slice(12, 16)}-${hex.slice(16, 20)}-${hex.slice(20)}`;
}

export function mergeRadarPortChoices(...groups: Array<Array<string | undefined> | undefined>): string[] {
  const seen = new Set<string>();
  const choices: string[] = [];
  for (const group of groups) {
    for (const value of group || []) {
      const port = String(value || '').trim();
      if (!port) continue;
      const key = port.toLowerCase();
      if (seen.has(key)) continue;
      seen.add(key);
      choices.push(port);
    }
  }
  return choices;
}

export function isStartBlockingPreflightCheck(check: PreflightCheck): boolean {
  return START_BLOCKING_PREFLIGHT_IDS.has(check.id) && ['bad', 'fail', 'error'].includes(normalizePreflightStatus(check));
}

export function sessionStartTimestampMs(session: Pick<SessionRecord, 'started_at' | 'started_ms'>): number | null {
  const direct = Number(session.started_ms);
  if (Number.isFinite(direct) && direct > 0) return direct;
  if (session.started_at) {
    const parsed = new Date(session.started_at).getTime();
    if (Number.isFinite(parsed) && parsed > 0) return parsed;
  }
  return null;
}

@Component({
  selector: 'app-home',
  imports: [
    DurationPipe,
    KeyValuePipe,
    UpperCasePipe,
    FormsModule,
    RouterModule,
    MatCardModule,
    MatButtonModule,
    MatIconModule,
    MatFormFieldModule,
    MatInputModule,
    MatSelectModule,
    MatCheckboxModule,
    MatProgressSpinnerModule,
    MatChipsModule,
    MatSnackBarModule,
    TranslatePipe,
    ParticipantStudySetupComponent
  ],
  templateUrl: './home.component.html',
  styleUrl: './home.component.css',
  changeDetection: ChangeDetectionStrategy.OnPush
})
export class HomeComponent implements OnInit, OnDestroy, AfterViewInit {
  protected readonly state = inject(StateService);
  protected readonly Math = Math;
  protected readonly api = inject(ApiService);
  protected readonly telemetry = inject(TelemetryService);
  protected readonly audio = inject(AudioService);
  protected readonly bluetooth = inject(BluetoothService);
  protected readonly installPrompt = inject(InstallPromptService);
  protected readonly serverLifecycle = inject(ServerLifecycleService);
  protected readonly i18n = inject(I18nService);
  protected readonly compatibility = inject(ReleaseCompatibilityService);
  protected participantRosterValid = false;
  private readonly router = inject(Router);
  private readonly snackBar = inject(MatSnackBar);
  private readonly auth = inject(AuthService, { optional: true });
  private readonly dialog = inject(MatDialog, { optional: true });
  private readonly renderScheduler = inject(ChartRenderSchedulerService);
  private readonly themeTokens = inject(ThemeTokenCacheService, { optional: true });
  private readonly preflightRequests = inject(PreflightRequestCoordinator);

  @ViewChild('radarCanvas', { static: false }) radarCanvas!: ElementRef<HTMLCanvasElement>;
  @ViewChild('trendCanvas', { static: false }) trendCanvas!: ElementRef<HTMLCanvasElement>;
  @ViewChild(ParticipantStudySetupComponent) studySetup?: ParticipantStudySetupComponent;

  private canvasCtx: CanvasRenderingContext2D | null = null;
  private trendCtx: CanvasRenderingContext2D | null = null;
  private resizeObserver: ResizeObserver | null = null;
  private viewReady = false;
  private destroyed = false;
  private homeInitialized = false;
  private initRunSeq = 0;
  private lastInitializedSourceKey = '';
  private lastSparklineSourceKey = '';
  private sparklineRunSeq = 0;
  private customMinutesEditing = false;
  private readonly sparklineRenderOwner = {};
  private sparklineQueueTimer: ReturnType<typeof setTimeout> | null = null;

  constructor() {
    effect(() => {
      this.state.lastPayload();
      this.state.spark();
      this.state.ctlStatus();
      if (typeof this.state.theme === 'function') this.state.theme();
      if (typeof this.state.palette === 'function') this.state.palette();
      this.requestCanvasDraw();
    });

    effect(() => {
      this.state.sessionItems();
      this.state.sessionNotes();
      this.sessionFilter();
      if (typeof this.state.theme === 'function') this.state.theme();
      if (typeof this.state.palette === 'function') this.state.palette();
      this.scheduleSessionSparklines();
    });

    effect(() => {
      const setup = this.state.setup();
      if (this.customMinutesEditing) return;
      if (setup.customUnit === 'm' && setup.customDuration >= 1 && setup.customDuration <= 60) {
        this.customMinutesInput.set(String(setup.customDuration));
      } else {
        this.customMinutesInput.set('');
      }
    });

    effect(() => {
      const demoActive = typeof this.state.demoSourceActive === 'function' ? this.state.demoSourceActive() : false;
      const ctlStatus = this.state.ctlStatus();
      const lifecycleStatus = typeof this.serverLifecycle.status === 'function' ? this.serverLifecycle.status() : 'unknown';
      const locked = this.auth?.isLocked ? this.auth.isLocked() : false;
      const sourceScopeKey = `${demoActive ? 1 : 0}:${ctlStatus?.mode ?? ''}`;
      if (sourceScopeKey !== this.lastSparklineSourceKey) {
        this.lastSparklineSourceKey = sourceScopeKey;
        this.sparklineCache = {};
        this.sparklineRunSeq += 1;
      }

      if (!this.homeInitialized || this.destroyed) return;
      const nextKey = `${sourceScopeKey}:${ctlStatus?.ok ? 1 : 0}:${lifecycleStatus}:${locked ? 1 : 0}`;
      if (!this.lastInitializedSourceKey || nextKey === this.lastInitializedSourceKey) return;

      const canLoadLive = lifecycleStatus !== 'stopped' && Boolean(ctlStatus?.ok || lifecycleStatus === 'running');
      if (!locked && (demoActive || canLoadLive)) {
        this.lastInitializedSourceKey = nextKey;
        void this.initializeHome(true);
      }
    });
  }

  // Local form and loading state signals
  readonly radarPorts = signal<string[]>([...DEFAULT_RADAR_PORT_CHOICES]);
  readonly bleDevices = signal<BleScanDevice[]>([]);
  readonly subjectProfiles = signal<Record<string, SubjectProfileRecord>>({});
  readonly subjectProfilesError = signal('');
  readonly sessionsError = signal('');
  readonly preflightError = signal('');
  readonly isScanningPorts = signal(false);
  readonly isScanningBle = signal(false);
  readonly bleScanAttempted = signal(false);
  readonly bleScanError = signal('');
  readonly isValidatingNativeBle = signal(false);
  readonly nativeBleProbeStatus = signal('');
  readonly sessionsLoading = signal(false);
  readonly subjectProfilesLoading = signal(false);
  readonly isStartingSession = signal(false);
  readonly customMinutesInput = signal('');
  readonly selectedDurationSignal = signal(30);
  get selectedDuration(): number {
    return this.selectedDurationSignal();
  }
  set selectedDuration(value: number) {
    this.selectedDurationSignal.set(value);
  }
  private startIntent: SessionStartIntent | null = null;
  private startInFlight: Promise<void> | null = null;

  readonly sessionFilter = signal<'all' | 'pass' | 'warn' | 'fail' | 'tagged'>('all');

  readonly preflightChecksSignal = computed(() => this.state.preflightChecks());
  readonly isPreflightRunningSignal = computed(() => this.state.preflightRunning());

  get preflightChecks(): PreflightCheck[] {
    return this.preflightChecksSignal();
  }

  get isPreflightRunning(): boolean {
    return this.isPreflightRunningSignal();
  }

  readonly checksPassedCount = computed(() =>
    this.preflightChecksSignal().filter(c => this.checkPasses(c)).length
  );

  readonly readinessPercentage = computed(() => {
    const checks = this.preflightChecksSignal();
    if (!checks.length) return 0;
    return Math.round((this.checksPassedCount() / checks.length) * 100);
  });

  readonly hasBlockingPreflightFailureSignal = computed(() =>
    this.preflightChecksSignal().some(check => isStartBlockingPreflightCheck(check))
  );

  readonly placementZone = computed(() =>
    describePlacementZone(this.state.lastPayload()?.radar?.distance_cm)
  );

  readonly bleDeviceRows = computed(() =>
    this.bleDevices().map(dev => ({
      dev,
      address: this.bleDeviceAddress(dev),
      signalClass: this.bleSignalClass(dev.rssi),
      signalLabel: this.bleSignalLabel(dev.rssi)
    }))
  );

  readonly filteredSessions = computed(() => {
    const list = this.state.sessionItems();
    const filter = this.sessionFilter();
    if (filter === 'all') return list;
    if (filter === 'tagged') {
      return list.filter(s => this.state.sessionNotes()[s.session_id]);
    }
    return list.filter(s => {
      const verd = this.sessionVerdict(s).toLowerCase();
      if (filter === 'pass') return verd === 'ready' || verd === 'pass';
      if (filter === 'warn') return verd === 'conditional' || verd === 'warn';
      if (filter === 'fail') return verd === 'unready' || verd === 'fail' || verd === 'not_ready';
      return true;
    });
  });

  readonly groupedSessions = computed(() => {
    const list = this.filteredSessions();
    const notes = this.state.sessionNotes();
    const sorted = [...list].sort((a, b) => {
      const timeA = sessionStartTimestampMs(a) ?? -1;
      const timeB = sessionStartTimestampMs(b) ?? -1;
      return timeB - timeA;
    });

    const groups: Record<string, Array<{
      session: SessionRecord;
      startTimeLabel: string;
      durationLabel: string;
      subjectLabel: string;
      verdict: string;
      summaryText: string;
    }>> = {};

    for (const session of sorted) {
      const startedMs = sessionStartTimestampMs(session);
      const dateLabel = startedMs
        ? new Date(startedMs).toLocaleDateString(undefined, { weekday: 'long', year: 'numeric', month: 'long', day: 'numeric' })
        : 'Undated sessions';
      if (!groups[dateLabel]) {
        groups[dateLabel] = [];
      }
      groups[dateLabel].push({
        session,
        startTimeLabel: this.sessionStartTimeLabel(session),
        durationLabel: this.sessionDuration(session),
        subjectLabel: this.sessionSubjectLabel(session),
        verdict: this.sessionVerdict(session),
        summaryText: notes[session.session_id] || session.summary || 'No operator summary recorded.'
      });
    }

    return Object.keys(groups).map(dateLabel => ({
      dateLabel,
      items: groups[dateLabel]
    }));
  });

  ngOnInit() {
    this.homeInitialized = true;
    this.selectedDuration = this.state.setup().duration_s;
    void this.initializeHome(false);
  }

  private currentSourceKey(): string {
    const demoActive = typeof this.state.demoSourceActive === 'function' ? this.state.demoSourceActive() : false;
    const ctlStatus = this.state.ctlStatus();
    const lifecycleStatus = typeof this.serverLifecycle.status === 'function' ? this.serverLifecycle.status() : 'unknown';
    const locked = this.auth?.isLocked ? this.auth.isLocked() : false;
    return `${demoActive ? 1 : 0}:${ctlStatus?.mode ?? ''}:${ctlStatus?.ok ? 1 : 0}:${lifecycleStatus}:${locked ? 1 : 0}`;
  }

  private async initializeHome(isRecovery = false): Promise<void> {
    const seq = ++this.initRunSeq;
    await this.serverLifecycle.bootstrap();
    if (this.destroyed || seq !== this.initRunSeq) return;
    this.lastInitializedSourceKey = this.currentSourceKey();
    if (this.serverLifecycle.status() === 'offline' || this.serverLifecycle.status() === 'error') {
      // In demo/sandbox mode the Python server is intentionally absent; still
      // load the sandbox preflight, sessions and defaults so the readiness
      // surfaces populate. Only bail out when a live trainer is expected.
      if (!this.state.demoMode() && !this.state.autoDemoActive()) {
        if (!isRecovery) {
          this.snackBar.open('Python server is offline. Use Settings > Python Server to start, pair, or retry.', 'Dismiss', { duration: 7000 });
        }
        return;
      }
    }
    this.sparklineCache = {};
    this.sparklineRunSeq += 1;
    await Promise.all([
      this.refreshDefaults(),
      this.loadSubjectProfiles(),
      this.loadSessions(),
      this.compatibility.refresh(this.state.ctlStatus()),
      ...(isRecovery && this.studySetup ? [this.studySetup.refreshAll()] : [])
    ]);
    if (this.destroyed || seq !== this.initRunSeq) return;
    await this.scanSerialPorts(false);
    if (this.destroyed || seq !== this.initRunSeq) return;
    await this.runPreflight();
  }

  protected async installApp(): Promise<void> {
    this.state.triggerHaptic('tap');
    const outcome = await this.installPrompt.promptInstall();
    if (outcome === 'accepted') {
      this.snackBar.open('Install started. Follow your browser prompt to finish.', 'Dismiss', { duration: 4000 });
    } else if (outcome === 'dismissed') {
      this.snackBar.open('Install prompt dismissed. You can still install from your browser menu.', 'Dismiss', { duration: 4000 });
    } else {
      this.snackBar.open('Install prompt is not available in this shell.', 'Dismiss', { duration: 4000 });
    }
  }

  protected dismissInstallBanner(): void {
    this.installPrompt.dismiss();
    this.state.triggerHaptic('tap');
  }

  @HostListener('document:keydown', ['$event'])
  onKeyboardShortcut(event: KeyboardEvent): void {
    if (event.defaultPrevented || this.state.currentView() !== 'home' || event.repeat) return;
    if (this.auth?.isLocked?.()) return;
    if (this.dialog && this.dialog.openDialogs.length > 0) return;
    const target = event.target instanceof Element ? event.target : null;
    if (target?.closest('input, textarea, select, [contenteditable], [role="textbox"], [role="combobox"], [role="menu"], [role="listbox"]')) return;
    if (event.ctrlKey || event.metaKey || event.altKey || event.shiftKey) return;
    const key = event.key.toLowerCase();
    if (key === 'q') {
      event.preventDefault();
      void this.runPreflight();
    } else if (key === 'n') {
      event.preventDefault();
      void this.startSession();
    }
  }

  ngAfterViewInit() {
    this.viewReady = true;
    if (this.radarCanvas) {
      this.canvasCtx = this.radarCanvas.nativeElement.getContext('2d');
    }
    if (this.trendCanvas) {
      this.trendCtx = this.trendCanvas.nativeElement.getContext('2d');
    }
    if (typeof ResizeObserver !== 'undefined') {
      this.resizeObserver = new ResizeObserver(() => this.requestCanvasDraw());
      if (this.radarCanvas) this.resizeObserver.observe(this.radarCanvas.nativeElement);
      if (this.trendCanvas) this.resizeObserver.observe(this.trendCanvas.nativeElement);
    }
    this.requestCanvasDraw();
  }

  ngOnDestroy() {
    this.destroyed = true;
    this.initRunSeq += 1;
    this.sparklineRunSeq += 1;
    this.renderScheduler.cancel(this);
    this.renderScheduler.cancel(this.sparklineRenderOwner);
    if (this.sparklineQueueTimer) clearTimeout(this.sparklineQueueTimer);
    this.resizeObserver?.disconnect();
  }

  async refreshDefaults() {
    try {
      const defs = await this.api.loadDefaults();
      if (defs) {
        if (defs.radar_port) {
          this.state.setup.update(s => {
            const current = String(s.radar_port || '').trim();
            const preserveOperatorChoice = current && current.toUpperCase() !== FALLBACK_RADAR_PORT;
            return { ...s, radar_port: preserveOperatorChoice ? current : (defs.radar_port ?? current) };
          });
        }
        this.radarPorts.set(mergeRadarPortChoices(
          [this.state.setup().radar_port],
          Array.isArray(defs.serial_ports) ? defs.serial_ports : undefined,
          [defs.radar_port],
          DEFAULT_RADAR_PORT_CHOICES
        ));
      }
    } catch (e) {
      console.warn('Could not load hardware defaults, using fallback lists', e);
    }
  }

  selectDuration(seconds: number) {
    this.customMinutesEditing = false;
    this.customMinutesInput.set('');
    this.selectedDuration = seconds;
    this.state.setup.update(s => ({
      ...s,
      duration_s: seconds,
      customDuration: seconds,
      customUnit: 's'
    }));
    this.state.triggerHaptic('tap');
  }

  onCustomMinutesFocus(): void {
    this.customMinutesEditing = true;
  }

  onCustomMinutesInput(value: unknown): void {
    const text = String(value ?? '');
    this.customMinutesInput.set(text);
    const trimmed = text.trim();
    if (!trimmed) return;
    const raw = Number(trimmed);
    if (Number.isFinite(raw) && raw >= 1 && raw <= 60) {
      const minutes = Math.round(raw);
      const seconds = minutes * 60;
      this.selectedDuration = seconds;
      this.state.setup.update(s => ({
        ...s,
        duration_s: seconds,
        customDuration: minutes,
        customUnit: 'm'
      }));
    }
  }

  commitCustomDurationMinutes(): void {
    this.customMinutesEditing = false;
    const trimmed = this.customMinutesInput().trim();
    if (!trimmed) {
      if (this.state.setup().customUnit === 'm') {
        this.selectDuration(30);
      }
      return;
    }
    this.selectCustomDurationMinutes(trimmed);
    this.customMinutesInput.set(String(this.state.setup().customDuration));
  }

  selectCustomDurationMinutes(value: unknown): void {
    const raw = Number(value);
    const minutes = Math.max(1, Math.min(60, Math.round(Number.isFinite(raw) && raw > 0 ? raw : 1)));
    const seconds = minutes * 60;
    this.selectedDuration = seconds;
    this.customMinutesInput.set(String(minutes));
    this.state.setup.update(s => ({
      ...s,
      duration_s: seconds,
      customDuration: minutes,
      customUnit: 'm'
    }));
    this.state.triggerHaptic('tap');
  }

  onFormChange() {
    void this.runPreflight();
  }

  updateSetup<K extends keyof ReturnType<StateService['setup']>>(key: K, value: ReturnType<StateService['setup']>[K]): void {
    this.state.setup.update(setup => ({ ...setup, [key]: value }));
  }

  async loadSubjectProfiles(): Promise<void> {
    this.subjectProfilesLoading.set(true);
    this.subjectProfilesError.set('');
    try {
      this.subjectProfiles.set(await this.api.loadSubjectProfiles());
    } catch (error: unknown) {
      this.subjectProfiles.set({});
      this.subjectProfilesError.set(error instanceof Error && error.message ? error.message : 'Subject profiles could not be loaded.');
    } finally {
      this.subjectProfilesLoading.set(false);
    }
  }

  async loadSessions(): Promise<void> {
    this.sessionsLoading.set(true);
    this.sessionsError.set('');
    try {
      this.sparklineCache = {};
      this.sparklineRunSeq += 1;
      this.state.sessionItems.set(await this.api.loadSessions());
    } catch (error: unknown) {
      this.state.sessionItems.set([]);
      this.sessionsError.set(error instanceof Error && error.message ? error.message : 'Session history could not be loaded.');
    } finally {
      this.sessionsLoading.set(false);
    }
  }

  async scanSerialPorts(refreshPreflightAfterChange = true) {
    const setupBefore = this.currentPreflightFingerprint();
    this.isScanningPorts.set(true);
    this.state.triggerHaptic('tap');
    try {
      const result = await this.api.loadSerialPorts();
      const ports = (result.ports || []).map(port => port.device).filter(Boolean);
      if (ports.length) {
        const current = String(this.state.setup().radar_port || '').trim();
        this.radarPorts.set(mergeRadarPortChoices([current], ports, [result.selected], DEFAULT_RADAR_PORT_CHOICES));
        if (current && ports.includes(current)) {
          // Keep the operator's explicit COM choice.
        } else if (ports.length === 1) {
          this.state.setup.update(setup => ({ ...setup, radar_port: ports[0] }));
        } else if (result.selected && ports.includes(result.selected)) {
          this.state.setup.update(setup => ({ ...setup, radar_port: result.selected! }));
        }
      }
      this.state.triggerHaptic('success');
    } catch (_) {
      this.state.triggerHaptic('warn');
    } finally {
      this.isScanningPorts.set(false);
      if (refreshPreflightAfterChange && setupBefore !== this.currentPreflightFingerprint()) {
        void this.runPreflight();
      }
    }
  }

  async scanBleDevices() {
    this.isScanningBle.set(true);
    this.bleScanAttempted.set(true);
    this.bleScanError.set('');
    this.state.triggerHaptic('tap');
    try {
      if (this.serverLifecycle.platform() === 'exe' && this.bluetooth.isSupported()) {
        const dev = await this.bluetooth.requestDevice();
        this.bleDevices.set([{
          id: dev.id,
          name: dev.name || 'Windows BLE device',
          address: String(dev.nativeHandle?.address || dev.id || '').trim()
        }]);
      } else if (this.state.ctlStatus()?.mode !== 'sandbox') {
        const response = await this.api.request<{
          ok?: boolean;
          devices?: BleScanDevice[];
          error?: string | { code?: string; message?: string };
        }>('/api/ble/scan?timeout_s=3');
        if (response?.ok === false) {
          const message = typeof response.error === 'string'
            ? response.error
            : (response.error?.message || 'BLE scan failed on trainer.');
          this.bleScanError.set(message);
          this.bleDevices.set([]);
          this.snackBar.open(message, 'Dismiss', { duration: 6000 });
          this.state.triggerHaptic('warn');
          return;
        }
        this.bleDevices.set(response.devices || []);
      } else if (this.bluetooth.isSupported() && !this.state.demoMode()) {
        const dev = await this.bluetooth.requestDevice();
        const address = String(dev.nativeHandle?.address || dev.id || '').trim();
        this.bleDevices.set([{
          id: dev.id,
          name: dev.name || 'BLE oximeter',
          address
        }]);
        if (address) {
          this.state.setup.update(s => ({ ...s, ble_address: address }));
          void this.runPreflight();
        }
      } else {
        this.bleDevices.set([
          { name: 'Demo oximeter', id: this.state.setup().ble_address, address: this.state.setup().ble_address }
        ]);
      }
      this.state.triggerHaptic('success');
    } catch (err) {
      console.warn(err);
      const message = err instanceof Error ? err.message : 'BLE scan failed.';
      this.bleScanError.set(message);
      this.state.triggerHaptic('warn');
    } finally {
      this.isScanningBle.set(false);
    }
  }

  protected applyBleDevice(device: BleScanDevice): void {
    const address = this.bleDeviceAddress(device);
    if (!address) {
      this.snackBar.open('BLE scan result has no hardware address. Pick a device with an address.', 'Dismiss', { duration: 5000 });
      this.state.triggerHaptic('warn');
      return;
    }
    this.updateSetup('ble_address', address);
    this.onFormChange();
    this.bleDevices.set([]);
    this.snackBar.open(`BLE reference set to ${device.name || address}.`, 'Dismiss', { duration: 3000 });
  }

  protected bleDeviceAddress(device: BleScanDevice): string {
    return (device.address || '').trim();
  }

  protected bleSignalClass(rssi: number | undefined): string {
    if (!Number.isFinite(rssi)) return 'unknown';
    if ((rssi ?? -100) > -60) return 'strong';
    if ((rssi ?? -100) >= -80) return 'fair';
    return 'weak';
  }

  protected bleSignalLabel(rssi: number | undefined): string {
    if (!Number.isFinite(rssi)) return 'Signal unknown';
    if ((rssi ?? -100) > -60) return 'Strong signal';
    if ((rssi ?? -100) >= -80) return 'Fair signal';
    return 'Weak signal';
  }

  async validateNativeBleReference(): Promise<void> {
    this.isValidatingNativeBle.set(true);
    this.nativeBleProbeStatus.set('');
    this.state.triggerHaptic('tap');
    try {
      const result = await this.bluetooth.validateReferenceNotification();
      const device = result.device.name || result.device.id;
      if (result.notificationBytes !== null) {
        this.nativeBleProbeStatus.set(
          `Native GATT verified: received ${result.notificationBytes} byte${result.notificationBytes === 1 ? '' : 's'} from ${device}. ` +
          'This probe validates local BLE only; trainer telemetry remains the session source.'
        );
        this.snackBar.open('Native BLE reference notification received.', 'Dismiss', { duration: 5000 });
        this.state.triggerHaptic('success');
      } else {
        this.nativeBleProbeStatus.set(
          `Connected to ${device}, but no AiLink notification arrived within five seconds. ` +
          'Do not approve this client for live BLE validation yet.'
        );
        this.snackBar.open('Native BLE connected without reference data.', 'Dismiss', { duration: 6000 });
        this.state.triggerHaptic('warn');
      }
    } catch (error: unknown) {
      const message = error instanceof Error ? error.message : 'Native BLE validation failed.';
      this.nativeBleProbeStatus.set(`Native GATT validation failed: ${message}`);
      this.snackBar.open(this.nativeBleProbeStatus(), 'Dismiss', { duration: 7000 });
      this.state.triggerHaptic('reject');
    } finally {
      this.isValidatingNativeBle.set(false);
    }
  }

  async runPreflight(): Promise<boolean> {
    const setup = this.capturePreflightSetup();
    this.state.preflightRunning.set(true);
    this.preflightError.set('');
    let superseded = false;
    try {
      const result = await this.preflightRequests.runAll(setup, () => this.currentPreflightFingerprint());
      if (result.status === 'superseded') {
        superseded = true;
        return false;
      }
      if (result.status === 'stale') {
        this.preflightError.set('Setup changed while checks were running. Run preflight again for the current radar and BLE selection.');
        return false;
      }
      if (result.status === 'applied') {
        this.state.preflightChecks.set(result.checks);
        this.state.preflightUpdatedAtMs.set(Date.now());
        return true;
      }
      this.preflightError.set(result.status === 'empty'
        ? 'Preflight returned no hardware checks.'
        : result.message);
      return false;
    } finally {
      if (!superseded) this.state.preflightRunning.set(false);
    }
  }

  async runSingleCheck(checkId: string) {
    const setup = this.capturePreflightSetup();
    this.state.preflightRunning.set(true);
    this.preflightError.set('');
    this.state.triggerHaptic('tap');
    let superseded = false;
    try {
      const result = await this.preflightRequests.runSingle(checkId, setup, () => this.currentPreflightFingerprint());
      if (result.status === 'superseded') {
        superseded = true;
        return;
      }
      if (result.status === 'stale') return;
      if (result.status === 'error') {
        this.preflightError.set(result.message);
        this.state.triggerHaptic('reject');
        return;
      }
      const check = result.check;
      if (check && check.id) {
        this.state.preflightChecks.set(this.preflightChecks.map(c => c.id === checkId ? check : c));
        this.state.preflightUpdatedAtMs.set(Date.now());
        if (this.checkPasses(check)) {
          this.state.triggerHaptic('success');
        } else {
          this.state.triggerHaptic('warn');
        }
      }
    } finally {
      if (!superseded) this.state.preflightRunning.set(false);
    }
  }

  getChecksPassedCount(): number {
    return this.checksPassedCount();
  }

  getReadinessPercentage(): number {
    return this.readinessPercentage();
  }

  hasBlockingPreflightFailure(): boolean {
    return this.hasBlockingPreflightFailureSignal();
  }

  preflightProgressLabel(): string {
    if (this.isPreflightRunning) return this.preflightChecks.length ? 'Refreshing hardware checks...' : 'Running hardware checks...';
    if (this.preflightChecks.length && this.preflightRequests.lastValidFingerprint !== this.currentPreflightFingerprint()) {
      return 'Setup changed. Run checks again.';
    }
    const updatedAt = this.state.preflightUpdatedAtMs();
    return updatedAt ? `Last checked ${new Date(updatedAt).toLocaleTimeString(undefined, { hour: 'numeric', minute: '2-digit' })}` : 'Not checked yet';
  }

  protected isCheckStartBlocking(check: PreflightCheck): boolean {
    return isStartBlockingPreflightCheck(check);
  }

  protected preflightStatusIcon(check: PreflightCheck): string {
    if (this.checkPasses(check)) return 'check_circle';
    return this.isCheckStartBlocking(check) ? 'error' : 'warning';
  }

  canStartSession(): boolean {
    return this.canStartWithoutCompatibility()
      && this.compatibility.summary().state !== 'incompatible';
  }

  private canStartWithoutCompatibility(): boolean {
    return !this.isPreflightRunning
      && this.participantRosterValid
      && this.preflightRequests.lastValidFingerprint === this.currentPreflightFingerprint()
      && this.preflightChecks.length > 0
      && !this.hasBlockingPreflightFailure()
      && !this.studySetupError();
  }

  studySetupError(): string {
    return studySetupError({ ...this.state.setup(), duration_s: this.selectedDuration });
  }

  protected setParticipantRosterValidity(valid: boolean): void {
    this.participantRosterValid = valid;
    if (!valid) this.cancelStartIntent();
  }

  protected checkPasses(check: PreflightCheck): boolean {
    return ['good', 'pass', 'ready', 'ok'].includes(normalizePreflightStatus(check));
  }

  // Placement zones mirror the firmware's distance-confidence bands
  // (optimal 40–100 cm, good ≤140 cm, acceptable ≤180 cm) and Seeed's
  // ≤1.5 m chest-height guidance for the MR60BHA2.
  setSessionFilter(filter: 'all' | 'pass' | 'warn' | 'fail' | 'tagged') {
    this.sessionFilter.set(filter);
    this.state.triggerHaptic('tap');
  }

  getFilteredSessions(): SessionRecord[] {
    return this.filteredSessions();
  }

  getGroupedSessions(): { dateLabel: string; items: SessionRecord[] }[] {
    return this.groupedSessions().map(group => ({
      dateLabel: group.dateLabel,
      items: group.items.map(entry => entry.session)
    }));
  }

  sessionStartTimeLabel(session: SessionRecord): string {
    const startedMs = sessionStartTimestampMs(session);
    return startedMs ? new Date(startedMs).toLocaleTimeString(undefined, { hour: 'numeric', minute: '2-digit' }) : '--';
  }

  sessionSubjectLabel(session: SessionRecord): string {
    return String(
      session.subject_label ||
      session.subject ||
      session['subject_profile_label'] ||
      session['subject_profile_id'] ||
      '--'
    );
  }

  sessionDuration(session: SessionRecord): string {
    const s = session.duration_s || 0;
    if (s <= 0) return '0s';
    const mins = Math.floor(s / 60);
    const secs = s % 60;
    return mins > 0 ? `${mins}m ${secs}s` : `${secs}s`;
  }

  private sparklineCache: Record<string, number[]> = {};

  private scheduleSessionSparklines(): void {
    if (this.sparklineQueueTimer) clearTimeout(this.sparklineQueueTimer);
    this.sparklineQueueTimer = setTimeout(() => {
      this.sparklineQueueTimer = null;
      this.renderScheduler.request(
        this.sparklineRenderOwner,
        () => void this.drawAllSparklines(),
        () => Array.from(document.querySelectorAll<HTMLCanvasElement>('canvas.session-micro-sparkline'))
          .some(canvas => this.renderScheduler.canvasVisible(canvas)),
        150
      );
    }, 150);
  }

  async drawAllSparklines(): Promise<void> {
    if (typeof document === 'undefined' || this.destroyed) return;
    const canvases = document.querySelectorAll('canvas.session-micro-sparkline') as NodeListOf<HTMLCanvasElement>;
    if (!canvases.length) return;

    const seq = ++this.sparklineRunSeq;
    for (const canvas of Array.from(canvases)) {
      if (this.destroyed || seq !== this.sparklineRunSeq || !canvas.isConnected) return;
      const sessionId = canvas.getAttribute('data-session-id');
      if (!sessionId) continue;

      let points = this.sparklineCache[sessionId];
      if (!points) {
        try {
          const response = await this.api.request<SessionDataPayload>(`/api/sessions/${encodeURIComponent(sessionId)}/data?points=20`);
          if (this.destroyed || seq !== this.sparklineRunSeq || !canvas.isConnected) return;
          const rows = response.rows || [];
          points = rows.map(r => Number(r['reported_hr'])).filter(Number.isFinite);
          this.sparklineCache[sessionId] = points;
        } catch (_) {
          if (this.destroyed || seq !== this.sparklineRunSeq || !canvas.isConnected) return;
          points = [];
        }
      }

      this.drawMicroSparkline(canvas, points);
    }
  }

  private drawMicroSparkline(canvas: HTMLCanvasElement, points: number[]): void {
    const w = 60;
    const h = 24;
    const dpr = window.devicePixelRatio || 1;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    canvas.style.width = `${w}px`;
    canvas.style.height = `${h}px`;

    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    ctx.resetTransform();
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, w, h);

    const readToken = (token: string, fallback: string): string =>
      this.themeTokens
        ? this.themeTokens.getToken(token, fallback)
        : (getComputedStyle(document.documentElement).getPropertyValue(token).trim() || fallback);
    const emptyStroke = readToken('--md-sys-color-outline-variant', '#d3dfec');
    const hrStroke = readToken('--rv-hr', '') || readToken('--rv-brand', '#b62e63');

    if (points.length < 2) {
      // Draw a light dashed line signifying empty/no-data state truthfully
      ctx.strokeStyle = emptyStroke;
      ctx.lineWidth = 1.2;
      ctx.setLineDash([2, 2]);
      ctx.beginPath();
      ctx.moveTo(4, h / 2);
      ctx.lineTo(w - 4, h / 2);
      ctx.stroke();
      ctx.setLineDash([]);
      return;
    }

    const minV = Math.min(...points);
    const maxV = Math.max(...points);
    const diff = Math.max(1, maxV - minV);
    const padY = 2;
    const plotH = Math.max(1, h - padY * 2);

    ctx.beginPath();
    ctx.lineWidth = 1.5;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.strokeStyle = hrStroke;

    points.forEach((val, idx) => {
      const x = (idx / (points.length - 1)) * w;
      const y = h - padY - ((val - minV) / diff) * plotH;
      if (idx === 0) {
        ctx.moveTo(x, y);
      } else {
        ctx.lineTo(x, y);
      }
    });
    ctx.stroke();
  }

  sessionVerdict(session: SessionRecord): string {
    if (typeof session.verdict === 'string') return session.verdict;
    if (session.verdict && typeof session.verdict === 'object') {
      return String(
        session.verdict['outcome'] ||
        session.verdict['verdict'] ||
        session.verdict['status'] ||
        '--'
      );
    }
    return '--';
  }

  startSession(): Promise<void> {
    if (this.startInFlight) return this.startInFlight;
    const pending = this.performStartSession();
    this.startInFlight = pending.finally(() => {
      this.startInFlight = null;
    });
    return this.startInFlight;
  }

  private async performStartSession(): Promise<void> {
    if (this.customMinutesEditing) {
      this.commitCustomDurationMinutes();
    }
    this.state.triggerHaptic('sessionStart');
    if (!this.participantRosterValid) {
      this.cancelStartIntent();
      this.snackBar.open(
        'Start blocked: refresh the participant roster and select an active coded participant.',
        'Dismiss',
        { duration: 7000 }
      );
      this.state.triggerHaptic('reject');
      return;
    }
    const setupError = this.studySetupError();
    if (setupError) {
      this.cancelStartIntent();
      this.snackBar.open(`Start blocked: ${setupError}`, 'Dismiss', { duration: 7000 });
      this.state.triggerHaptic('reject');
      return;
    }
    this.isStartingSession.set(true);
    const payloadFingerprint = this.sessionStartPayloadFingerprint();
    if (!this.startIntent || this.startIntent.payloadFingerprint !== payloadFingerprint) {
      this.startIntent = {
        idempotencyKey: createSessionStartIdempotencyKey(),
        payloadFingerprint
      };
    }
    const intent = this.startIntent;
    const payload = this.captureSessionStartPayload(intent.idempotencyKey);
    let postAttempted = false;
    try {
      const preflightReady = await this.runPreflight();
      if (payloadFingerprint !== this.sessionStartPayloadFingerprint()) {
        this.cancelStartIntent();
        this.snackBar.open('Start cancelled: setup changed while preflight was running. Review the current settings and try again.', 'Dismiss', { duration: 7000 });
        this.state.triggerHaptic('reject');
        return;
      }
      if (!preflightReady || !this.canStartWithoutCompatibility()) {
        this.cancelStartIntent();
        this.snackBar.open('Start blocked: resolve failed preflight checks first.', 'Dismiss', { duration: 7000 });
        return;
      }

      const compatibility = await this.compatibility.refresh(this.state.ctlStatus());
      if (compatibility.blocksStart) {
        this.cancelStartIntent();
        const actions = compatibility.guidance.join(' ');
        this.snackBar.open(`Start blocked: ${compatibility.message} ${actions}`, 'Dismiss', { duration: 12000 });
        this.state.triggerHaptic('reject');
        return;
      }
      if (compatibility.state === 'unverified') {
        this.snackBar.open(
          'Compatibility is unverified. Operational capture is allowed, but exclude this legacy session from confirmatory analysis.',
          'Dismiss',
          { duration: 9000 }
        );
        this.state.triggerHaptic('warn');
      }

      postAttempted = true;
      const r = await this.api.request<SessionRecord>('/api/session/start', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });

      if (r && r.session_id) {
        this.cancelStartIntent();
        this.state.currentSessionId.set(r.session_id);
        this.state.sessionActive.set(true);
        this.state.ctlOn.set(true);
        this.audio.speakAlert('Session started. Please sit still.', 'ok', true);
        this.router.navigate(['/live']);
      } else {
        throw new Error('Trainer response did not identify the session.');
      }
    } catch (error: unknown) {
      const message = error instanceof Error ? error.message : String(error);
      const definitiveHttpRejection = error instanceof ApiRequestError && error.status >= 400;
      if (!postAttempted || definitiveHttpRejection) this.cancelStartIntent();
      const retryGuidance = postAttempted && !definitiveHttpRejection
        ? ' Retry Start to safely resume the same request; repeated commands will use the same idempotency key.'
        : '';
      this.snackBar.open(`Could not start session: ${message}.${retryGuidance}`, 'Dismiss', { duration: 9000 });
      this.state.triggerHaptic('reject');
    } finally {
      this.isStartingSession.set(false);
    }
  }

  private cancelStartIntent(): void {
    this.startIntent = null;
  }

  private sessionStartPayloadFingerprint(): string {
    return JSON.stringify(this.captureSessionStartPayload(''));
  }

  private capturePreflightSetup(): PreflightSetup {
    const setup = this.state.setup();
    return {
      radar_port: setup.radar_port,
      ble_address: setup.ble_address
    };
  }

  private currentPreflightFingerprint(): string {
    return preflightSetupFingerprint(this.state.setup());
  }

  private captureSessionStartPayload(idempotencyKey: string): SessionStartPayload {
    const setup = this.state.setup();
    // A capture is model-neutral until Model Lab has attached a verified
    // bundle.  This also prevents an older persisted selector value from
    // silently changing the provenance of a new participant session.
    const modelBundle = String(setup.model_bundle || '').trim();
    const modelFamily = modelBundle ? (setup.model_family || 'none') : 'none';
    return {
      idempotency_key: idempotencyKey,
      duration_s: this.selectedDuration,
      radar_port: setup.radar_port,
      ble_address: setup.ble_address,
      subject_label: setup.subject_label,
      operator_label: setup.operator_label,
      station_label: setup.station_label,
      subject_profile_id: setup.subject_profile_id,
      participant_id: setup.participant_id,
      trial_id: studyTrialId(setup),
      study_mode: setup.study_mode,
      study_classification: setup.study_mode,
      condition_id: setup.condition_id,
      distance_m: setup.distance_m,
      barrier_type: setup.barrier_type,
      trial_number: setup.trial_number,
      planned_duration_s: this.selectedDuration,
      model_family: modelFamily,
      model_bundle: modelBundle || undefined,
      ble_profile: setup.ble_profile,
      skip_countdown: setup.skip_countdown,
      client_handshake: this.compatibility.handshake(),
      advanced: { notify_char: setup.notify_char }
    };
  }

  reviewSession(sessionId: string) {
    this.state.currentSessionId.set(sessionId);
    this.router.navigate(['/report']);
    this.state.triggerHaptic('tap');
  }

  // --- Premium Canvas Drawing Animations ---
  private requestCanvasDraw(): void {
    if (!this.viewReady) return;
    this.renderScheduler.request(
      this,
      () => {
        this.animateRadarCanvas();
        this.animateTrendCanvas();
      },
      () => [this.radarCanvas, this.trendCanvas]
        .some(ref => this.renderScheduler.canvasVisible(ref?.nativeElement)),
      100
    );
  }

  private animateRadarCanvas() {
    const ctx = this.canvasCtx;
    const el = this.radarCanvas?.nativeElement;
    if (!ctx || !el) return;

    const w = el.clientWidth;
    const h = el.clientHeight;
    if (w <= 0 || h <= 0) return;

    const cx = w / 2;
    const cy = h / 2;
    const radius = Math.min(cx, cy) - 24;
    if (radius <= 0) return;

    // Support high-DPI scaling
    const dpr = window.devicePixelRatio || 1;
    if (el.width !== w * dpr || el.height !== h * dpr) {
      el.width = w * dpr;
      el.height = h * dpr;
    }
    ctx.resetTransform();
    ctx.scale(dpr, dpr);

    ctx.clearRect(0, 0, w, h);

    // Theme-aware clinical palette read at draw time so light/dark/night/hc
    // and palette switches all render legibly without stark hardcoded black.
    const readToken = (token: string, fallback: string): string =>
      this.themeTokens
        ? this.themeTokens.getToken(token, fallback)
        : (getComputedStyle(document.documentElement).getPropertyValue(token).trim() || fallback);
    const isHc = document.documentElement.getAttribute('data-theme') === 'hc';
    const canvasBg = readToken('--md-sys-color-surface-container-low', isHc ? '#000000' : '#f4f8fd');
    const outline = readToken('--md-sys-color-outline-variant', isHc ? '#ffffff' : '#d3dfec');
    const signal = readToken('--rv-signal', '') || readToken('--md-sys-color-tertiary', isHc ? '#ffffff' : '#00697d');
    const hrColor = readToken('--rv-hr', isHc ? '#ffffff' : '#b62e63');
    const rrColor = readToken('--rv-rr', isHc ? '#ffffff' : '#0e7c72');
    const mutedText = readToken('--rv-muted', '') || readToken('--md-sys-color-on-surface-variant', isHc ? '#ffffff' : '#4d5e74');
    const onSurface = readToken('--md-sys-color-on-surface', isHc ? '#ffffff' : '#16212e');
    const monoFont = readToken('--rvt-mono-font', 'monospace');
    const uiFont = readToken('--rvt-ui-font', 'sans-serif');

    const outlineRgb = this.parseColorToRgb(outline, { r: 211, g: 223, b: 236 });
    const signalRgb = this.parseColorToRgb(signal, { r: 0, g: 105, b: 125 });
    const hrRgb = this.parseColorToRgb(hrColor, { r: 182, g: 46, b: 99 });
    const rrRgb = this.parseColorToRgb(rrColor, { r: 14, g: 124, b: 114 });

    ctx.fillStyle = canvasBg;
    ctx.fillRect(0, 0, w, h);

    // Subtle concentric range rings + crosshairs.
    ctx.strokeStyle = isHc ? 'rgba(255, 255, 255, 0.45)' : `rgba(${outlineRgb}, 0.9)`;
    ctx.lineWidth = 1;
    for (const r of [radius, radius * 0.66, radius * 0.33]) {
      ctx.beginPath();
      ctx.arc(cx, cy, r, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.beginPath();
    ctx.moveTo(cx - radius, cy);
    ctx.lineTo(cx + radius, cy);
    ctx.moveTo(cx, cy - radius);
    ctx.lineTo(cx, cy + radius);
    ctx.stroke();

    // Dynamic wave ripples + target blip from telemetry heartbeat/breathing.
    const payload = this.state.lastPayload();
    const hasData = payload && payload.radar && payload.radar.human;

    const angle = (Date.now() / 1500) % (Math.PI * 2);
    if (hasData) {
      // Rotating sweep sector + leading edge when a subject is active.
      ctx.save();
      ctx.translate(cx, cy);
      ctx.rotate(angle);
      const conic = typeof ctx.createConicGradient === 'function' ? ctx.createConicGradient(0, 0, 0) : null;
      if (conic) {
        conic.addColorStop(0, `rgba(${signalRgb}, ${isHc ? 0.2 : 0.22})`);
        conic.addColorStop(0.14, `rgba(${signalRgb}, 0)`);
        conic.addColorStop(1, `rgba(${signalRgb}, 0)`);
        ctx.fillStyle = conic;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.arc(0, 0, radius, 0, Math.PI * 0.55);
        ctx.closePath();
        ctx.fill();
      }
      ctx.strokeStyle = `rgba(${signalRgb}, ${isHc ? 0.9 : 0.65})`;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(radius, 0);
      ctx.stroke();
      ctx.restore();

      const reportedHr = payload.radar.reported_hr || 70;
      const reportedRr = payload.radar.reported_rr || 15;
      const range = payload.radar.distance_cm || 50;

      const hrSpeed = (Date.now() / (60000 / reportedHr)) % 1;
      const hrPulseRadius = radius * 0.33 + (radius * 0.33) * Math.sin(hrSpeed * Math.PI);
      ctx.fillStyle = `rgba(${hrRgb}, 0.14)`;
      ctx.beginPath();
      ctx.arc(cx, cy, hrPulseRadius, 0, Math.PI * 2);
      ctx.fill();

      const rrSpeed = (Date.now() / (60000 / reportedRr)) % 1;
      const rrPulseRadius = radius * 0.66 + (radius * 0.25) * Math.sin(rrSpeed * Math.PI);
      ctx.strokeStyle = `rgba(${rrRgb}, 0.45)`;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(cx, cy, rrPulseRadius, 0, Math.PI * 2);
      ctx.stroke();

      // Target blip positioned by range (clamped) along the sweep heading.
      const norm = Math.max(0.12, Math.min(1, range / 210));
      const bx = cx + radius * norm * Math.cos(angle);
      const by = cy + radius * norm * Math.sin(angle);
      ctx.save();
      ctx.fillStyle = signal;
      ctx.beginPath();
      ctx.arc(bx, by, 4, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = onSurface;
      ctx.lineWidth = 1.25;
      ctx.beginPath();
      ctx.arc(bx, by, 6.5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.restore();

      ctx.fillStyle = mutedText;
      ctx.font = `600 10px ${monoFont}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(`Target ${Math.round(range)} cm`, cx, cy + radius + 12);
    } else {
      const idleLabel = 'Searching for subject...';
      ctx.font = `500 12px ${uiFont}`;
      const metrics = ctx.measureText(idleLabel);
      const chipW = metrics.width + 18;
      const chipH = 26;
      ctx.fillStyle = canvasBg;
      ctx.fillRect(cx - chipW / 2, cy - chipH / 2, chipW, chipH);
      ctx.fillStyle = isHc ? onSurface : mutedText;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(idleLabel, cx, cy);
    }
  }

  private animateTrendCanvas() {
    const ctx = this.trendCtx;
    const el = this.trendCanvas?.nativeElement;
    if (!ctx || !el) return;

    const w = el.clientWidth;
    const h = el.clientHeight;
    if (w <= 0 || h <= 0) return;

    const dpr = window.devicePixelRatio || 1;
    if (el.width !== w * dpr || el.height !== h * dpr) {
      el.width = w * dpr;
      el.height = h * dpr;
    }
    ctx.resetTransform();
    ctx.scale(dpr, dpr);

    ctx.clearRect(0, 0, w, h);

    const spark = this.state.spark();
    const hrs = spark.hr;
    const rrs = spark.rr;

    const readToken = (token: string, fallback: string): string =>
      this.themeTokens
        ? this.themeTokens.getToken(token, fallback)
        : (getComputedStyle(document.documentElement).getPropertyValue(token).trim() || fallback);
    const isHc = document.documentElement.getAttribute('data-theme') === 'hc';
    const hrColor = readToken('--rv-hr', isHc ? '#ffffff' : '#b62e63');
    const rrColor = readToken('--rv-rr', isHc ? '#ffffff' : '#0e7c72');
    const outlineColor = readToken('--md-sys-color-outline-variant', '#d3dfec');
    const mutedText = readToken('--rv-muted', '') || readToken('--md-sys-color-on-surface-variant', '#4d5e74');
    const uiFont = readToken('--rvt-ui-font', 'Inter, sans-serif');

    const hrRGB = this.parseColorToRgb(hrColor, { r: 182, g: 46, b: 99 });
    const rrRGB = this.parseColorToRgb(rrColor, { r: 14, g: 124, b: 114 });

    if (!hrs.length) {
      ctx.fillStyle = mutedText;
      ctx.font = `11px ${uiFont}`;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('Awaiting trend data...', w / 2, h / 2);
      return;
    }

    // Draw gridlines
    ctx.strokeStyle = outlineColor;
    ctx.lineWidth = 1;
    for (let i = 0; i <= 2; i++) {
      const y = 8 + (h - 16) * i / 2;
      ctx.beginPath();
      ctx.moveTo(8, y);
      ctx.lineTo(w - 8, y);
      ctx.stroke();
    }

    const maxItems = 20;
    const pad = 12;
    const plotWidth = w - pad * 2;
    const plotHeight = h - pad * 2;
    if (plotWidth <= 0 || plotHeight <= 0) return;

    const drawLine = (data: number[], color: string, minVal: number, maxVal: number, dashed = false) => {
      const count = data.length;
      if (count < 2) return;

      const diff = Math.max(1, maxVal - minVal);

      ctx.strokeStyle = color;
      ctx.lineWidth = 2.25;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      ctx.setLineDash(dashed ? [4, 3] : []);
      ctx.beginPath();
      let started = false;

      for (let i = 0; i < count; i++) {
        const val = data[i];
        if (!Number.isFinite(val)) {
          started = false;
          continue;
        }
        const x = pad + (i / (maxItems - 1)) * plotWidth;
        const y = pad + plotHeight - ((val - minVal) / diff) * plotHeight;
        if (!started) {
          ctx.moveTo(x, y);
          started = true;
        } else {
          ctx.lineTo(x, y);
        }
      }
      ctx.stroke();
      ctx.setLineDash([]);
    };

    // Plot HR with --rv-hr (40..160 bpm) and RR with --rv-rr (5..35 br/min) to match legend.
    drawLine(hrs, `rgba(${hrRGB}, 0.92)`, 40, 160, false);
    drawLine(rrs, `rgba(${rrRGB}, 0.92)`, 5, 35, isHc);
  }

  private parseColorToRgb(color: string, fallback: { r: number; g: number; b: number }): string {
    const value = color.trim();
    if (value.startsWith('rgb')) {
      const matches = value.match(/\d+/g);
      if (matches && matches.length >= 3) {
        return `${matches[0]}, ${matches[1]}, ${matches[2]}`;
      }
    }
    let hex = value.replace('#', '');
    if (hex.length === 3) {
      hex = hex.split('').map(channel => channel + channel).join('');
    }
    const numeric = parseInt(hex, 16);
    if (Number.isNaN(numeric)) return `${fallback.r}, ${fallback.g}, ${fallback.b}`;
    return `${(numeric >> 16) & 255}, ${(numeric >> 8) & 255}, ${numeric & 255}`;
  }
}

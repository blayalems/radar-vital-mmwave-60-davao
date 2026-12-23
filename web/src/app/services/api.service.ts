import { Injectable, inject, signal } from '@angular/core';
import { HttpClient, HttpHeaders } from '@angular/common/http';
import { Observable } from 'rxjs';
import {
  BackendDefaults,
  BleScanDevice,
  CompletionMatrix,
  ControlStatus,
  ParticipantProfile,
  ParticipantProfilesResponse,
  ParticipantStatus,
  ParticipantStatusResponse,
  PreflightCheck,
  ProtocolAttemptInput,
  ProtocolAttemptResponse,
  SessionBufferResponse,
  SessionDataPayload,
  SessionDeleteResponse,
  SessionListResponse,
  SessionNotesPayload,
  SessionPredictionResponse,
  SessionRecord,
  SessionSignoff,
  SessionTagsResponse,
  SessionTrainingStatus,
  SerialPortRecord,
  ReferenceObservationInput,
  RrAdjudicationInput,
  StudyAnalysisRequest,
  StudyAnalysisJobsResponse,
  StudyAnalysisResponse,
  StudyObjectiveExportResponse,
  StudyObjectiveReport,
  SubjectProfileRecord,
  StudyProtocol,
  StudyProtocolResponse,
  StudyReferencesResponse,
  StudyScheduleResponse,
  StudyObjectivesResponse,
  StudyReadinessResponse,
  TrainerVersionResponse
} from '../models/rvt.models';
import { StateService } from './state.service';
import { SourceModeService } from './source-mode.service';
import { SandboxApiService } from './sandbox-api.service';
import { API_BASE_KEY, SERVER_URL_KEY, TOKEN_KEY, OPERATOR_TOKEN_KEY } from './rvt-storage-keys';
import {
  isTrustedTrainerApiTarget,
  normalizeHttpOrigin,
  resolveTrainerRequestTarget
} from './api-target-policy';
import { clientReleaseHandshake } from './release-contract';
import { sessionApiPath } from './backend-api.contract';

interface NativeHttpPlugin {
  request(options: {
    url: string;
    method: string;
    headers: Record<string, string>;
    data?: BodyInit | null;
    responseType?: 'json' | 'text' | 'blob' | 'arraybuffer';
  }): Promise<{ status?: number; data?: unknown; headers?: Record<string, string> }>;
}

interface CapacitorBridge {
  isNativePlatform?(): boolean;
  Plugins?: { CapacitorHttp?: NativeHttpPlugin; Http?: NativeHttpPlugin };
}

interface TauriBridge {
  core?: {
    invoke<T>(command: string, args?: Record<string, unknown>): Promise<T>;
  };
}

export class ApiRequestError extends Error {
  constructor(message: string, readonly status: number, readonly code?: string) {
    super(message);
    this.name = 'ApiRequestError';
  }
}

@Injectable({
  providedIn: 'root'
})
export class ApiService {
  private state = inject(StateService);
  private sourceMode = inject(SourceModeService);
  private sandboxApi = inject(SandboxApiService);
  private http = inject(HttpClient);

  private readonly API_BASE_KEY = API_BASE_KEY;
  private readonly TOKEN_KEY = TOKEN_KEY;
  private readonly inFlightGets = new Map<string, Promise<unknown>>();
  private readonly coalescedGetPaths = new Set([
    '/api/status',
    '/api/defaults',
    '/api/version',
    '/api/study/protocol',
    '/api/study/objectives',
    '/api/subject-profiles'
  ]);
  private connectionAttempt = 0;
  private readonly initialization: Promise<void>;

  public readonly connectionLoading = signal(true);

  constructor() {
    this.initialization = this.initializeConnection();
  }

  whenInitialized(): Promise<void> {
    return this.initialization;
  }

  private async initializeConnection(): Promise<void> {
    this.connectionLoading.set(true);
    try {
      await this.consumePairPinFromUrl();
      await this.detectControlMode();
    } finally {
      this.connectionLoading.set(false);
    }
  }

  private withTimeout<T>(promise: Promise<T>, timeoutMs: number, message: string, onTimeout?: () => void): Promise<T> {
    let timeoutId: ReturnType<typeof setTimeout> | undefined;
    const timeoutPromise = new Promise<never>((_, reject) => {
      timeoutId = setTimeout(() => {
        try {
          onTimeout?.();
        } catch (_) {}
        reject(new Error(message));
      }, timeoutMs);
    });
    return Promise.race([promise, timeoutPromise]).finally(() => {
      if (timeoutId !== undefined) clearTimeout(timeoutId);
    });
  }

  private observableWithTimeout<T>(obs: Observable<T>, timeoutMs: number, message: string): Promise<T> {
    return new Promise<T>((resolve, reject) => {
      let settled = false;
      let timeoutId: ReturnType<typeof setTimeout> | undefined;
      const sub = obs.subscribe({
        next: value => {
          if (settled) return;
          settled = true;
          if (timeoutId !== undefined) clearTimeout(timeoutId);
          resolve(value);
        },
        error: err => {
          if (settled) return;
          settled = true;
          if (timeoutId !== undefined) clearTimeout(timeoutId);
          reject(err);
        },
        complete: () => {
          if (settled) return;
          settled = true;
          if (timeoutId !== undefined) clearTimeout(timeoutId);
          reject(new Error('HTTP response completed without a value'));
        }
      });
      if (!settled) {
        timeoutId = setTimeout(() => {
          if (settled) return;
          settled = true;
          sub.unsubscribe();
          reject(new Error(message));
        }, timeoutMs);
      }
    });
  }

  currentApiBase(): string {
    try {
      const storedBase = localStorage.getItem(this.API_BASE_KEY) || localStorage.getItem(SERVER_URL_KEY);
      return normalizeHttpOrigin(storedBase || '');
    } catch (_) {
      return '';
    }
  }

  setApiBase(value: string): string {
    const raw = String(value || '').trim().replace(/\/+$/, '');
    const normalized = normalizeHttpOrigin(raw);

    try {
      if (normalized) {
        localStorage.setItem(this.API_BASE_KEY, normalized);
        localStorage.setItem(SERVER_URL_KEY, normalized);
      } else {
        localStorage.removeItem(this.API_BASE_KEY);
        localStorage.removeItem(SERVER_URL_KEY);
      }
    } catch (_) {}
    return normalized;
  }

  pairToken(): string {
    try {
      return sessionStorage.getItem(this.TOKEN_KEY) || '';
    } catch (_) {
      return '';
    }
  }

  operatorToken(): string {
    try {
      return sessionStorage.getItem(OPERATOR_TOKEN_KEY) || '';
    } catch (_) {
      return '';
    }
  }

  authToken(): string {
    return this.operatorToken() || this.pairToken();
  }

  setPairToken(value: string): void {
    const token = value.trim();
    try {
      if (token) sessionStorage.setItem(this.TOKEN_KEY, token);
      else sessionStorage.removeItem(this.TOKEN_KEY);
    } catch (_) {}
  }

  hasPairToken(): boolean {
    return this.pairToken().length > 0;
  }

  async exchangePairPin(pin: string): Promise<void> {
    const cleanPin = String(pin || '').trim();
    if (!/^\d{6}$/.test(cleanPin)) {
      throw new Error('Enter the six-digit pairing PIN.');
    }
    const payload = await this.withTimeout(
      this.request<{ token?: string }>('/api/auth/exchange', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ pin: cleanPin })
      }, true),
      4000,
      'Pairing exchange timeout'
    );
    if (!payload.token) throw new Error('Trainer did not return a pairing token.');
    this.setPairToken(payload.token);
    await this.setTauriPairedOrigin();
  }

  private async consumePairPinFromUrl(): Promise<void> {
    const url = new URL(window.location.href);
    const pin = url.searchParams.get('pair');
    if (!pin) return;
    try {
      await this.exchangePairPin(pin);
    } catch (error: unknown) {
      this.state.pushAlert(error instanceof Error ? error.message : 'Pairing failed.', 'critical', 'pairing');
    } finally {
      url.searchParams.delete('pair');
      history.replaceState(history.state, '', `${url.pathname}${url.search}${url.hash}`);
    }
  }

  async request<T = unknown>(path: string, init?: RequestInit, bypassSandbox = false, timeoutMs = 10000): Promise<T> {
    if (this.sourceMode.shouldUseSandboxApi(path, bypassSandbox)) {
      return this.sandboxApi.request(path, init) as T;
    }

    const base = this.currentApiBase();
    const target = resolveTrainerRequestTarget(path, base);
    const trustedTarget = isTrustedTrainerApiTarget(path, base);
    const method = String(init?.method || 'GET').toUpperCase();

    const pathname = path.split('?', 1)[0];
    const tok = this.authToken();
    const canCoalesce = method === 'GET' && !init?.body && !init?.signal && this.coalescedGetPaths.has(pathname);
    const coalesceKey = canCoalesce ? `${target}|${trustedTarget ? tok : ''}|${bypassSandbox ? '1' : '0'}` : '';
    if (canCoalesce) {
      const inFlight = this.inFlightGets.get(coalesceKey);
      if (inFlight) return inFlight as Promise<T>;
    }

    const execute = async (): Promise<T> => {
      const cap = (window as Window & { Capacitor?: CapacitorBridge }).Capacitor;
      const nativeHttp = cap?.Plugins?.CapacitorHttp || cap?.Plugins?.Http;
      if (cap?.isNativePlatform?.() && nativeHttp?.request) {
        try {
          const headers = new Headers(init?.headers || {});
          if (trustedTarget && tok && !headers.get('X-RVT-Auth')) {
            headers.set('X-RVT-Auth', tok);
          } else if (!trustedTarget) {
            headers.delete('X-RVT-Auth');
            headers.delete('Authorization');
          }
          const headerObj: Record<string, string> = {};
          headers.forEach((v, k) => { headerObj[k] = v; });

          const resp = await this.withTimeout(nativeHttp.request({
            url: target,
            method,
            headers: headerObj,
            data: init?.body
          }), timeoutMs, 'Request timeout');

          const status = Number(resp.status || 0);
          const data = resp.data;
          if (status < 200 || status >= 300) {
            const details = this.errorDetails(data, `HTTP ${status}`);
            throw new ApiRequestError(details.message, status, details.code);
          }
          return (typeof data === 'string' ? JSON.parse(data || '{}') : data) as T;
        } catch (err) {
          console.warn('Native request failed', err);
          throw err;
        }
      }

      try {
        let httpHeaders = new HttpHeaders(init?.headers as any || {});
        if (trustedTarget && tok && !httpHeaders.get('X-RVT-Auth')) {
          httpHeaders = httpHeaders.set('X-RVT-Auth', tok);
        } else if (!trustedTarget) {
          httpHeaders = httpHeaders.delete('X-RVT-Auth').delete('Authorization');
        }
        const body = init?.body;
        const response = this.http.request<T>(method, target, {
          body,
          headers: httpHeaders,
          responseType: 'json',
          observe: 'body'
        });
        return await this.observableWithTimeout(response, timeoutMs, 'Request timeout');
      } catch (err: any) {
        if (err && typeof err === 'object' && 'status' in err) {
          const details = this.errorDetails(err.error, `HTTP ${err.status}`);
          throw new ApiRequestError(details.message, Number(err.status || 0), details.code);
        }
        throw new Error(err.message || 'HTTP Request failed');
      }
    };

    const promise = execute();
    if (canCoalesce) {
      this.inFlightGets.set(coalesceKey, promise);
      void promise.finally(() => {
        if (this.inFlightGets.get(coalesceKey) === promise) {
          this.inFlightGets.delete(coalesceKey);
        }
      }).catch(() => {});
    }
    return promise;
  }

  async download(path: string, filename: string): Promise<void> {
    if (this.sourceMode.shouldUseSandboxApi(path)) {
      const payload = this.sandboxApi.request(path);
      const content = typeof payload === 'string'
        ? payload
        : typeof (payload as { content?: unknown } | null)?.content === 'string'
          ? String((payload as { content: string }).content)
          : JSON.stringify(payload ?? {}, null, 2);
      const lower = path.toLowerCase();
      const mimeType = lower.endsWith('.csv')
        ? 'text/csv;charset=utf-8'
        : lower.includes('/report/export')
          ? 'text/html;charset=utf-8'
          : 'text/plain;charset=utf-8';
      this.downloadBlob(new Blob([content], { type: mimeType }), filename);
      return;
    }

    let base = this.currentApiBase();
    const tauri = (window as Window & { __TAURI__?: TauriBridge }).__TAURI__?.core;
    if (tauri?.invoke && !base && isTrustedTrainerApiTarget(path, '', { allowTauriLoopback: true })) {
      try {
        const status = await tauri.invoke<{ origin?: string; running?: boolean }>('native_trainer_status');
        if (status?.running !== false) {
          base = normalizeHttpOrigin(String(status?.origin || ''));
        }
      } catch (_) {}
    }

    const DOWNLOAD_TIMEOUT_MS = 30000;
    const target = resolveTrainerRequestTarget(path, base);
    const trustedTarget = isTrustedTrainerApiTarget(path, base, { allowTauriLoopback: Boolean(tauri?.invoke) });
    const headers = new Headers();
    const token = this.authToken();
    if (trustedTarget && token) {
      headers.set('X-RVT-Auth', token);
    }
    if (tauri?.invoke && base && trustedTarget) {
      const parsedTarget = new URL(target);
      const response = await this.withTimeout(
        tauri.invoke<{ status: number; body_base64: string; content_type: string }>('native_download', {
          request: {
            origin: parsedTarget.origin,
            path: parsedTarget.pathname + parsedTarget.search,
            method: 'GET',
            headers: Object.fromEntries(headers.entries()),
            body: null
          }
        }),
        DOWNLOAD_TIMEOUT_MS,
        'Download timeout'
      );
      if (response.status < 200 || response.status >= 300) throw new Error(`Download failed: HTTP ${response.status}`);
      const binary = atob(response.body_base64);
      const bytes = Uint8Array.from(binary, char => char.charCodeAt(0));
      this.downloadBlob(new Blob([bytes], { type: response.content_type || 'application/octet-stream' }), filename);
      return;
    }
    const cap = (window as Window & { Capacitor?: CapacitorBridge }).Capacitor;
    const nativeHttp = cap?.Plugins?.CapacitorHttp || cap?.Plugins?.Http;
    if (cap?.isNativePlatform?.() && nativeHttp?.request) {
      const headerObj: Record<string, string> = {};
      headers.forEach((v, k) => { headerObj[k] = v; });
      const resp = await this.withTimeout(
        nativeHttp.request({
          url: target,
          method: 'GET',
          headers: headerObj,
          responseType: 'blob'
        }),
        DOWNLOAD_TIMEOUT_MS,
        'Download timeout'
      );
      const status = Number(resp.status || 0);
      if (status < 200 || status >= 300) throw new Error(`Download failed: HTTP ${status}`);
      const respHeaders = resp.headers || {};
      const contentType =
        respHeaders['content-type'] ||
        respHeaders['Content-Type'] ||
        'application/octet-stream';
      this.downloadBlob(this.nativeDownloadToBlob(resp.data, contentType), filename);
      return;
    }
    const controller = typeof AbortController !== 'undefined' ? new AbortController() : null;
    const response = await this.withTimeout(
      fetch(target, { headers, cache: 'no-store', signal: controller?.signal }),
      DOWNLOAD_TIMEOUT_MS,
      'Download timeout',
      () => controller?.abort()
    );
    if (!response.ok) throw new Error(`Download failed: HTTP ${response.status}`);
    this.downloadBlob(await response.blob(), filename);
  }

  private nativeDownloadToBlob(data: unknown, contentType: string): Blob {
    if (data instanceof Blob) return data;
    if (data instanceof ArrayBuffer) return new Blob([data], { type: contentType });
    if (ArrayBuffer.isView(data)) {
      const copy = new Uint8Array(data.byteLength);
      copy.set(new Uint8Array(data.buffer, data.byteOffset, data.byteLength));
      return new Blob([copy.buffer], { type: contentType });
    }
    if (typeof data === 'string') {
      // CapacitorHttp (`responseType: 'blob'`) unconditionally calls readStreamAsBase64 on all
      // MIME types including text/csv and application/json; unwrap line breaks before atob decoding.
      const normalized = data.replace(/\s+/g, '');
      if (
        normalized.length > 0 &&
        normalized.length % 4 === 0 &&
        /^(?:[A-Za-z0-9+/]{4})*(?:[A-Za-z0-9+/]{2}==|[A-Za-z0-9+/]{3}=)?$/.test(normalized)
      ) {
        try {
          const binary = atob(normalized);
          const bytes = Uint8Array.from(binary, char => char.charCodeAt(0));
          return new Blob([bytes], { type: contentType });
        } catch (_) {}
      }
      return new Blob([data], { type: contentType });
    }
    return new Blob([JSON.stringify(data ?? '')], { type: contentType });
  }

  private downloadBlob(blob: Blob, filename: string): void {
    const href = URL.createObjectURL(blob);
    const anchor = document.createElement('a');
    anchor.href = href;
    anchor.download = filename;
    anchor.click();
    setTimeout(() => URL.revokeObjectURL(href), 1000);
  }

  async detectControlMode(): Promise<boolean> {
    const attempt = ++this.connectionAttempt;
    try {
      const r = await this.withTimeout(
        this.request<ControlStatus>('/api/status', undefined, true),
        10000,
        'Connection detection timeout'
      );
      if (attempt !== this.connectionAttempt) return false;

      this.sourceMode.applyTrainerStatus(r);
      return true;
    } catch (error: unknown) {
      if (attempt !== this.connectionAttempt) return false;
      const message = error instanceof Error ? error.message : 'Control API unavailable';
      if (error instanceof ApiRequestError) {
        if (error.status === 401) {
          this.sourceMode.markAuthenticationRequired();
          return false;
        }
        if (error.status === 403 || error.status === 429) {
          this.state.ctlOn.set(true);
          this.state.ctlStatus.set({
            ok: false,
            mode: 'live',
            reason: error.code || (error.status === 429 ? 'rate_limited' : 'forbidden'),
            error: message
          });
          this.connectionLoading.set(false);
          return false;
        }
      }
      if (
        message.includes('401') ||
        message.includes('Unauthorized') ||
        message.includes('unauthenticated') ||
        message.includes('Operator session') ||
        message.includes('session token') ||
        message.includes('LAN pair token') ||
        message.includes('pair token')
      ) {
        this.sourceMode.markAuthenticationRequired();
        return false;
      }
      this.enableSandboxControlMode(message);
      return false;
    }
  }

  async checkConnection(timeoutMs = 10000): Promise<boolean> {
    try {
      const response = await this.withTimeout(
        this.request<{ ok?: boolean }>('/api/health', undefined, true),
        timeoutMs,
        'Server health check timeout'
      );
      return response?.ok !== false;
    } catch (_) {
      return false;
    }
  }

  enableSandboxControlMode(reason: string): boolean {
    this.connectionAttempt++;
    if (!this.sourceMode.enterAutomaticDemo(reason)) {
      this.connectionLoading.set(false);
      return false;
    }
    this.sandboxApi.ensureSessions();
    this.connectionLoading.set(false);
    return true;
  }

  private errorDetails(body: unknown, fallback: string): { message: string; code?: string } {
    if (typeof body === 'object' && body !== null) {
      const payload = body as { error?: string | { code?: string; message?: string } };
      if (typeof payload.error === 'string') return { message: payload.error };
      if (payload.error?.message) {
        return { message: payload.error.message, code: payload.error.code };
      }
    }
    return { message: fallback };
  }

  async loadSessions(): Promise<SessionRecord[]> {
    const response = await this.request<SessionListResponse>('/api/sessions');
    const items = response.sessions || response.items || [];
    this.state.sessionItems.set(items);
    return items;
  }

  /** Typed discovery/readiness calls shared by Home, Settings, and Model Lab. */
  loadVersion(): Promise<TrainerVersionResponse> {
    return this.request<TrainerVersionResponse>('/api/version', undefined, true);
  }

  loadUpdateManifest(): Promise<Record<string, unknown>> {
    return this.request<Record<string, unknown>>('/api/update/manifest', undefined, true);
  }

  loadHelpSchema(): Promise<Record<string, unknown>> {
    return this.request<Record<string, unknown>>('/api/help/schema', undefined, true);
  }

  loadServerInfo(): Promise<Record<string, unknown>> {
    return this.request<Record<string, unknown>>('/api/server-info', undefined, true);
  }

  loadNativePairingInfo(format: 'text' | 'qr' = 'text'): Promise<Record<string, unknown>> {
    const query = format === 'qr' ? '?format=qr' : '';
    return this.request<Record<string, unknown>>(`/api/native-pairing-info${query}`, undefined, true);
  }

  loadDefaults(): Promise<BackendDefaults> {
    return this.request<BackendDefaults>('/api/defaults');
  }

  saveDefaults(defaults: Partial<BackendDefaults>): Promise<BackendDefaults> {
    return this.request<BackendDefaults>('/api/defaults', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(defaults)
    });
  }

  loadTrainerLog(): Promise<{ ok?: boolean; lines?: string[] }> {
    return this.request<{ ok?: boolean; lines?: string[] }>('/api/trainer/log');
  }

  loadSerialPorts(): Promise<{ ports?: SerialPortRecord[]; selected?: string }> {
    return this.request<{ ports?: SerialPortRecord[]; selected?: string }>('/api/serial/ports');
  }

  loadCurrentSession(): Promise<Record<string, unknown>> {
    return this.request<Record<string, unknown>>('/api/session/current');
  }

  loadSessionBuffer(seconds = 60): Promise<SessionBufferResponse> {
    const bounded = Math.max(1, Math.min(3600, Math.round(seconds)));
    return this.request<SessionBufferResponse>(`/api/session/buffer?seconds=${bounded}`);
  }

  loadParticipants(): Promise<ParticipantProfilesResponse> {
    return this.request<ParticipantProfilesResponse>('/api/participants');
  }

  createParticipant(payload: Record<string, unknown> = {}): Promise<{ participant: ParticipantProfile; profile?: ParticipantProfile }> {
    return this.request<{ participant: ParticipantProfile; profile?: ParticipantProfile }>('/api/participants', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
  }

  updateParticipantStatus(
    participantId: string,
    status: ParticipantStatus,
    audit: { actor?: string; reason?: string; consent_revision?: string } = {}
  ): Promise<ParticipantStatusResponse> {
    return this.request<ParticipantStatusResponse>(`/api/participants/${encodeURIComponent(participantId)}`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ status, ...audit })
    });
  }

  loadCompletionMatrix(): Promise<CompletionMatrix> {
    return this.request<CompletionMatrix>('/api/study/completion-matrix');
  }

  loadStudyObjectives(): Promise<StudyObjectivesResponse> {
    return this.request<StudyObjectivesResponse>('/api/study/objectives');
  }

  loadStudyReadiness(): Promise<StudyReadinessResponse> {
    return this.request<StudyReadinessResponse>('/api/study/readiness');
  }

  loadStudyProtocol(): Promise<StudyProtocolResponse> {
    return this.request<StudyProtocolResponse>('/api/study/protocol');
  }

  saveStudyProtocol(protocol: Partial<StudyProtocol>): Promise<StudyProtocolResponse> {
    return this.request<StudyProtocolResponse>('/api/study/protocol', {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(protocol)
    });
  }

  loadStudySchedule(participantId?: string): Promise<StudyScheduleResponse> {
    const query = participantId ? `?participant_id=${encodeURIComponent(participantId)}` : '';
    return this.request<StudyScheduleResponse>(`/api/study/schedule${query}`);
  }

  loadSessionReferences(sessionId: string): Promise<StudyReferencesResponse> {
    return this.request<StudyReferencesResponse>(sessionApiPath(sessionId, '/references'));
  }

  addSessionReference(sessionId: string, observation: ReferenceObservationInput): Promise<StudyReferencesResponse> {
    return this.request<StudyReferencesResponse>(sessionApiPath(sessionId, '/references'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(observation)
    });
  }

  adjudicateSessionRr(sessionId: string, adjudication: RrAdjudicationInput): Promise<StudyReferencesResponse> {
    return this.request<StudyReferencesResponse>(sessionApiPath(sessionId, '/references/rr-adjudication'), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(adjudication)
    });
  }

  startStudyAnalysis(input: StudyAnalysisRequest = {}): Promise<StudyAnalysisResponse> {
    return this.request<StudyAnalysisResponse>('/api/study/analysis', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(input)
    });
  }

  loadStudyAnalysis(jobId: string): Promise<StudyAnalysisResponse> {
    return this.request<StudyAnalysisResponse>(`/api/study/analysis/${encodeURIComponent(jobId)}`);
  }

  loadStudyAnalyses(limit = 20): Promise<StudyAnalysisJobsResponse> {
    const bounded = Math.max(1, Math.min(100, Math.round(limit)));
    return this.request<StudyAnalysisJobsResponse>(`/api/study/analysis?limit=${bounded}`);
  }

  cancelStudyAnalysis(jobId: string): Promise<StudyAnalysisResponse> {
    return this.request<StudyAnalysisResponse>(`/api/study/analysis/${encodeURIComponent(jobId)}`, { method: 'DELETE' });
  }

  loadObjectiveReport(objectiveId: string): Promise<StudyObjectiveReport> {
    return this.request<StudyObjectiveReport>(`/api/study/objectives/${encodeURIComponent(objectiveId)}/report`);
  }

  exportObjectiveSummary(objectiveId: string, format: 'latex' | 'csv' = 'latex'): Promise<StudyObjectiveExportResponse> {
    return this.request<StudyObjectiveExportResponse>(
      `/api/study/objectives/${encodeURIComponent(objectiveId)}/export?format=${encodeURIComponent(format)}`
    );
  }

  createProtocolAttempt(input: ProtocolAttemptInput): Promise<ProtocolAttemptResponse> {
    return this.request<ProtocolAttemptResponse>('/api/study/attempts', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(input)
    });
  }

  loadSessionSummary(sessionId: string): Promise<SessionRecord> {
    return this.request<SessionRecord>(sessionApiPath(sessionId, '/summary'));
  }

  loadSessionData(sessionId: string, points = 1000): Promise<SessionDataPayload> {
    const bounded = Math.max(1, Math.min(10000, Math.round(points)));
    return this.request<SessionDataPayload>(sessionApiPath(sessionId, `/data?points=${bounded}`));
  }

  loadSessionComparison(sessionId: string): Promise<{ selected?: SessionRecord | null; previous?: SessionRecord | null; best?: SessionRecord | null }> {
    return this.request<{ selected?: SessionRecord | null; previous?: SessionRecord | null; best?: SessionRecord | null }>(sessionApiPath(sessionId, '/compare'));
  }

  loadAnalysisStatus(sessionId: string): Promise<{ status?: string; progress_pct?: number; last_line?: string }> {
    return this.request<{ status?: string; progress_pct?: number; last_line?: string }>(sessionApiPath(sessionId, '/analyse/status'));
  }

  loadTrainingStatus(sessionId: string): Promise<SessionTrainingStatus> {
    return this.request<SessionTrainingStatus>(sessionApiPath(sessionId, '/training/status'));
  }

  loadPrediction(sessionId: string): Promise<SessionPredictionResponse> {
    return this.request<SessionPredictionResponse>(sessionApiPath(sessionId, '/predict'));
  }

  startAnalysis(sessionId: string): Promise<Record<string, unknown>> {
    return this.request<Record<string, unknown>>(sessionApiPath(sessionId, '/analyse'), { method: 'POST' });
  }

  updateSessionTags(sessionId: string, tags: string[]): Promise<SessionTagsResponse> {
    return this.request<SessionTagsResponse>(sessionApiPath(sessionId, '/tags'), {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ tags })
    });
  }

  deleteSession(sessionId: string): Promise<SessionDeleteResponse> {
    return this.request<SessionDeleteResponse>(sessionApiPath(sessionId, ''), { method: 'DELETE' });
  }

  /**
   * Build an authenticated EventSource target for either the live stream or a
   * recorded session stream.  The caller owns the EventSource lifecycle; this
   * keeps the two SSE routes available to the dashboard without duplicating
   * token and origin policy logic.
   */
  eventStreamUrl(path: '/api/session/events' | '/api/events/subscribe' | string, token = ''): string {
    const base = this.currentApiBase();
    const target = resolveTrainerRequestTarget(path, base);
    if (!isTrustedTrainerApiTarget(path, base)) {
      throw new Error('Refusing to create an event stream for an untrusted trainer target.');
    }
    const url = new URL(target, window.location.origin);
    if (token) url.searchParams.set('token', token);
    return url.toString();
  }

  liveSessionEventStreamUrl(token = ''): string {
    return this.eventStreamUrl('/api/session/events', token);
  }

  recordedSessionEventStreamUrl(sessionId: string, token = ''): string {
    return this.eventStreamUrl(sessionApiPath(sessionId, '/events'), token);
  }

  async startSession(idempotencyKey: string): Promise<{ session_id?: string }> {
    const stableIdempotencyKey = String(idempotencyKey || '').trim();
    if (!stableIdempotencyKey) {
      throw new Error('Session Start requires an idempotency key.');
    }
    const setup = this.state.setup();
    // Do not carry a stale model selector into capture provenance without an
    // explicitly attached bundle.  Model Lab owns model selection.
    const modelBundle = String(setup.model_bundle || '').trim();
    const modelFamily = modelBundle ? (setup.model_family || 'none') : 'none';
    const payload = {
      idempotency_key: stableIdempotencyKey,
      duration_s: setup.duration_s,
      radar_port: setup.radar_port,
      ble_address: setup.ble_address,
      subject_label: setup.subject_label,
      operator_label: setup.operator_label,
      station_label: setup.station_label,
      subject_profile_id: setup.subject_profile_id,
      participant_id: setup.participant_id,
      trial_id: `${setup.participant_id}-${setup.condition_id}-t${setup.trial_number}`,
      study_mode: setup.study_mode,
      study_classification: setup.study_mode,
      condition_id: setup.condition_id,
      distance_m: setup.distance_m,
      barrier_type: setup.barrier_type,
      trial_number: setup.trial_number,
      planned_duration_s: setup.duration_s,
      model_family: modelFamily,
      model_bundle: modelBundle || undefined,
      ble_profile: setup.ble_profile,
      skip_countdown: setup.skip_countdown,
      client_handshake: clientReleaseHandshake(),
      advanced: { notify_char: setup.notify_char }
    };
    const result = await this.request<{ session_id?: string }>('/api/session/start', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload)
    });
    this.state.sessionActive.set(true);
    this.state.currentSessionId.set(result.session_id || null);
    return result;
  }

  async stopSession(): Promise<SessionRecord> {
    const result = await this.request<SessionRecord>('/api/session/stop', { method: 'POST' });
    this.state.sessionActive.set(false);
    this.state.currentSessionId.set(null);
    await this.loadSessions().catch(() => []);
    return result;
  }

  async saveNotes(sessionId: string, notes: SessionNotesPayload): Promise<void> {
    await this.request(`/api/sessions/${encodeURIComponent(sessionId)}/notes`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(notes)
    });
  }

  async signoffSession(sessionId: string, signoff: SessionSignoff): Promise<void> {
    await this.request(`/api/sessions/${encodeURIComponent(sessionId)}/signoff`, {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(signoff)
    });
  }

  async scanBle(timeout_s = 4): Promise<BleScanDevice[]> {
    const res = await this.request<{ devices: BleScanDevice[] }>(`/api/ble/scan?timeout_s=${timeout_s}`);
    return res.devices || [];
  }

  async runPreflight(options: Record<string, unknown> = {}): Promise<PreflightCheck[]> {
    const params = new URLSearchParams();
    Object.entries(options).forEach(([key, value]) => {
      if (value === undefined || value === null || value === '') return;
      if (Array.isArray(value)) {
        if (value.length) params.set(key, value.join(','));
      } else {
        params.set(key, String(value));
      }
    });
    const query = params.toString();
    const res = await this.request<{ checks: PreflightCheck[] }>(`/api/preflight${query ? '?' + query : ''}`);
    return res.checks || [];
  }

  async loadSubjectProfiles(): Promise<Record<string, SubjectProfileRecord>> {
    const response = await this.request<{ profiles?: Record<string, SubjectProfileRecord> }>('/api/subject-profiles');
    return response.profiles || {};
  }

  async saveSubjectProfiles(profiles: Record<string, SubjectProfileRecord>): Promise<Record<string, SubjectProfileRecord>> {
    const response = await this.request<{ profiles?: Record<string, SubjectProfileRecord> }>('/api/subject-profiles', {
      method: 'PUT',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(profiles)
    });
    return response.profiles || {};
  }

  async setTauriPairedOrigin(): Promise<void> {
    const base = this.currentApiBase();
    const tauri = (window as Window & { __TAURI__?: TauriBridge }).__TAURI__?.core;
    if (!tauri?.invoke || !base) return;
    try {
      await tauri.invoke('native_set_paired_origin', { origin: base });
    } catch (_) {}
  }
}

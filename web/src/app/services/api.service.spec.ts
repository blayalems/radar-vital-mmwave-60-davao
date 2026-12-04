import { TestBed } from '@angular/core/testing';
import { provideHttpClient } from '@angular/common/http';
import { HttpTestingController, provideHttpClientTesting } from '@angular/common/http/testing';
import { ApiRequestError, ApiService } from './api.service';
import { StateService } from './state.service';
import { PersistenceService } from './persistence.service';
import { OPERATOR_TOKEN_KEY, SERVER_URL_KEY, TOKEN_KEY } from './rvt-storage-keys';

describe('ApiService', () => {
  let service: ApiService;
  let state: StateService;
  let mockPersistence: Partial<PersistenceService>;
  let httpMock: HttpTestingController;

  beforeEach(() => {
    localStorage.clear();
    sessionStorage.clear();
    delete (window as Window & { __TAURI__?: unknown }).__TAURI__;
    delete (window as Window & { Capacitor?: unknown }).Capacitor;
    mockPersistence = {
      quarantineLegacyLocalStorage: vi.fn().mockResolvedValue(undefined),
      get: vi.fn().mockResolvedValue(undefined),
      put: vi.fn().mockResolvedValue(undefined)
    };

    TestBed.configureTestingModule({
      providers: [
        provideHttpClient(),
        provideHttpClientTesting(),
        ApiService,
        StateService,
        { provide: PersistenceService, useValue: mockPersistence }
      ]
    });

    state = TestBed.inject(StateService);
    service = TestBed.inject(ApiService);
    httpMock = TestBed.inject(HttpTestingController);
  });

  afterEach(() => {
    for (const request of httpMock.match(() => true)) {
      request.flush({ ok: true, mode: 'sandbox' });
    }
    localStorage.clear();
    sessionStorage.clear();
    delete (window as Window & { __TAURI__?: unknown }).__TAURI__;
    delete (window as Window & { Capacitor?: unknown }).Capacitor;
    vi.unstubAllGlobals();
  });

  it('should be created', () => {
    expect(service).toBeTruthy();
  });

  it('should support sandbox fallback when trainer is unreachable', async () => {
    // Force sandbox mode
    service.enableSandboxControlMode('Connection timed out');
    expect(state.autoDemoActive()).toBe(true);
    expect(state.ctlStatus()?.mode).toBe('sandbox');
  });

  it('preserves a real active session when sandbox fallback is requested', () => {
    state.ctlStatus.set({ ok: true, mode: 'live' });
    state.sessionActive.set(true);
    state.currentSessionId.set('session-live-1');

    expect(service.enableSandboxControlMode('Connection timed out')).toBe(false);
    expect(state.autoDemoActive()).toBe(false);
    expect(state.sessionActive()).toBe(true);
    expect(state.currentSessionId()).toBe('session-live-1');
    expect(state.ctlStatus()).toMatchObject({
      ok: false,
      mode: 'live',
      reason: 'Connection timed out'
    });
  });

  it('never sandbox-routes Stop for a real active session', async () => {
    state.ctlStatus.set({ ok: true, mode: 'live' });
    // Defense in depth for stale UI code or restored preferences that bypass
    // the guarded source-mode setter.
    expect(state.trySetDemoMode(true)).toBe(true);
    state.sessionActive.set(true);
    state.currentSessionId.set('session-live-1');

    const pending = service.request<{ ok: boolean }>('/api/session/stop', { method: 'POST' });
    const request = httpMock.expectOne('/api/session/stop');
    expect(state.sessionActive()).toBe(true);
    request.flush({ ok: true });

    await expect(pending).resolves.toEqual({ ok: true });
  });

  it('should serve mock defaults in sandbox mode', async () => {
    service.enableSandboxControlMode('Sandbox mode');
    const defaults = await service.request<{ sandbox: boolean }>('/api/defaults');
    expect(defaults.sandbox).toBe(true);
  });

  it('should serve mock preflight checks in sandbox mode', async () => {
    service.enableSandboxControlMode('Sandbox mode');
    const preflight = await service.request<{ ok: boolean; checks: any[] }>('/api/preflight');
    expect(preflight.ok).toBe(true);
    expect(preflight.checks.length).toBeGreaterThan(0);
  });

  it('requires and forwards the caller-owned session Start idempotency key', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    await expect(service.startSession('')).rejects.toThrow('idempotency key');

    const pending = service.startSession('22222222-2222-4222-8222-222222222222');
    const request = httpMock.expectOne('/api/session/start');
    expect(request.request.method).toBe('POST');
    expect(JSON.parse(String(request.request.body))).toMatchObject({
      idempotency_key: '22222222-2222-4222-8222-222222222222'
    });
    request.flush({ session_id: 'session-idempotent' });

    await expect(pending).resolves.toEqual({ session_id: 'session-idempotent' });
  });

  it('exposes the manuscript objective, attempt, model, and session evidence routes', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    const participants = service.loadParticipants();
    httpMock.expectOne('/api/participants').flush({ participants: [] });
    await expect(participants).resolves.toMatchObject({ participants: [] });

    const matrix = service.loadCompletionMatrix();
    httpMock.expectOne('/api/study/completion-matrix').flush({ participant_count: 0, participants: {} });
    await expect(matrix).resolves.toMatchObject({ participant_count: 0 });

    const objectives = service.loadStudyObjectives();
    httpMock.expectOne('/api/study/objectives').flush({ schema_version: 'rvt-study-objectives-v16.6.5', objectives: [] });
    await expect(objectives).resolves.toMatchObject({ schema_version: 'rvt-study-objectives-v16.6.5' });

    const attempt = service.createProtocolAttempt({ attempt_type: 'no_subject', condition_id: 'd100_none', status: 'no_output' });
    const attemptRequest = httpMock.expectOne('/api/study/attempts');
    expect(attemptRequest.request.method).toBe('POST');
    attemptRequest.flush({ ok: true, attempt: { attempt_id: 'AT-1', attempt_type: 'no_subject', condition_id: 'd100_none', status: 'no_output' } });
    await expect(attempt).resolves.toMatchObject({ ok: true });

    const training = service.loadTrainingStatus('S-1');
    httpMock.expectOne('/api/sessions/S-1/training/status').flush({ session_id: 'S-1', status: 'complete' });
    await expect(training).resolves.toMatchObject({ session_id: 'S-1', status: 'complete' });

    const prediction = service.loadPrediction('S-1');
    httpMock.expectOne('/api/sessions/S-1/predict').flush({ ok: true, session_id: 'S-1' });
    await expect(prediction).resolves.toMatchObject({ ok: true, session_id: 'S-1' });
  });

  it('uses backend verbs for sign-off and tags', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    const signoff = service.signoffSession('S-1', {
      session_id: 'S-1', operator_name: 'Operator', initials: 'OP', validation_comment: 'checked'
    });
    const signoffRequest = httpMock.expectOne('/api/sessions/S-1/signoff');
    expect(signoffRequest.request.method).toBe('PUT');
    signoffRequest.flush({ ok: true });
    await expect(signoff).resolves.toBeUndefined();

    const tags = service.updateSessionTags('S-1', ['stable']);
    const tagRequest = httpMock.expectOne('/api/sessions/S-1/tags');
    expect(tagRequest.request.method).toBe('PUT');
    tagRequest.flush({ ok: true, session_id: 'S-1', tags: ['stable'] });
    await expect(tags).resolves.toMatchObject({ tags: ['stable'] });
  });

  it('binds the study protocol, schedule, references, analysis, and objective report routes', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    const protocol = service.loadStudyProtocol();
    httpMock.expectOne('/api/study/protocol').flush({ ok: true, protocol: { protocol_id: 'RVT-1', state: 'draft' } });
    await expect(protocol).resolves.toMatchObject({ protocol: { protocol_id: 'RVT-1' } });

    const savedProtocol = service.saveStudyProtocol({ protocol_id: 'RVT-1', protocol_version: '2', state: 'locked', conditions: [] });
    const protocolPut = httpMock.expectOne('/api/study/protocol');
    expect(protocolPut.request.method).toBe('PUT');
    protocolPut.flush({ ok: true, protocol: { protocol_id: 'RVT-1', state: 'locked' } });
    await expect(savedProtocol).resolves.toMatchObject({ protocol: { state: 'locked' } });

    const schedule = service.loadStudySchedule('P-001');
    httpMock.expectOne('/api/study/schedule?participant_id=P-001').flush({ ok: true, participant_id: 'P-001', entries: [] });
    await expect(schedule).resolves.toMatchObject({ participant_id: 'P-001' });

    const references = service.loadSessionReferences('S-1');
    httpMock.expectOne('/api/sessions/S-1/references').flush({ ok: true, session_id: 'S-1', references: [] });
    await expect(references).resolves.toMatchObject({ session_id: 'S-1' });

    const referencePost = service.addSessionReference('S-1', { kind: 'rr_observer', value: 15, unit: 'brpm' });
    const referenceRequest = httpMock.expectOne('/api/sessions/S-1/references');
    expect(referenceRequest.request.method).toBe('POST');
    referenceRequest.flush({ ok: true, session_id: 'S-1', references: [] });
    await expect(referencePost).resolves.toMatchObject({ session_id: 'S-1' });

    const adjudication = service.adjudicateSessionRr('S-1', { final_value: 15, rationale: 'Observers agree' });
    const adjudicationRequest = httpMock.expectOne('/api/sessions/S-1/references/rr-adjudication');
    expect(adjudicationRequest.request.method).toBe('POST');
    adjudicationRequest.flush({ ok: true, session_id: 'S-1', references: [] });
    await expect(adjudication).resolves.toMatchObject({ session_id: 'S-1' });

    const analysis = service.startStudyAnalysis({ objective_id: 'objective_1_rr', model_family: 'gbr' });
    const analysisRequest = httpMock.expectOne('/api/study/analysis');
    expect(analysisRequest.request.method).toBe('POST');
    analysisRequest.flush({ ok: true, job: { job_id: 'JOB-1', status: 'queued' } });
    await expect(analysis).resolves.toMatchObject({ job: { job_id: 'JOB-1' } });

    const jobs = service.loadStudyAnalyses(1);
    httpMock.expectOne('/api/study/analysis?limit=1').flush({ ok: true, jobs: [{ job_id: 'JOB-1', status: 'queued' }] });
    await expect(jobs).resolves.toMatchObject({ jobs: [{ job_id: 'JOB-1' }] });

    const status = service.loadStudyAnalysis('JOB-1');
    httpMock.expectOne('/api/study/analysis/JOB-1').flush({ ok: true, job: { job_id: 'JOB-1', status: 'completed' } });
    await expect(status).resolves.toMatchObject({ job: { status: 'completed' } });

    const cancelled = service.cancelStudyAnalysis('JOB-1');
    const cancelRequest = httpMock.expectOne('/api/study/analysis/JOB-1');
    expect(cancelRequest.request.method).toBe('DELETE');
    cancelRequest.flush({ ok: true, job: { job_id: 'JOB-1', status: 'cancelled' } });
    await expect(cancelled).resolves.toMatchObject({ job: { status: 'cancelled' } });

    const report = service.loadObjectiveReport('objective_1_rr');
    httpMock.expectOne('/api/study/objectives/objective_1_rr/report').flush({ ok: true, objective_id: 'objective_1_rr', status: 'inconclusive' });
    await expect(report).resolves.toMatchObject({ objective_id: 'objective_1_rr', status: 'inconclusive' });
  });

  it('preserves the HTTP status on definitive API rejections', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    const pending = service.request('/api/session/start', { method: 'POST' });
    const request = httpMock.expectOne('/api/session/start');
    request.flush(
      { error: { code: 'STUDY_ASSIGNMENT_REJECTED', message: 'Study assignment rejected' } },
      { status: 409, statusText: 'Conflict' }
    );

    const error = await pending.catch(candidate => candidate);
    expect(error).toBeInstanceOf(ApiRequestError);
    expect(error).toMatchObject({
      status: 409,
      code: 'STUDY_ASSIGNMENT_REJECTED',
      message: 'Study assignment rejected',
    });
  });

  it('should manage API base and store it in localStorage', () => {
    const base = 'http://192.168.1.100:8765';
    service.setApiBase(base);
    expect(service.currentApiBase()).toBe(base);

    service.setApiBase('');
    expect(service.currentApiBase()).toBe('');
  });

  it('should store and retrieve pair tokens', () => {
    const token = 'pairing-token-abc-123';
    service.setPairToken(token);
    expect(service.pairToken()).toBe(token);
    expect(service.hasPairToken()).toBe(true);

    service.setPairToken('');
    expect(service.pairToken()).toBe('');
    expect(service.hasPairToken()).toBe(false);
  });

  it('attaches the operator token to browser API requests', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token-123');

    const pending = service.request<{ ok: boolean }>('/api/status', undefined, true);
    const request = httpMock.expectOne('/api/status');
    expect(request.request.headers.get('X-RVT-Auth')).toBe('operator-token-123');
    request.flush({ ok: true });

    await expect(pending).resolves.toEqual({ ok: true });
  });

  it('attaches the operator token when only the legacy server URL key is stored', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    localStorage.setItem(SERVER_URL_KEY, 'http://127.0.0.1:8765');
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'legacy-url-token');

    const pending = service.request<{ ok: boolean }>('/api/status', undefined, true);
    const request = httpMock.expectOne('http://127.0.0.1:8765/api/status');
    expect(request.request.headers.get('X-RVT-Auth')).toBe('legacy-url-token');
    request.flush({ ok: true });

    await expect(pending).resolves.toEqual({ ok: true });
  });

  it('does not send trainer credentials to an untrusted absolute API URL', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'operator-token-private');

    const pending = service.request<{ ok: boolean }>('https://untrusted.example/api/status', {
      headers: {
        'X-RVT-Auth': 'caller-supplied-token',
        Authorization: 'Bearer caller-supplied-token'
      }
    }, true);
    const request = httpMock.expectOne('https://untrusted.example/api/status');
    expect(request.request.headers.has('X-RVT-Auth')).toBe(false);
    expect(request.request.headers.has('Authorization')).toBe(false);
    request.flush({ ok: true });

    await expect(pending).resolves.toEqual({ ok: true });
  });

  it('requires an exact configured origin before authenticating an absolute API URL', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    service.setApiBase('https://trainer.example');
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'exact-origin-token');

    const exactPending = service.request<{ ok: boolean }>(
      'https://trainer.example/api/status',
      undefined,
      true
    );
    const exactRequest = httpMock.expectOne('https://trainer.example/api/status');
    expect(exactRequest.request.headers.get('X-RVT-Auth')).toBe('exact-origin-token');
    exactRequest.flush({ ok: true });
    await expect(exactPending).resolves.toEqual({ ok: true });

    const lookalikePending = service.request<{ ok: boolean }>(
      'https://trainer.example.evil.test/api/status',
      undefined,
      true
    );
    const lookalikeRequest = httpMock.expectOne('https://trainer.example.evil.test/api/status');
    expect(lookalikeRequest.request.headers.has('X-RVT-Auth')).toBe(false);
    lookalikeRequest.flush({ ok: true });
    await expect(lookalikePending).resolves.toEqual({ ok: true });
  });

  it('does not send trainer credentials through native HTTP to an untrusted absolute URL', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'native-private-token');
    const nativeRequest = vi.fn().mockResolvedValue({ status: 200, data: { ok: true } });
    (window as Window & { Capacitor?: unknown }).Capacitor = {
      isNativePlatform: () => true,
      Plugins: { CapacitorHttp: { request: nativeRequest } }
    };

    await expect(service.request(
      'https://untrusted.example/api/status',
      { headers: { 'X-RVT-Auth': 'caller-token', Authorization: 'Bearer caller-token' } },
      true
    )).resolves.toEqual({ ok: true });

    expect(nativeRequest).toHaveBeenCalledOnce();
    expect(nativeRequest.mock.calls[0][0]).toMatchObject({
      url: 'https://untrusted.example/api/status',
      headers: {}
    });
  });

  it('does not send trainer credentials when downloading an untrusted absolute URL', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'download-private-token');
    const fetchSpy = vi.fn().mockResolvedValue({ ok: false, status: 401 });
    vi.stubGlobal('fetch', fetchSpy);

    await expect(
      service.download('https://untrusted.example/api/export', 'export.csv')
    ).rejects.toThrow('Download failed: HTTP 401');

    const init = fetchSpy.mock.calls[0][1] as RequestInit;
    const headers = new Headers(init.headers);
    expect(headers.has('X-RVT-Auth')).toBe(false);
    expect(headers.has('Authorization')).toBe(false);
  });

  it('creates and validates sandbox operator sessions without a trainer API', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    service.enableSandboxControlMode('GitHub Pages static PWA');

    await expect(service.request('/api/operator-profiles')).resolves.toEqual({
      schema_version: 'rvt-sandbox-operator-profiles-v12.0',
      profiles: []
    });

    const created = await service.request<any>('/api/operator-profiles', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ display_name: 'Lemuel Biaya', initials: 'LB', pin: '123456' })
    });
    expect(created.ok).toBe(true);
    expect(created.operator.display_name).toBe('Lemuel Biaya');

    const login = await service.request<any>('/api/auth/login', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ operator_id: created.operator.operator_id, pin: '123456' })
    });
    expect(login.token).toMatch(/^sandbox_op_token_/);
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, login.token);

    await expect(service.request('/api/auth/validate')).resolves.toEqual({
      ok: true,
      operator: created.operator
    });

    await expect(service.request('/api/auth/login', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ operator_id: created.operator.operator_id, pin: '0000' })
    })).rejects.toThrow('Invalid operator ID or PIN');

    sessionStorage.removeItem(OPERATOR_TOKEN_KEY);
    await expect(service.request('/api/auth/logout', {
      method: 'POST',
      headers: { 'X-RVT-Auth': login.token }
    })).resolves.toEqual({ ok: true });

    sessionStorage.setItem(OPERATOR_TOKEN_KEY, login.token);
    await expect(service.request('/api/auth/validate')).resolves.toEqual({
      ok: true,
      bootstrap: false,
      operator: null
    });
  });

  it('uses the native_set_paired_origin command when syncing Tauri pairing state', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    const invoke = vi.fn().mockResolvedValue(undefined);
    (window as Window & { __TAURI__?: unknown }).__TAURI__ = { core: { invoke } };
    service.setApiBase('http://127.0.0.1:8765');

    await service.setTauriPairedOrigin();

    expect(invoke).toHaveBeenCalledWith('native_set_paired_origin', { origin: 'http://127.0.0.1:8765' });
  });

  it('invokes native_download with full loopback origin under Tauri', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();
    const invoke = vi.fn().mockResolvedValue({
      status: 200,
      body_base64: btoa('ok,1\n'),
      content_type: 'text/csv'
    });
    (window as Window & { __TAURI__?: unknown }).__TAURI__ = { core: { invoke } };
    service.setApiBase('http://127.0.0.1:49222');
    const createObjectURL = vi.spyOn(URL, 'createObjectURL').mockReturnValue('blob:mock');
    const revokeObjectURL = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const fetchSpy = vi.fn();
    vi.stubGlobal('fetch', fetchSpy);

    await service.download('/api/sessions/s01/files/radar.csv', 'radar.csv');

    expect(invoke).toHaveBeenCalledWith('native_download', {
      request: expect.objectContaining({
        origin: 'http://127.0.0.1:49222',
        path: '/api/sessions/s01/files/radar.csv',
        method: 'GET'
      })
    });
    expect(fetchSpy).not.toHaveBeenCalled();
    createObjectURL.mockRestore();
    revokeObjectURL.mockRestore();
  });

  it('guards sandbox mode in download() before calling fetch', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    service.enableSandboxControlMode('Sandbox mode');
    const createObjectURL = vi.spyOn(URL, 'createObjectURL').mockReturnValue('blob:mock');
    const revokeObjectURL = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const fetchSpy = vi.fn();
    vi.stubGlobal('fetch', fetchSpy);

    await service.download('/api/report/export?session=sandbox_1', 'report.html');

    expect(fetchSpy).not.toHaveBeenCalled();
    expect(createObjectURL).toHaveBeenCalledOnce();
    createObjectURL.mockRestore();
    revokeObjectURL.mockRestore();
  });

  it('never enables sandbox mode when detectControlMode receives 429 or 403', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    for (const status of [429, 403]) {
      const pending = service.detectControlMode();
      const req = httpMock.expectOne('/api/status');
      req.flush({ ok: false, error: { code: status === 429 ? 'RATE_LIMITED' : 'FORBIDDEN', message: 'Blocked' } }, { status, statusText: 'Error' });
      await expect(pending).resolves.toBe(false);
      expect(state.autoDemoActive()).toBe(false);
      expect(state.ctlStatus()?.mode).toBe('live');
    }
  });

  it('cancels the underlying HttpClient request on timeout', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();
    vi.useFakeTimers();
    try {
      const pending = service.request('/api/sessions', undefined, true, 50);
      const req = httpMock.expectOne('/api/sessions');
      expect(req.cancelled).toBe(false);
      vi.advanceTimersByTime(60);
      await expect(pending).rejects.toThrow('Request timeout');
      expect(req.cancelled).toBe(true);
    } finally {
      vi.useRealTimers();
    }
  });

  it('exports objective summary in latex or csv format', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();

    const pending = service.exportObjectiveSummary('objective_1_rr', 'latex');
    const req = httpMock.expectOne('/api/study/objectives/objective_1_rr/export?format=latex');
    expect(req.request.method).toBe('GET');
    req.flush({
      ok: true,
      objective_id: 'objective_1_rr',
      format: 'latex',
      filename: 'objective_1_rr_summary.tex',
      content_type: 'application/x-tex; charset=utf-8',
      content: '\\begin{table}[!t]\\end{table}'
    });
    await expect(pending).resolves.toMatchObject({ ok: true, format: 'latex' });
  });

  it('preserves explicit X-RVT-Auth on Capacitor native HTTP instead of overwriting with pairing token', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    sessionStorage.setItem(TOKEN_KEY, 'pairing-token-only');
    const nativeRequest = vi.fn().mockResolvedValue({ status: 200, data: { ok: true } });
    (window as Window & { Capacitor?: unknown }).Capacitor = {
      isNativePlatform: () => true,
      Plugins: { CapacitorHttp: { request: nativeRequest } }
    };

    await expect(service.request(
      '/api/auth/logout',
      { method: 'POST', headers: { 'X-RVT-Auth': 'captured-operator-token' } },
      true
    )).resolves.toEqual({ ok: true });

    expect(nativeRequest).toHaveBeenCalledWith(expect.objectContaining({
      headers: expect.objectContaining({ 'x-rvt-auth': 'captured-operator-token' })
    }));
  });

  it('sends X-RVT-Auth without disallowed Authorization header during trusted download()', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();
    service.setApiBase('https://trainer.example:8765');
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'download-operator-token');
    const createObjectURL = vi.spyOn(URL, 'createObjectURL').mockReturnValue('blob:mock');
    const revokeObjectURL = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const fetchSpy = vi.fn().mockResolvedValue({
      ok: true,
      status: 200,
      blob: () => Promise.resolve(new Blob(['csv'], { type: 'text/csv' }))
    });
    vi.stubGlobal('fetch', fetchSpy);

    await service.download('/api/sessions/s01/files/radar.csv', 'radar.csv');

    const init = fetchSpy.mock.calls[0][1] as RequestInit;
    const headers = new Headers(init.headers);
    expect(headers.get('X-RVT-Auth')).toBe('download-operator-token');
    expect(headers.has('Authorization')).toBe(false);
    createObjectURL.mockRestore();
    revokeObjectURL.mockRestore();
  });

  it('routes download() through Capacitor native HTTP when running on a native platform', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();
    service.setApiBase('https://192.168.1.50:8765');
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'native-download-token');
    const nativeRequest = vi.fn().mockResolvedValue({
      status: 200,
      headers: { 'content-type': 'text/csv' },
      data: btoa('a,b\n1,2\n')
    });
    (window as Window & { Capacitor?: unknown }).Capacitor = {
      isNativePlatform: () => true,
      Plugins: { CapacitorHttp: { request: nativeRequest } }
    };
    let capturedBlob: Blob | null = null;
    const createObjectURL = vi.spyOn(URL, 'createObjectURL').mockImplementation((obj) => {
      capturedBlob = obj as Blob;
      return 'blob:native-mock';
    });
    const revokeObjectURL = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});
    const fetchSpy = vi.fn();
    vi.stubGlobal('fetch', fetchSpy);

    await service.download('/api/sessions/s01/files/radar.csv', 'radar.csv');

    expect(fetchSpy).not.toHaveBeenCalled();
    expect(nativeRequest).toHaveBeenCalledWith(expect.objectContaining({
      url: 'https://192.168.1.50:8765/api/sessions/s01/files/radar.csv',
      method: 'GET',
      responseType: 'blob',
      headers: expect.objectContaining({ 'x-rvt-auth': 'native-download-token' })
    }));
    expect(createObjectURL).toHaveBeenCalledOnce();
    expect(capturedBlob).toBeTruthy();
    expect(await capturedBlob!.text()).toBe('a,b\n1,2\n');
    createObjectURL.mockRestore();
    revokeObjectURL.mockRestore();
  });

  it('decodes base64 binary payloads from Capacitor native HTTP into raw bytes', async () => {
    for (const request of httpMock.match('/api/status')) {
      request.flush({ ok: true, mode: 'live' });
    }
    await service.whenInitialized();
    service.setApiBase('https://192.168.1.50:8765');
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, 'native-download-token');
    const nativeRequest = vi.fn().mockResolvedValue({
      status: 200,
      headers: { 'content-type': 'application/zip' },
      data: 'UEsDBBQ='
    });
    (window as Window & { Capacitor?: unknown }).Capacitor = {
      isNativePlatform: () => true,
      Plugins: { CapacitorHttp: { request: nativeRequest } }
    };
    let capturedBlob: Blob | null = null;
    const createObjectURL = vi.spyOn(URL, 'createObjectURL').mockImplementation((obj) => {
      capturedBlob = obj as Blob;
      return 'blob:native-zip';
    });
    const revokeObjectURL = vi.spyOn(URL, 'revokeObjectURL').mockImplementation(() => {});

    await service.download('/api/sessions/s01/bundle.zip', 'bundle.zip');

    expect(capturedBlob).toBeTruthy();
    expect(capturedBlob!.type).toBe('application/zip');
    expect(Array.from(new Uint8Array(await capturedBlob!.arrayBuffer()))).toEqual([0x50, 0x4b, 0x03, 0x04, 0x14]);
    createObjectURL.mockRestore();
    revokeObjectURL.mockRestore();
  });
});

import { TestBed } from '@angular/core/testing';
import { AnnotationService } from './annotation.service';
import { ApiRequestError, ApiService } from './api.service';
import { PersistenceService } from './persistence.service';
import { StateService } from './state.service';

describe('AnnotationService', () => {
  let service: AnnotationService;
  let state: StateService;
  let mockApi: { request: ReturnType<typeof vi.fn> };

  beforeEach(() => {
    localStorage.clear();
    mockApi = {
      request: vi.fn()
    };

    TestBed.configureTestingModule({
      providers: [
        AnnotationService,
        StateService,
        { provide: ApiService, useValue: mockApi },
        {
          provide: PersistenceService,
          useValue: {
            quarantineLegacyLocalStorage: vi.fn().mockResolvedValue(undefined),
            get: vi.fn().mockResolvedValue(undefined),
            put: vi.fn().mockResolvedValue(undefined)
          }
        }
      ]
    });

    state = TestBed.inject(StateService);
    service = TestBed.inject(AnnotationService);
  });

  afterEach(() => {
    localStorage.clear();
    TestBed.resetTestingModule();
  });

  it('persists and deletes sandbox annotations in memory without calling the live backend', async () => {
    state.trySetDemoMode(true);
    state.currentSessionId.set('sandbox_session_1');

    await service.saveAnnotation('hr', { id: 'ann-1', label: 'Deep breath', xPct: 0.4 }, 'upsert');
    expect(mockApi.request).not.toHaveBeenCalled();
    expect(service.currentAnnotations()).toEqual([
      { id: 'ann-1', label: 'Deep breath', xPct: 0.4, chart_key: 'hr' }
    ]);

    await service.loadAnnotations('sandbox_session_1');
    expect(service.currentAnnotations()).toHaveLength(1);

    await service.saveAnnotation('hr', { id: 'ann-1', label: 'Deep breath', xPct: 0.4 }, 'delete');
    expect(service.currentAnnotations()).toEqual([]);
  });

  it('rejects live annotation writes when no recording session is active', async () => {
    state.ctlStatus.set({ ok: true, mode: 'live' });
    state.currentSessionId.set('completed_session_1');
    state.sessionActive.set(false);

    await expect(
      service.saveAnnotation('hr', { id: 'ann-2', label: 'Motion', xPct: 0.2 }, 'upsert')
    ).rejects.toMatchObject({ status: 404, code: 'NO_ACTIVE_SESSION' });

    expect(mockApi.request).not.toHaveBeenCalled();
    expect(service.lastError()).toBe('Annotations require an active recording session.');
  });

  it('surfaces NO_ACTIVE_SESSION cleanly if the backend returns 404 during saveAnnotation()', async () => {
    state.ctlStatus.set({ ok: true, mode: 'live' });
    state.currentSessionId.set('live_session_1');
    state.sessionActive.set(true);
    mockApi.request.mockRejectedValueOnce(new ApiRequestError('no active session', 404, 'NO_ACTIVE_SESSION'));

    await expect(
      service.saveAnnotation('hr', { id: 'ann-3', label: 'Cough', xPct: 0.5 }, 'upsert')
    ).rejects.toMatchObject({ status: 404, code: 'NO_ACTIVE_SESSION' });

    expect(state.sessionActive()).toBe(false);
    expect(service.lastError()).toBe('Annotations require an active recording session.');
  });

  it('saves live annotations and reloads session annotations when recording', async () => {
    state.ctlStatus.set({ ok: true, mode: 'live' });
    state.currentSessionId.set('live_session_2');
    state.sessionActive.set(true);
    mockApi.request
      .mockResolvedValueOnce({ ok: true, entry: { id: 'ann-4', chart_key: 'rr', label: 'Hold', xPct: 0.6 } })
      .mockResolvedValueOnce({
        ok: true,
        annotations: [{ id: 'ann-4', chart_key: 'rr', label: 'Hold', xPct: 0.6 }]
      });

    await service.saveAnnotation('rr', { id: 'ann-4', label: 'Hold', xPct: 0.6 }, 'upsert');

    expect(mockApi.request).toHaveBeenNthCalledWith(
      1,
      '/api/session/annotations',
      expect.objectContaining({ method: 'POST' })
    );
    expect(mockApi.request).toHaveBeenNthCalledWith(2, '/api/sessions/live_session_2/annotations');
    expect(service.currentAnnotations()).toEqual([
      { id: 'ann-4', chart_key: 'rr', label: 'Hold', xPct: 0.6 }
    ]);
  });
});

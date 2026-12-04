import { TestBed } from '@angular/core/testing';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { PersistenceService } from './persistence.service';

describe('PersistenceService', () => {
  beforeEach(() => {
    localStorage.clear();
  });

  afterEach(() => {
    localStorage.clear();
    TestBed.resetTestingModule();
    vi.unstubAllGlobals();
    vi.restoreAllMocks();
  });

  it('isolates stored keys and falls back to memory when indexedDB is unavailable', async () => {
    vi.stubGlobal('indexedDB', undefined);
    const service = TestBed.inject(PersistenceService);

    await service.put('snapshots', 'demo', [{ id: 'demo-1' }]);
    await service.put('snapshots', 'live', [{ id: 'live-1' }]);

    expect(await service.get('snapshots', 'demo')).toEqual([{ id: 'demo-1' }]);
    expect(await service.get('snapshots', 'live')).toEqual([{ id: 'live-1' }]);
    expect(await service.get('session-notes', 'demo')).toBeUndefined();
  });

  it('quarantines valid legacy localStorage keys and preserves malformed entries', async () => {
    vi.stubGlobal('indexedDB', undefined);
    localStorage.setItem('rvt-snaps', JSON.stringify([{ id: 'legacy-1' }]));
    localStorage.setItem('rvt-session-notes', '{not-valid-json');

    const service = TestBed.inject(PersistenceService);
    await service.quarantineLegacyLocalStorage();

    expect(localStorage.getItem('rvt-snaps')).toBeNull();
    expect(localStorage.getItem('rvt-session-notes')).toBe('{not-valid-json');
    expect(await service.get('snapshots', 'legacy-unclassified')).toEqual([{ id: 'legacy-1' }]);
  });
});

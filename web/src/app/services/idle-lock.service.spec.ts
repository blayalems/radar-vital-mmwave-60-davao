import { TestBed } from '@angular/core/testing';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { IdleLockService } from './idle-lock.service';
import { IDLE_LOCK_TIMEOUT_KEY } from './rvt-storage-keys';

describe('IdleLockService', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    localStorage.clear();
  });

  afterEach(() => {
    vi.useRealTimers();
    localStorage.clear();
    TestBed.resetTestingModule();
  });

  it('defaults to 30m, persists valid timeouts, and resets invalid values', () => {
    const service = TestBed.inject(IdleLockService);
    expect(service.timeoutMinutes()).toBe(30);
    expect(service.enabled()).toBe(true);

    service.setTimeoutMinutes(15);
    TestBed.tick();
    expect(service.timeoutMinutes()).toBe(15);
    expect(localStorage.getItem(IDLE_LOCK_TIMEOUT_KEY)).toBe('15');

    service.setTimeoutMinutes(42);
    expect(service.timeoutMinutes()).toBe(30);

    TestBed.resetTestingModule();
    localStorage.setItem(IDLE_LOCK_TIMEOUT_KEY, '   ');
    expect(TestBed.inject(IdleLockService).timeoutMinutes()).toBe(30);

    TestBed.resetTestingModule();
    localStorage.setItem(IDLE_LOCK_TIMEOUT_KEY, '0');
    const explicitOff = TestBed.inject(IdleLockService);
    expect(explicitOff.timeoutMinutes()).toBe(0);
    expect(explicitOff.enabled()).toBe(false);
  });

  it('auto-locks after the idle period and resets the countdown on activity or unlock', () => {
    localStorage.setItem(IDLE_LOCK_TIMEOUT_KEY, '5');
    const service = TestBed.inject(IdleLockService);
    TestBed.tick();

    expect(service.locked()).toBe(false);
    vi.advanceTimersByTime(4 * 60_000);
    expect(service.locked()).toBe(false);

    service.markActivity();
    vi.advanceTimersByTime(4 * 60_000);
    expect(service.locked()).toBe(false);

    vi.advanceTimersByTime(60_500);
    expect(service.locked()).toBe(true);

    service.unlock();
    expect(service.locked()).toBe(false);
  });

  it('disables automatic idle locking when timeoutMinutes is set to 0', () => {
    const service = TestBed.inject(IdleLockService);
    service.setTimeoutMinutes(0);
    TestBed.tick();

    expect(service.enabled()).toBe(false);
    vi.advanceTimersByTime(120 * 60_000);
    expect(service.locked()).toBe(false);

    service.lock();
    expect(service.locked()).toBe(true);
  });
});

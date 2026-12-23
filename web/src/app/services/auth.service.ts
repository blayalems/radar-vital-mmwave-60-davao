import { Injectable, effect, inject, signal } from '@angular/core';
import { ApiRequestError, ApiService } from './api.service';
import { StateService } from './state.service';
import { FirstRunService } from './first-run.service';
import { ControlStatus, OperatorProfile, OperatorProfilesResponse, LoginResponse } from '../models/rvt.models';
import { OPERATOR_TOKEN_KEY, SANDBOX_OPERATOR_PROFILES_KEY } from './rvt-storage-keys';

@Injectable({
  providedIn: 'root'
})
export class AuthService {
  private readonly api = inject(ApiService);
  private readonly state = inject(StateService);
  private readonly firstRun = inject(FirstRunService);

  readonly currentOperator = signal<OperatorProfile | null>(null);
  readonly isLocked = signal<boolean>(true);
  readonly profiles = signal<OperatorProfile[]>([]);
  readonly bootstrapping = signal<boolean>(false);
  readonly loading = signal<boolean>(false);
  readonly loginError = signal<string | null>(null);
  readonly lockoutRetryAfter = signal<number>(0);
  readonly operatorLockouts = signal<Record<string, number>>({});

  private lockoutTimers = new Map<string, any>();
  private authInitAttempted = false;
  private suppressUnauthenticatedUntil = 0;

  private authErrorMessage(err: unknown, fallback: string): string {
    if (
      err instanceof ApiRequestError &&
      err.code === 'OPERATOR_STORE_UNAVAILABLE'
    ) {
      return 'Operator profile storage is unavailable. Existing signed-in sessions remain active, but sign-in and profile or PIN changes may be unavailable until storage is restored.';
    }
    return err instanceof Error && err.message ? err.message : fallback;
  }

  constructor() {
    effect(() => {
      const status = this.state.ctlStatus();
      if (
        !this.loading() &&
        !this.isLocked() &&
        status?.reason === 'unauthenticated' &&
        Date.now() >= this.suppressUnauthenticatedUntil
      ) {
        this.loginError.set('Operator session expired. Sign in again to continue.');
        this.lock();
      }
    });
    effect(() => {
      if (this.firstRun.consentRequired() || this.authInitAttempted) return;
      this.authInitAttempted = true;
      void this.checkAuthInit();
    });
  }

  private async checkAuthInit(): Promise<void> {
    try {
      const startupToken = sessionStorage.getItem(OPERATOR_TOKEN_KEY);
      if (!startupToken) {
        this.isLocked.set(true);
        return;
      }

      await this.waitForConnectionBootstrap();
      if (sessionStorage.getItem(OPERATOR_TOKEN_KEY) !== startupToken) {
        return;
      }

      this.loading.set(true);
      try {
        const res = await this.api.request<{ ok: boolean; operator?: OperatorProfile }>('/api/auth/validate');
        if (res?.ok && res.operator) {
          this.currentOperator.set(res.operator);
          this.state.setup.update(s => ({
            ...s,
            operator_label: res.operator?.display_name || s.operator_label
          }));
          this.loading.set(false);
          this.isLocked.set(false);
          this.bootstrapping.set(false);
          this.notifyAuthenticated();
          if (!(this.state.ctlOn() && this.state.ctlStatus()?.ok === true && !this.state.ctlStatus()?.reason)) {
            await this.api.detectControlMode();
          }
        } else {
          this.clearLocalSession();
        }
      } catch (err) {
        console.error('Failed to validate operator token on startup', err);
        this.clearLocalSession();
      } finally {
        this.loading.set(false);
      }
    } catch (_) {
      this.isLocked.set(true);
    }
  }

  lockoutForOperator(operatorId: string | undefined): number {
    if (!operatorId) return 0;
    return this.operatorLockouts()[operatorId] || 0;
  }

  async loadProfiles(): Promise<void> {
    if (this.firstRun.consentRequired()) {
      this.profiles.set([]);
      this.bootstrapping.set(false);
      return;
    }
    await this.waitForConnectionBootstrap();
    this.loading.set(true);
    try {
      const res = await this.api.request<OperatorProfilesResponse>('/api/operator-profiles');
      const list = res?.profiles || [];
      this.profiles.set(list);
      // Only fall into first-run onboarding when there is genuinely no operator
      // profile on file. A persisted profile (e.g. a demo operator created during
      // first-run setup) means this is an existing user, so on refresh we must
      // keep them on the login/unlock screen — never the create-operator flow —
      // even if a transient or schema-strict read returns an empty list.
      this.bootstrapping.set(list.length === 0 && !this.hasPersistedProfile());
    } catch (err) {
      console.error('Failed to load operator profiles', err);
      if (this.state.ctlStatus()?.mode === 'sandbox') {
        this.bootstrapping.set(this.profiles().length === 0 && !this.hasPersistedProfile());
      }
    } finally {
      this.loading.set(false);
    }
  }

  /**
   * Lenient check for an existing operator profile persisted on this install.
   * Used to keep returning users on the login/unlock screen instead of bouncing
   * them back into first-run onboarding when a fetch (or a strict sandbox read)
   * returns an empty list. In demo/sandbox mode the persisted source of truth is
   * the `demo:rvt-operator-profiles` localStorage record.
   */
  private hasPersistedProfile(): boolean {
    if (!this.state.demoSourceActive()) {
      return false;
    }
    try {
      const raw = localStorage.getItem(SANDBOX_OPERATOR_PROFILES_KEY);
      if (!raw) return false;
      const parsed = JSON.parse(raw) as { profiles?: Array<{ operator_id?: unknown }> };
      const profiles = Array.isArray(parsed?.profiles) ? parsed.profiles : [];
      return profiles.some(
        profile => typeof profile?.operator_id === 'string' && profile.operator_id.length > 0
      );
    } catch (_) {
      return false;
    }
  }

  private isLockoutError(err: unknown, message: string): boolean {
    if (err instanceof ApiRequestError && (err.code === 'LOCKOUT_ACTIVE' || err.status === 429)) {
      return true;
    }
    return message.includes('LOCKOUT_ACTIVE') || message.toLowerCase().includes('lockout');
  }

  async login(operator_id: string, pin: string): Promise<boolean> {
    this.authInitAttempted = true;
    this.loading.set(true);
    this.loginError.set(null);
    try {
      const res = await this.api.request<LoginResponse>('/api/auth/login', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ operator_id, pin })
      }, false, 30000);

      if (res?.token) {
        sessionStorage.setItem(OPERATOR_TOKEN_KEY, res.token);
        this.currentOperator.set(res.operator);
        this.clearUnauthenticatedStatus();
        this.loginError.set(null);
        this.lockoutRetryAfter.set(0);

        // Reset lockout for this operator on successful login
        this.operatorLockouts.update(map => {
          const next = { ...map };
          delete next[operator_id];
          return next;
        });
        const timer = this.lockoutTimers.get(operator_id);
        if (timer) {
          clearInterval(timer);
          this.lockoutTimers.delete(operator_id);
        }

        this.state.setup.update(s => ({
          ...s,
          operator_label: res.operator.display_name
        }));

        await this.api.detectControlMode();
        this.suppressUnauthenticatedUntil = Date.now() + 1000;
        this.isLocked.set(false);
        this.notifyAuthenticated();
        return true;
      }
      return false;
    } catch (err: any) {
      console.error('Login failed', err);
      const msg = this.authErrorMessage(err, 'Invalid PIN.');
      if (this.isLockoutError(err, msg)) {
        let retryAfter = 30;
        const match = msg.match(/(\d+)\s*second/i);
        if (match) {
          retryAfter = parseInt(match[1], 10);
        }
        this.startLockoutCountdown(operator_id, retryAfter);
        this.loginError.set(`Too many failed attempts. Try again in ${retryAfter} seconds.`);
      } else {
        this.loginError.set(msg || 'Invalid PIN.');
      }
      return false;
    } finally {
      this.loading.set(false);
    }
  }

  async createProfile(displayName: string, initials: string, pin: string): Promise<{ success: boolean; recoveryCode?: string }> {
    this.loading.set(true);
    this.loginError.set(null);
    try {
      const res = await this.api.request<{ ok: boolean; operator?: OperatorProfile; recovery_code?: string }>('/api/operator-profiles', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ display_name: displayName, initials, pin })
      }, false, 30000);

      if (res?.ok && res.operator) {
        const recoveryCode = res.recovery_code;
        await this.loadProfiles();
        const loggedIn = await this.login(res.operator.operator_id, pin);
        return { success: loggedIn, recoveryCode };
      }
      return { success: false };
    } catch (err: any) {
      console.error('Failed to create profile', err);
      this.loginError.set(this.authErrorMessage(err, 'Failed to create profile.'));
      return { success: false };
    } finally {
      this.loading.set(false);
    }
  }

  async resetPin(operatorId: string, recoveryCode: string, newPin: string): Promise<{ success: boolean; recoveryCode?: string; error?: string }> {
    this.loading.set(true);
    this.loginError.set(null);
    try {
      const res = await this.api.request<{ ok: boolean; recovery_code?: string }>(
        '/api/auth/reset-pin',
        {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ operator_id: operatorId, recovery_code: recoveryCode, new_pin: newPin })
        },
        false,
        30000
      );
      if (res?.ok) {
        return { success: true, recoveryCode: res.recovery_code };
      }
      return { success: false };
    } catch (err: any) {
      console.error('Reset PIN failed', err);
      const msg = this.authErrorMessage(err, 'Failed to reset PIN.');
      if (this.isLockoutError(err, msg)) {
        let retryAfter = 30;
        const match = msg.match(/(\d+)\s*second/i);
        if (match) retryAfter = parseInt(match[1], 10);
        const lockoutMsg = `Too many failed attempts. Try again in ${retryAfter} seconds.`;
        this.loginError.set(lockoutMsg);
        return { success: false, error: lockoutMsg };
      } else {
        this.loginError.set(msg);
      }
      return { success: false, error: msg };
    } finally {
      this.loading.set(false);
    }
  }

  async hostReset(operatorId: string, newPin: string): Promise<{ success: boolean; recoveryCode?: string; error?: string }> {
    this.loading.set(true);
    this.loginError.set(null);
    try {
      const res = await this.api.request<{ ok: boolean; recovery_code?: string }>(
        '/api/auth/host-reset',
        {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ operator_id: operatorId, new_pin: newPin })
        },
        false,
        30000
      );
      if (res?.ok) {
        return { success: true, recoveryCode: res.recovery_code };
      }
      return { success: false };
    } catch (err: any) {
      console.error('Host reset failed', err);
      const msg = this.authErrorMessage(err, 'Host reset failed.');
      this.loginError.set(msg);
      return { success: false, error: msg };
    } finally {
      this.loading.set(false);
    }
  }

  async logout(): Promise<void> {
    const token = sessionStorage.getItem(OPERATOR_TOKEN_KEY);
    await this.revokeToken(token);
    this.clearLocalSession();
  }

  lock(): void {
    const token = sessionStorage.getItem(OPERATOR_TOKEN_KEY);
    const revokePromise = this.revokeToken(token);
    this.clearLocalSession();
    void revokePromise.catch(() => {});
  }

  private clearLocalSession(): void {
    sessionStorage.removeItem(OPERATOR_TOKEN_KEY);
    this.currentOperator.set(null);
    this.isLocked.set(true);
    void this.api.detectControlMode();
  }

  private async waitForConnectionBootstrap(): Promise<void> {
    await Promise.race([
      this.api.whenInitialized(),
      new Promise<void>(resolve => setTimeout(resolve, 500))
    ]).catch(() => undefined);
  }

  private notifyAuthenticated(): void {
    try {
      window.dispatchEvent(new CustomEvent('rvt-operator-authenticated'));
    } catch (_) {}
  }

  private clearUnauthenticatedStatus(): void {
    this.state.ctlStatus.update(status => {
      if (status?.reason !== 'unauthenticated') return status;
      const { reason: _reason, error: _error, message: _message, ...rest } = status;
      return { ...rest, ok: true } as ControlStatus;
    });
  }

  private async revokeToken(token: string | null): Promise<void> {
    if (!token) return;
    try {
      await this.api.request('/api/auth/logout', {
        method: 'POST',
        headers: { 'X-RVT-Auth': token }
      });
    } catch (_) {}
  }

  startLockoutCountdown(operatorIdOrSeconds: string | number, seconds?: number): void {
    let operatorId = '';
    let secs = 30;
    if (typeof operatorIdOrSeconds === 'number') {
      secs = operatorIdOrSeconds;
      operatorId = 'global';
    } else {
      operatorId = operatorIdOrSeconds;
      secs = seconds !== undefined ? seconds : 30;
    }

    const existing = this.lockoutTimers.get(operatorId);
    if (existing) clearInterval(existing);

    this.operatorLockouts.update(map => ({ ...map, [operatorId]: secs }));
    this.lockoutRetryAfter.set(secs);

    const timer = setInterval(() => {
      const current = this.operatorLockouts()[operatorId] || 0;
      if (current <= 1) {
        this.operatorLockouts.update(map => {
          const next = { ...map };
          delete next[operatorId];
          return next;
        });
        this.lockoutRetryAfter.set(0);
        this.loginError.set(null);
        const t = this.lockoutTimers.get(operatorId);
        if (t) clearInterval(t);
        this.lockoutTimers.delete(operatorId);
      } else {
        this.operatorLockouts.update(map => ({ ...map, [operatorId]: current - 1 }));
        this.lockoutRetryAfter.set(current - 1);
      }
    }, 1000);

    this.lockoutTimers.set(operatorId, timer);
  }
}

import { Injectable, inject, signal } from '@angular/core';
import { ApiRequestError, ApiService } from './api.service';
import { StateService } from './state.service';
import { ChartAnnotation } from '../models/rvt.models';

@Injectable({
  providedIn: 'root'
})
export class AnnotationService {
  private readonly api = inject(ApiService);
  private readonly state = inject(StateService);

  // Local in-memory database for sandbox session annotations
  private readonly sandboxAnnotations = signal<Record<string, ChartAnnotation[]>>({});

  // Active annotations for the current loaded session
  readonly currentAnnotations = signal<ChartAnnotation[]>([]);
  readonly lastError = signal<string | null>(null);

  canAnnotate(): boolean {
    const sessionId = this.state.currentSessionId();
    if (!sessionId) return false;
    if (this.isSandboxSession(sessionId) || this.state.sessionActive()) return true;
    const status = String(this.state.lastPayload()?.meta?.status || '').toLowerCase();
    return ['running', 'active', 'recording', 'starting', 'collecting'].includes(status);
  }

  private isSandboxSession(sessionId: string): boolean {
    return (
      sessionId === 'mock' ||
      sessionId.startsWith('mock') ||
      sessionId.startsWith('sandbox_') ||
      Boolean(this.state.demoSourceActive?.()) ||
      Boolean(this.state.autoDemoActive?.()) ||
      Boolean(this.state.demoMode?.()) ||
      Boolean(this.state.ctlOn?.() && this.state.ctlStatus?.()?.mode === 'sandbox')
    );
  }

  async loadAnnotations(sessionId: string): Promise<void> {
    this.lastError.set(null);
    if (!sessionId) {
      this.currentAnnotations.set([]);
      return;
    }
    if (this.isSandboxSession(sessionId)) {
      const sandboxMap = this.sandboxAnnotations();
      this.currentAnnotations.set(sandboxMap[sessionId] || []);
      return;
    }

    try {
      const resp = await this.api.request<{ ok?: boolean; annotations?: ChartAnnotation[] }>(`/api/sessions/${encodeURIComponent(sessionId)}/annotations`);
      if (resp && Array.isArray(resp.annotations)) {
        this.currentAnnotations.set(resp.annotations);
      } else {
        this.currentAnnotations.set([]);
      }
    } catch (e) {
      console.warn('Failed to load annotations from API, falling back to empty', e);
      this.currentAnnotations.set([]);
    }
  }

  async saveAnnotation(chartKey: string, ann: Omit<ChartAnnotation, 'chart_key'>, action: 'upsert' | 'delete' = 'upsert'): Promise<void> {
    this.lastError.set(null);
    const sessionId = this.state.currentSessionId();
    if (!sessionId) {
      const message = 'Annotations require an active recording session.';
      this.lastError.set(message);
      throw new ApiRequestError(message, 404, 'NO_ACTIVE_SESSION');
    }

    const fullAnn: ChartAnnotation = {
      ...ann,
      chart_key: chartKey
    };

    if (this.isSandboxSession(sessionId)) {
      this.sandboxAnnotations.update(map => {
        const list = map[sessionId] ? [...map[sessionId]] : [];
        const filtered = list.filter(a => !(a.id === ann.id && a.chart_key === chartKey));
        if (action !== 'delete') {
          filtered.push(fullAnn);
        }
        return { ...map, [sessionId]: filtered };
      });
      // Sync current annotations signal
      this.currentAnnotations.set(this.sandboxAnnotations()[sessionId] || []);
      return;
    }

    if (!this.state.sessionActive()) {
      const message = 'Annotations require an active recording session.';
      this.lastError.set(message);
      throw new ApiRequestError(message, 404, 'NO_ACTIVE_SESSION');
    }

    try {
      await this.api.request<{ ok?: boolean; entry?: ChartAnnotation }>('/api/session/annotations', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          action,
          chart_key: chartKey,
          annotation: ann
        })
      });
      // Reload annotations to be fully in sync with backend logic
      await this.loadAnnotations(sessionId);
    } catch (e) {
      if (e instanceof ApiRequestError && e.code === 'NO_ACTIVE_SESSION') {
        const message = 'Annotations require an active recording session.';
        this.state.sessionActive.set(false);
        this.lastError.set(message);
        throw new ApiRequestError(message, 404, 'NO_ACTIVE_SESSION');
      }
      const fallback = e instanceof Error && e.message ? e.message : 'Failed to save annotation.';
      this.lastError.set(fallback);
      console.error('Failed to save annotation', e);
      throw e;
    }
  }
}

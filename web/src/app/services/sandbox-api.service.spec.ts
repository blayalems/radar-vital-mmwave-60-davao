import { TestBed } from '@angular/core/testing';
import { OPERATOR_TOKEN_KEY, SANDBOX_OPERATOR_PROFILES_KEY } from './rvt-storage-keys';
import { SandboxApiService } from './sandbox-api.service';
import { SessionStore } from './stores/session.store';

describe('SandboxApiService', () => {
  let service: SandboxApiService;
  let sessionStore: SessionStore;

  beforeEach(() => {
    localStorage.clear();
    sessionStorage.clear();
    TestBed.configureTestingModule({
      providers: [SandboxApiService]
    });
    service = TestBed.inject(SandboxApiService);
    sessionStore = TestBed.inject(SessionStore);
  });

  afterEach(() => {
    localStorage.clear();
    sessionStorage.clear();
  });

  it('preserves the session-list response aliases and demo provenance', () => {
    const response = service.request('/api/sessions') as {
      ok: boolean;
      sessions: Array<{ session_id: string; sandbox?: boolean }>;
      items: Array<{ session_id: string; sandbox?: boolean }>;
    };

    expect(response.ok).toBe(true);
    expect(response.sessions).toEqual(response.items);
    expect(response.sessions).toHaveLength(2);
    expect(response.sessions.every(session => session.sandbox && session.session_id.startsWith('sandbox_'))).toBe(true);
  });

  it('starts and stops a local session with the existing response shape', () => {
    sessionStore.setup.update(setup => ({
      ...setup,
      subject_label: 'demo-subject',
      operator_label: 'Demo operator'
    }));

    const started = service.request('/api/session/start', { method: 'POST' }) as {
      ok: boolean;
      session_id: string;
      sandbox: boolean;
    };
    expect(started).toMatchObject({ ok: true, sandbox: true });
    expect(started.session_id).toMatch(/^sandbox_/);
    expect(sessionStore.sessionActive()).toBe(true);

    const stopped = service.request('/api/session/stop', { method: 'POST' }) as {
      ok: boolean;
      session_id: string;
      sandbox: boolean;
      session: { subject_label?: string; operator?: string; sandbox?: boolean };
    };
    expect(stopped).toMatchObject({
      ok: true,
      session_id: started.session_id,
      sandbox: true,
      session: {
        subject_label: 'demo-subject',
        operator: 'Demo operator',
        sandbox: true
      }
    });
    expect(sessionStore.sessionActive()).toBe(false);
    expect(sessionStore.currentSessionId()).toBeNull();
  });

  it('keeps sandbox profiles and sessions in demo-prefixed storage', () => {
    const created = service.request('/api/operator-profiles', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ display_name: 'Demo Operator', initials: 'DO', pin: '123456' })
    }) as { operator: { operator_id: string; display_name: string; initials: string }; recovery_code: string };
    expect(created.recovery_code).toMatch(/^[A-Z2-9]{4}-[A-Z2-9]{4}-[A-Z2-9]{4}$/);

    const login = service.request('/api/auth/login', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ operator_id: created.operator.operator_id, pin: '123456' })
    }) as { token: string; operator: { operator_id: string } };
    sessionStorage.setItem(OPERATOR_TOKEN_KEY, login.token);

    expect(service.request('/api/auth/validate')).toEqual({
      ok: true,
      operator: created.operator
    });
    expect(localStorage.getItem(SANDBOX_OPERATOR_PROFILES_KEY)).toContain('Demo Operator');
    expect(localStorage.getItem('live:rvt-operator-profiles')).toBeNull();
    expect(sessionStorage.getItem('demo:rvt-operator-sessions')).toContain(login.token);
    expect(sessionStorage.getItem('live:rvt-operator-sessions')).toBeNull();
  });

  it('preserves report, preflight, and fallback payload contracts', () => {
    const summary = service.request('/api/sessions/sandbox_test/summary') as {
      sandbox: boolean;
      signal_quality: { session_quality_score: number };
      gates: Record<string, { status: string }>;
    };
    const preflight = service.request('/api/preflight') as {
      ok: boolean;
      checks: Array<{ id: string; status: string }>;
    };

    expect(summary.sandbox).toBe(true);
    expect(summary.signal_quality.session_quality_score).toBe(8.7);
    expect(Object.keys(summary.gates)).toEqual(['coverage', 'agreement', 'motion', 'reference']);
    expect(preflight.ok).toBe(true);
    expect(preflight.checks).toHaveLength(6);
    expect(service.request('/api/unimplemented')).toEqual({ ok: true, sandbox: true });
  });

  it('mirrors locked protocol, persisted participant randomization, and reference gates', () => {
    const objectives = service.request('/api/study/objectives') as {
      schema_version: string;
      thesis_objectives: Array<{ number: number; phase: string }>;
      objectives: Array<{ id: string; thesis_objective: number; manuscript_section: string }>;
      confirmatory_conditions: string[];
    };
    expect(objectives.schema_version).toBe('rvt-study-objectives-v16.6.5');
    expect(objectives.confirmatory_conditions).toHaveLength(10);
    expect(objectives.thesis_objectives.map(item => item.phase)).toEqual(['design', 'build', 'integrate', 'test']);
    expect(objectives.objectives).toHaveLength(4);
    expect(objectives.objectives.every(item => item.thesis_objective === 4 && item.manuscript_section === 'II-F')).toBe(true);

    const first = service.request('/api/study/schedule?participant_id=P-001') as {
      participant_id: string;
      entries: Array<{ condition_id: string }>;
    };
    const second = service.request('/api/study/schedule?participant_id=P-001') as typeof first;
    expect(first.participant_id).toBe('P-001');
    expect(first.entries).toHaveLength(10);
    expect(first.entries.map(item => item.condition_id)).toEqual(second.entries.map(item => item.condition_id));

    service.request('/api/study/protocol', {
      method: 'PUT',
      body: JSON.stringify({ state: 'locked', actor: 'OP-001' })
    });
    expect(() => service.request('/api/study/protocol', {
      method: 'PUT',
      body: JSON.stringify({ state: 'draft' })
    })).toThrow('locked');

    expect(() => service.request('/api/sessions/sandbox_test/references/rr-adjudication', {
      method: 'POST',
      body: JSON.stringify({ final_value: 15, rationale: 'not enough observers' })
    })).toThrow('two locked observer');
    for (const observer_id of ['OBS-A', 'OBS-B']) {
      service.request('/api/sessions/sandbox_test/references', {
        method: 'POST',
        body: JSON.stringify({ kind: 'rr_observer', observer_id, value: 15, unit: 'br/min' })
      });
    }
    const adjudicated = service.request('/api/sessions/sandbox_test/references/rr-adjudication', {
      method: 'POST',
      body: JSON.stringify({ final_value: 15, rationale: 'dual observer' })
    }) as { rr_adjudication: { final_value: number } };
    expect(adjudicated.rr_adjudication.final_value).toBe(15);
  });

  it('migrates legacy 6-condition draft storage to the 10-condition protocol and schedule', () => {
    const legacyConditions = ['d060_none', 'd080_none', 'd100_none', 'd060_cardboard', 'd080_cardboard', 'd100_cardboard'];
    localStorage.setItem('demo:rvt-study-protocol-v16.5.9', JSON.stringify({
      schema_version: 'rvt-study-protocol-v2',
      protocol_id: 'RVT-THESIS-16.5.9',
      protocol_version: '2',
      state: 'draft',
      randomization_seed: 'sandbox-seed-v16.5.9',
      conditions: legacyConditions.map(condition_id => ({ condition_id }))
    }));
    localStorage.setItem('demo:rvt-study-schedule-v16.5.9:P-001', JSON.stringify({
      ok: true,
      participant_id: 'P-001',
      entries: legacyConditions.map((condition_id, index) => ({ participant_id: 'P-001', order: index + 1, condition_id }))
    }));

    const protocolResponse = service.request('/api/study/protocol') as {
      ok: boolean;
      protocol: { state: string; conditions: Array<{ condition_id: string }> };
    };
    const matrix = service.request('/api/study/completion-matrix') as { conditions: string[] };
    const schedule = service.request('/api/study/schedule?participant_id=P-001') as {
      entries: Array<{ condition_id: string }>;
    };

    expect(protocolResponse.ok).toBe(true);
    expect(protocolResponse.protocol.state).toBe('draft');
    expect(protocolResponse.protocol.conditions).toHaveLength(10);
    expect(protocolResponse.protocol.conditions.map(item => item.condition_id)).toEqual(matrix.conditions);
    expect(schedule.entries).toHaveLength(10);
    expect(new Set(schedule.entries.map(item => item.condition_id))).toEqual(new Set(matrix.conditions));
    expect(localStorage.getItem('demo:rvt-study-protocol-v16.5.9')).toBeNull();
    expect(localStorage.getItem('demo:rvt-study-schedule-v16.5.9:P-001')).toBeNull();
    expect(localStorage.getItem('demo:rvt-study-protocol-v16.6.5')).not.toBeNull();
    expect(localStorage.getItem('demo:rvt-study-schedule-v16.6.5:P-001')).not.toBeNull();

    const updated = service.request('/api/study/protocol', {
      method: 'PUT',
      body: JSON.stringify({ randomization_seed: 'custom-seed-2', state: 'draft' })
    }) as { ok: boolean; protocol: { randomization_seed: string; conditions: Array<{ condition_id: string }> } };
    expect(updated.ok).toBe(true);
    expect(updated.protocol.randomization_seed).toBe('custom-seed-2');
    expect(updated.protocol.conditions).toHaveLength(10);
  });

  it('unlocks and migrates legacy 6-condition locked storage so demo records can be repaired', () => {
    const legacyConditions = ['d060_none', 'd080_none', 'd100_none', 'd060_cardboard', 'd080_cardboard', 'd100_cardboard'];
    localStorage.setItem('demo:rvt-study-protocol-v16.5.9', JSON.stringify({
      schema_version: 'rvt-study-protocol-v2',
      protocol_id: 'RVT-THESIS-16.5.9',
      protocol_version: '2',
      state: 'locked',
      locked_at: '2026-09-01T00:00:00Z',
      locked_by: 'OP-LEGACY',
      randomization_seed: 'sandbox-seed-v16.5.9',
      conditions: legacyConditions.map(condition_id => ({ condition_id }))
    }));
    localStorage.setItem('demo:rvt-study-schedule-v16.5.9:P-002', JSON.stringify({
      ok: true,
      participant_id: 'P-002',
      entries: legacyConditions.map((condition_id, index) => ({ participant_id: 'P-002', order: index + 1, condition_id }))
    }));

    const protocolResponse = service.request('/api/study/protocol') as {
      protocol: { state: string; locked_at: string | null; locked_by: string | null; conditions: Array<{ condition_id: string }> };
    };
    expect(protocolResponse.protocol.state).toBe('draft');
    expect(protocolResponse.protocol.locked_at).toBeNull();
    expect(protocolResponse.protocol.locked_by).toBeNull();
    expect(protocolResponse.protocol.conditions).toHaveLength(10);

    const schedule = service.request('/api/study/schedule?participant_id=P-002') as {
      entries: Array<{ condition_id: string }>;
    };
    expect(schedule.entries).toHaveLength(10);

    const relocked = service.request('/api/study/protocol', {
      method: 'PUT',
      body: JSON.stringify({ state: 'locked', actor: 'OP-002' })
    }) as { ok: boolean; protocol: { state: string } };
    expect(relocked.ok).toBe(true);
    expect(relocked.protocol.state).toBe('locked');
  });

  it('preserves locked state when migrating a legacy 10-condition protocol', () => {
    const tenConditions = [
      'd060_none', 'd080_none', 'd100_none', 'd200_none', 'd300_none',
      'd060_cardboard', 'd080_cardboard', 'd100_cardboard', 'd200_cardboard', 'd300_cardboard'
    ];
    localStorage.setItem('demo:rvt-study-protocol-v16.5.9', JSON.stringify({
      schema_version: 'rvt-study-protocol-v2',
      protocol_id: 'RVT-THESIS-16.5.9',
      protocol_version: '2',
      state: 'locked',
      locked_at: '2026-09-02T00:00:00Z',
      locked_by: 'OP-10',
      randomization_seed: 'sandbox-seed-v16.5.9',
      conditions: tenConditions.map(condition_id => ({ condition_id }))
    }));

    const protocolResponse = service.request('/api/study/protocol') as {
      protocol: { state: string; locked_at: string | null; locked_by: string | null; conditions: Array<{ condition_id: string }> };
    };
    expect(protocolResponse.protocol.state).toBe('locked');
    expect(protocolResponse.protocol.locked_at).toBe('2026-09-02T00:00:00Z');
    expect(protocolResponse.protocol.locked_by).toBe('OP-10');
    expect(protocolResponse.protocol.conditions).toHaveLength(10);
    expect(() => service.request('/api/study/protocol', {
      method: 'PUT',
      body: JSON.stringify({ state: 'draft' })
    })).toThrow('locked');
  });

  it('supports sandbox parity for PIN reset, preflight canonical IDs, session persistence, P-DEMO status, and objective export', () => {
    const created = service.request('/api/operator-profiles', {
      method: 'POST',
      body: JSON.stringify({ display_name: 'A', initials: 'AB', pin: '123456' })
    }) as { ok: boolean; operator: { operator_id: string }; recovery_code: string };
    expect(created.ok).toBe(true);
    expect(created.recovery_code).toMatch(/^[A-Z2-9]{4}-[A-Z2-9]{4}-[A-Z2-9]{4}$/);

    const reset = service.request('/api/auth/reset-pin', {
      method: 'POST',
      body: JSON.stringify({
        operator_id: created.operator.operator_id,
        recovery_code: created.recovery_code,
        new_pin: '654321'
      })
    }) as { ok: boolean; recovery_code: string };
    expect(reset.ok).toBe(true);
    expect(reset.recovery_code).not.toBe(created.recovery_code);

    const hostReset = service.request('/api/auth/host-reset', {
      method: 'POST',
      body: JSON.stringify({ operator_id: created.operator.operator_id, new_pin: '112233' })
    }) as { ok: boolean; recovery_code: string };
    expect(hostReset.ok).toBe(true);

    const preflight = service.request('/api/preflight') as { checks: Array<{ id: string; status: string; detail?: string }> };
    expect(preflight.checks.every(c => (c.status === 'ok' || c.status === 'warn') && Boolean(c.detail))).toBe(true);
    expect(preflight.checks.map(c => c.id)).toContain('firmware_file_present');

    const updatedDemo = service.request('/api/participants/P-DEMO', {
      method: 'PUT',
      body: JSON.stringify({ status: 'completed' })
    }) as { ok: boolean; profile: { status: string } };
    expect(updatedDemo.profile.status).toBe('completed');
    const participants = service.request('/api/participants') as { participants: Array<{ participant_id: string; status: string }> };
    expect(participants.participants.find(p => p.participant_id === 'P-DEMO')?.status).toBe('completed');

    const allocated = service.request('/api/study/attempts', {
      method: 'POST',
      body: JSON.stringify({ attempt_type: 'no_subject', condition_id: 'd060_none', status: 'allocated' })
    }) as { attempt: { terminal: boolean } };
    expect(allocated.attempt.terminal).toBe(false);

    service.request('/api/sessions/sandbox_s1/notes', {
      method: 'PUT',
      body: JSON.stringify({ review_summary: 'Persisted review' })
    });
    expect(service.request('/api/sessions/sandbox_s1/notes')).toMatchObject({
      session_id: 'sandbox_s1',
      review_summary: 'Persisted review'
    });

    service.request('/api/sessions/sandbox_s1/signoff', {
      method: 'PUT',
      body: JSON.stringify({ operator_name: 'Jane Doe', initials: 'JD', validation_comment: 'Valid' })
    });
    expect(service.request('/api/sessions/sandbox_s1/signoff')).toMatchObject({
      session_id: 'sandbox_s1',
      operator_name: 'Jane Doe',
      initials: 'JD'
    });

    service.request('/api/sessions/sandbox_s1/tags', {
      method: 'PUT',
      body: JSON.stringify({ tags: ['clean'] })
    });
    expect(service.request('/api/sessions/sandbox_s1/summary')).toMatchObject({ tags: ['clean'] });

    expect(service.request('/api/sessions/sandbox_s1/data')).toMatchObject({
      ok: true,
      session_id: 'sandbox_s1',
      rows: expect.arrayContaining([expect.objectContaining({ timestamp_s: 0, timestamp_ms: 0 })])
    });

    expect(service.request('/api/update/manifest')).toMatchObject({ product_version: expect.any(String) });
    expect(service.request('/api/serial/ports')).toMatchObject({ ok: true, ports: expect.any(Array) });
    expect(service.request('/api/trainer/log')).toMatchObject({ ok: true, lines: expect.any(Array) });
    expect(service.request('/api/help/schema')).toMatchObject({ ok: true });
    expect(service.request('/api/server-info')).toMatchObject({ ok: true, bind_mode: 'local' });
    expect(service.request('/api/session/buffer')).toMatchObject({ ok: true });
    expect(service.request('/api/sessions/sandbox_s1/analyse', { method: 'POST' })).toMatchObject({ ok: true, status: 'complete' });
    expect(service.request('/api/sessions/sandbox_s1/files/radar.csv')).toMatchObject({ ok: true, filename: 'radar.csv' });
    expect(String(service.request('/api/report/export?session=sandbox_s1'))).toContain('<!doctype html>');

    service.request('/api/sessions/sandbox_dup/references', {
      method: 'POST',
      body: JSON.stringify({ kind: 'rr_observer', observer_id: 'OBS-1', value: 15 })
    });
    expect(() => service.request('/api/sessions/sandbox_dup/references', {
      method: 'POST',
      body: JSON.stringify({ kind: 'rr_observer', observer_id: 'OBS-1', value: 16 })
    })).toThrow('duplicate rr_observer');

    const exported = service.request('/api/study/objectives/objective_1_rr/export?format=latex') as { ok: boolean; content: string };
    expect(exported.ok).toBe(true);
    expect(exported.content).toContain('% SANDBOX DEMO DATA — NOT FOR MANUSCRIPT SUBMISSION');
  });

  it('matches backend schema_version constants and persists /api/session/annotations in memory', () => {
    const trainingStatus = service.request('/api/sessions/sandbox_s1/training/status') as { schema_version: string };
    expect(trainingStatus.schema_version).toBe('rvt-training-progress-v12.0');

    const buffer = service.request('/api/session/buffer?seconds=30') as { schema_version: string };
    expect(buffer.schema_version).toBe('rvt-live-events-v12.0');

    sessionStore.currentSessionId.set('sandbox_ann_1');
    const saved = service.request('/api/session/annotations', {
      method: 'POST',
      body: JSON.stringify({
        action: 'upsert',
        chart_key: 'hr',
        annotation: { id: 'ann-1', label: 'Movement', xPct: 0.25 }
      })
    }) as { ok: boolean; entry: { id: string; chart_key: string; label: string } };
    expect(saved.ok).toBe(true);
    expect(saved.entry).toMatchObject({ id: 'ann-1', chart_key: 'hr', label: 'Movement' });

    const loaded = service.request('/api/sessions/sandbox_ann_1/annotations') as {
      schema_version: string;
      session_id: string;
      annotations: Array<{ id: string; chart_key: string; label: string }>;
    };
    expect(loaded.schema_version).toBe('rvt-chart-annotations-v12.0');
    expect(loaded.session_id).toBe('sandbox_ann_1');
    expect(loaded.annotations).toHaveLength(1);
    expect(loaded.annotations[0]).toMatchObject({ id: 'ann-1', chart_key: 'hr', label: 'Movement' });

    service.request('/api/session/annotations', {
      method: 'POST',
      body: JSON.stringify({
        action: 'delete',
        chart_key: 'hr',
        annotation: { id: 'ann-1' }
      })
    });
    const afterDelete = service.request('/api/sessions/sandbox_ann_1/annotations') as {
      annotations: Array<{ id: string }>;
    };
    expect(afterDelete.annotations).toEqual([]);
  });
});

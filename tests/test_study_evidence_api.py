"""Focused HTTP contracts for versioned study-control evidence routes."""

from __future__ import annotations

import http.client
import json
import threading
from pathlib import Path

import pytest

import rvt_trainer.monolith as monolith
from rvt_trainer.monolith import _ControlServer
from rvt_trainer.session.study_contract import create_participant_profile
from rvt_trainer.session.study_evidence import (
    CONDITIONS,
    _validate_completed_job_artifacts,
    create_analysis_job,
    load_analysis_job,
    load_protocol,
    save_protocol,
    schedule_for_participant,
)
from rvt_trainer.session.study_objectives import study_objectives_payload


def _request(
    control: _ControlServer,
    method: str,
    path: str,
    payload: dict | None = None,
) -> tuple[int, dict]:
    body = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if body is not None else {}
    conn = http.client.HTTPConnection(
        "127.0.0.1",
        control.httpd.server_port,
        timeout=5,
    )
    try:
        conn.request(method, path, body=body, headers=headers)
        response = conn.getresponse()
        return response.status, json.loads(response.read())
    finally:
        conn.close()


@pytest.fixture
def study_server(tmp_path: Path):
    sessions_root = tmp_path / "sessions"
    sessions_root.mkdir()
    create_participant_profile(str(sessions_root), {})
    (sessions_root / "s01").mkdir()
    control = _ControlServer(
        "127.0.0.1",
        0,
        str(sessions_root),
        bind_mode="local",
        mock=True,
    )
    control.start()
    try:
        yield control
    finally:
        control.stop()


def test_protocol_schedule_and_no_subject_attempt_contract(study_server: _ControlServer):
    status, objectives_payload = _request(study_server, "GET", "/api/study/objectives")
    assert status == 200
    assert objectives_payload["schema_version"] == "rvt-study-objectives-v16.6.5"
    assert objectives_payload["product_version"] == "16.10.0"
    assert len(objectives_payload["thesis_objectives"]) == 4
    assert [item["phase"] for item in objectives_payload["thesis_objectives"]] == ["design", "build", "integrate", "test"]
    assert len(objectives_payload["objectives"]) == 4
    assert all(
        item["thesis_objective"] == 4 and item["manuscript_section"] == "II-F"
        for item in objectives_payload["objectives"]
    )

    status, response = _request(study_server, "GET", "/api/study/protocol")
    assert status == 200
    assert response["protocol"]["schema_version"] == "rvt-study-protocol-v2"
    assert response["protocol"]["protocol_id"] == "RVT-THESIS-16.5.9"

    status, readiness = _request(study_server, "GET", "/api/study/readiness")
    assert status == 200
    assert readiness["authorized"] is False
    assert readiness["plan_status"] == "draft"
    assert "authorization_record_missing_or_invalid" in readiness["blockers"]

    status, response = _request(
        study_server,
        "PUT",
        "/api/study/protocol",
        {"state": "locked", "actor": "OP-001"},
    )
    assert status == 400
    assert response["error"]["code"] == "INVALID_STUDY_PROTOCOL"

    status, response = _request(
        study_server,
        "PUT",
        "/api/study/protocol",
        {
            "state": "locked",
            "actor": "OP-001",
            "no_subject": {
                "trial_count": 72,
                "planned_duration_s": 150,
                "frozen_configuration": {
                    "firmware": "v16.5.12",
                    "artifact_rules": "frozen-rules-1",
                    "alert_threshold": 0.8,
                },
            },
        },
    )
    assert status == 200
    assert response["protocol"]["state"] == "locked"

    status, response = _request(
        study_server,
        "GET",
        "/api/study/schedule?participant_id=P-001",
    )
    assert status == 200
    assert response["participant_id"] == "P-001"
    assert len(response["entries"]) == 10
    assert {tuple(entry["trial_numbers"]) for entry in response["entries"]} == {
        (1, 2, 3)
    }

    status, response = _request(
        study_server,
        "POST",
        "/api/study/attempts",
        {
            "attempt_type": "no_subject",
            "condition_id": "d060_none",
            "trial_number": 1,
            "status": "completed",
        },
    )
    assert status == 412
    assert response["error"]["code"] == "STUDY_COLLECTION_NOT_AUTHORIZED"

    status, matrix = _request(
        study_server,
        "GET",
        "/api/study/completion-matrix",
    )
    assert status == 200
    assert matrix["no_subject_attempt_count"] == 0

    status, participants_payload = _request(study_server, "GET", "/api/participants")
    assert status == 200
    assert participants_payload["participants"][0]["expected_trials"] == 30

    status, response = _request(study_server, "POST", "/api/participants", {})
    assert status == 412
    assert response["error"]["code"] == "STUDY_COLLECTION_NOT_AUTHORIZED"


def test_reference_adjudication_analysis_and_objective_report_contract(
    study_server: _ControlServer,
    monkeypatch: pytest.MonkeyPatch,
):
    monkeypatch.setattr(monolith, "_require_collection_authorization", lambda _root: {"authorized": True})
    for observer_id, value in (("OBS-A", 15), ("OBS-B", 16)):
        status, response = _request(
            study_server,
            "POST",
            "/api/sessions/s01/references",
            {
                "kind": "rr_observer",
                "observer_id": observer_id,
                "value": value,
                "unit": "breaths/min",
                "duration_s": 150,
            },
        )
        assert status == 201
        assert response["session_id"] == "s01"

    status, response = _request(
        study_server,
        "POST",
        "/api/sessions/s01/references",
        {
            "kind": "rr_observer",
            "observer_id": "OBS-A",
            "value": 16,
            "unit": "breaths/min",
            "duration_s": 150,
        },
    )
    assert status == 400
    assert "duplicate rr_observer" in response["error"]["message"]

    status, response = _request(
        study_server,
        "POST",
        "/api/sessions/s01/references/rr-adjudication",
        {"final_value": 15.5, "rationale": "dual-observer review"},
    )
    assert status == 200
    assert response["rr_adjudication"]["final_value"] == 15.5

    status, response = _request(
        study_server,
        "GET",
        "/api/sessions/s01/references",
    )
    assert status == 200
    assert response["session_id"] == "s01"
    assert len(response["references"]) == 2
    assert response["rr_adjudication"]["locked_at"]

    status, response = _request(
        study_server,
        "POST",
        "/api/study/analysis",
        {"objective_id": "objective_1_rr", "model_family": "gbr"},
    )
    assert status == 202
    job_id = response["job"]["job_id"]
    assert response["job"]["schema_version"] == "rvt-study-analysis-v1"
    assert response["job"]["model_family"] == "gradient_boosting"

    status, response = _request(
        study_server,
        "GET",
        f"/api/study/analysis/{job_id}",
    )
    assert status == 200
    assert response["job"]["job_id"] == job_id

    status, response = _request(study_server, "GET", "/api/study/analysis?limit=5")
    assert status == 200
    assert response["jobs"][0]["job_id"] == job_id

    status, response = _request(
        study_server,
        "GET",
        "/api/study/objectives/objective_1_rr/report",
    )
    assert status == 200
    assert response["objective_id"] == "objective_1_rr"
    assert response["status"] == "inconclusive"
    assert response["provenance"]["product_version"] == "16.10.0"

    status, tex_export = _request(
        study_server,
        "GET",
        "/api/study/objectives/objective_1_rr/export?format=latex",
    )
    assert status == 200
    assert tex_export["ok"] is True
    assert tex_export["format"] == "latex"
    assert tex_export["filename"] == "objective_1_rr_summary.tex"
    assert "\\begin{table}[!t]" in tex_export["content"]
    assert "inconclusive" in tex_export["content"]

    status, csv_export = _request(
        study_server,
        "GET",
        "/api/study/objectives/objective_1_rr/export?format=csv",
    )
    assert status == 200
    assert csv_export["ok"] is True
    assert csv_export["format"] == "csv"
    assert csv_export["filename"] == "objective_1_rr_summary.csv"
    assert "condition_id,distance_m,barrier_type" in csv_export["content"]
    assert "d100_none,1.0,none,primary" in csv_export["content"]

    status, bad_export = _request(
        study_server,
        "GET",
        "/api/study/objectives/objective_1_rr/export?format=pdf",
    )
    assert status == 400
    assert bad_export["error"]["code"] == "VALIDATION_FAILED"


def test_study_evidence_routes_are_operator_protected(study_server: _ControlServer):
    from rvt_trainer.api.route_registry import match_route
    from rvt_trainer.api.route_registry.types import AuthPolicy

    cases = (
        ("GET", "/api/study/protocol"),
        ("GET", "/api/study/readiness"),
        ("PUT", "/api/study/protocol"),
        ("GET", "/api/study/schedule"),
        ("POST", "/api/sessions/s01/references"),
        ("GET", "/api/sessions/s01/references"),
        ("POST", "/api/sessions/s01/references/rr-adjudication"),
        ("POST", "/api/study/analysis"),
        ("GET", "/api/study/analysis"),
        ("GET", "/api/study/analysis/JOB-1"),
        ("DELETE", "/api/study/analysis/JOB-1"),
        ("GET", "/api/study/objectives/objective_1_rr/report"),
        ("GET", "/api/study/objectives/objective_1_rr/export"),
    )
    for method, path in cases:
        route = match_route(method, path)
        assert route is not None
        assert route.auth is AuthPolicy.OPERATOR


def test_analysis_worker_exception_becomes_durable_failed_job(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
):
    sessions_root = tmp_path / "sessions"
    sessions_root.mkdir()
    job = create_analysis_job(
        str(sessions_root),
        {"objective_id": "objective_1_rr", "model_family": "gbr"},
    )
    semaphore = threading.BoundedSemaphore(1)
    monkeypatch.setattr(monolith, "_STUDY_ANALYSIS_SEMAPHORE", semaphore)

    def fail_before_inner_worker_guard(_sessions_root: str, _job_id: str) -> None:
        raise RuntimeError("synthetic top-level worker failure")

    monkeypatch.setattr(
        monolith,
        "_run_study_analysis_job_once",
        fail_before_inner_worker_guard,
    )
    monolith._run_study_analysis_job(str(sessions_root), str(job["job_id"]))

    persisted = load_analysis_job(str(sessions_root), job["job_id"])
    assert persisted is not None
    assert persisted["status"] == "failed"
    assert persisted["completed_at"]
    assert persisted["error"] == "RuntimeError: synthetic top-level worker failure"
    assert "failed before terminal state" in persisted["last_line"]
    assert semaphore.acquire(blocking=False) is True
    semaphore.release()


def test_completed_job_promotion_rejects_report_manifest_identity_mismatch(tmp_path: Path):
    sessions_root = tmp_path / "sessions"
    output_dir = sessions_root / "study_analysis" / "job-1"
    output_dir.mkdir(parents=True)
    identity = {
        "run_product_version": "16.6.3",
        "analysis_plan_id": "RVT-STA-PLAN-16.5.8",
        "analysis_plan_sha256": "a" * 64,
        "study_protocol_id": "RVT-THESIS-16.5.9",
        "study_session_schema_version": "rvt-study-session-v16.5.9",
    }
    (output_dir / "confirmatory_run_manifest.json").write_text(
        json.dumps(
            {
                **identity,
                "analysis_job_id": "job-1",
                "model_family": "gradient_boosting",
                "targets": ["rr"],
                "source_commit": "c" * 40,
                "folds": {"complete": True},
            }
        ),
        encoding="utf-8",
    )
    (output_dir / "statistical_report.json").write_text(
        json.dumps(
            {
                "confirmatory": True,
                "provenance": {**identity, "analysis_plan_sha256": "b" * 64},
            }
        ),
        encoding="utf-8",
    )

    valid, reasons, *_ = _validate_completed_job_artifacts(
        {
            "job_id": "job-1",
            "output_dir": str(output_dir),
            "model_family": "gradient_boosting",
            "statistics_status": "completed",
            "objective_id": "objective_1_rr",
            "request": {"confirmatory": True},
        },
        sessions_root=str(sessions_root),
        product_version="16.6.3",
    )

    assert valid is False
    assert "statistical_report_identity_mismatch" in {
        reason["reason"] for reason in reasons
    }


def test_study_objectives_payload_deep_copies_nested_lists():
    first = study_objectives_payload()
    first["objectives"][0]["required_routes"].append("/api/mutated")
    first["thesis_objectives"][0]["manuscript_sections"].append("IX")

    second = study_objectives_payload()
    assert "/api/mutated" not in second["objectives"][0]["required_routes"]
    assert "IX" not in second["thesis_objectives"][0]["manuscript_sections"]


def test_legacy_six_condition_protocol_and_schedule_normalize_to_ten(tmp_path: Path):
    sessions_root = tmp_path / "sessions"
    sessions_root.mkdir()
    legacy_six = [
        "d060_none",
        "d080_none",
        "d100_none",
        "d060_cardboard",
        "d080_cardboard",
        "d100_cardboard",
    ]

    # Legacy draft protocol normalizes to the 10 canonical conditions on load.
    (sessions_root / "study_protocol.json").write_text(
        json.dumps(
            {
                "schema_version": "rvt-study-protocol-v2",
                "state": "draft",
                "randomization_seed": "seed-v1",
                "conditions": [{"condition_id": cid} for cid in legacy_six],
            }
        ),
        encoding="utf-8",
    )
    loaded_draft = load_protocol(str(sessions_root))
    assert [item["condition_id"] for item in loaded_draft["conditions"]] == list(CONDITIONS)

    # Cached 6-entry or mismatched-seed schedule regenerates to 10 canonical conditions.
    (sessions_root / "study_schedules.json").write_text(
        json.dumps(
            {
                "P-001": {
                    "ok": True,
                    "participant_id": "P-001",
                    "entries": [{"condition_id": cid} for cid in legacy_six],
                }
            }
        ),
        encoding="utf-8",
    )
    regenerated = schedule_for_participant(str(sessions_root), "P-001")
    assert len(regenerated["entries"]) == 10
    assert {entry["condition_id"] for entry in regenerated["entries"]} == set(CONDITIONS)

    # Reject duplicate/incomplete condition sets on save_protocol.
    with pytest.raises(ValueError, match="ten canonical condition IDs"):
        save_protocol(
            str(sessions_root),
            {"conditions": [{"condition_id": cid} for cid in legacy_six]},
        )
    duplicate_ten = [{"condition_id": CONDITIONS[0]} for _ in range(10)]
    with pytest.raises(ValueError, match="ten canonical condition IDs"):
        save_protocol(str(sessions_root), {"conditions": duplicate_ten})

    # Locked legacy protocol on disk is preserved unchanged.
    locked_conditions = [{"condition_id": cid} for cid in legacy_six]
    (sessions_root / "study_protocol.json").write_text(
        json.dumps(
            {
                "schema_version": "rvt-study-protocol-v2",
                "state": "locked",
                "conditions": locked_conditions,
            }
        ),
        encoding="utf-8",
    )
    loaded_locked = load_protocol(str(sessions_root))
    assert loaded_locked["state"] == "locked"
    assert loaded_locked["conditions"] == locked_conditions


def test_analysis_worker_honors_owning_module_patches_when_monolith_loaded(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
):
    from rvt_trainer.session import analysis_jobs

    assert monolith._run_study_analysis_job is analysis_jobs._run_study_analysis_job
    sessions_root = tmp_path / "sessions"
    sessions_root.mkdir()
    job = create_analysis_job(
        str(sessions_root),
        {"objective_id": "objective_1_rr", "model_family": "gbr"},
    )
    patched_semaphore = threading.BoundedSemaphore(1)
    monkeypatch.setattr(analysis_jobs, "_STUDY_ANALYSIS_SEMAPHORE", patched_semaphore)
    calls: list[tuple[str, str]] = []

    def patched_run_once(root: str, job_id: str) -> None:
        calls.append((root, job_id))
        raise RuntimeError("owning-module worker patch invoked")

    monkeypatch.setattr(analysis_jobs, "_run_study_analysis_job_once", patched_run_once)
    analysis_jobs._run_study_analysis_job(str(sessions_root), str(job["job_id"]))

    assert calls == [(str(sessions_root), str(job["job_id"]))]
    persisted = load_analysis_job(str(sessions_root), job["job_id"])
    assert persisted is not None
    assert persisted["status"] == "failed"
    assert persisted["error"] == "RuntimeError: owning-module worker patch invoked"
    assert patched_semaphore.acquire(blocking=False) is True
    patched_semaphore.release()


def test_temperature_reference_rejects_cardboard_session_even_if_client_spoofs_none(
    study_server: _ControlServer,
    tmp_path: Path,
):
    sessions_root = Path(study_server.sessions_root)
    cardboard_manifest = sessions_root / "s_cb_manifest"
    cardboard_manifest.mkdir()
    (cardboard_manifest / "session_manifest.json").write_text(
        json.dumps({"barrier_type": "cardboard", "condition_id": "d060_cardboard"}),
        encoding="utf-8",
    )

    cardboard_condition_only = sessions_root / "s_cb_cond"
    cardboard_condition_only.mkdir()
    (cardboard_condition_only / "session_summary.json").write_text(
        json.dumps({"condition_id": "d100_cardboard"}),
        encoding="utf-8",
    )

    for sid, body in (
        ("s_cb_manifest", {"kind": "temperature", "value": 36.5, "barrier_type": "none"}),
        ("s_cb_cond", {"kind": "temperature", "value": 36.5}),
    ):
        status, resp = _request(
            study_server,
            "POST",
            f"/api/sessions/{sid}/references",
            body,
        )
        assert status == 400
        assert resp["error"]["code"] == "INVALID_REFERENCE_EVIDENCE"
        assert "unobstructed trials" in resp["error"]["message"]

    allowed_session = sessions_root / "s_none_ok"
    allowed_session.mkdir()
    (allowed_session / "session_manifest.json").write_text(
        json.dumps({"barrier_type": "none", "condition_id": "d060_none"}),
        encoding="utf-8",
    )
    status, resp = _request(
        study_server,
        "POST",
        "/api/sessions/s_none_ok/references",
        {"kind": "temperature", "value": 36.5},
    )
    assert status == 201
    assert len(resp["references"]) == 1

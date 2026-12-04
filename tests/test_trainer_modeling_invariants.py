"""Leakage and group-disjointness invariants for the ML evaluation pipeline."""

from __future__ import annotations

import types
from pathlib import Path

import numpy as np
import pandas as pd

from rvt_trainer.modeling import (
    MODEL_FAMILY_GRADIENT_BOOSTING,
    _run_loso_evaluation,
    build_causal_windows,
    chronological_split_single_session,
    split_sessions,
    split_three_way,
)


def _synthetic_session_frame(session_ids: list[str], rows_per_session: int = 35, *, with_study_cols: bool = False) -> pd.DataFrame:
    frames = []
    for s_idx, sid in enumerate(session_ids):
        t = np.arange(rows_per_session, dtype=float)
        hr_sig = 68.0 + 4.0 * np.sin(t / 4.0 + s_idx) + 0.5 * (t / rows_per_session)
        rr_sig = 15.0 + 1.5 * np.cos(t / 5.0 + s_idx)
        base_dict: dict[str, object] = {
            "session_id": sid,
            "timestamp_s": t,
            "ref_hr": hr_sig + 1.0,
            "ref_rr": rr_sig + 0.3,
            "reported_hr_mean": hr_sig,
            "reported_rr_mean": rr_sig,
            "raw_hr_mean": hr_sig + 0.4,
            "raw_rr_mean": rr_sig + 0.1,
            "raw_rr_effective_mean": rr_sig + 0.1,
            "candidate_hr_mean": hr_sig + 0.2,
            "candidate_rr_mean": rr_sig + 0.05,
            "candidate_hr_conf_mean": np.linspace(0.6, 0.9, rows_per_session),
            "candidate_rr_conf_mean": np.linspace(0.6, 0.9, rows_per_session),
            "pqi_heart_mean": np.linspace(0.65, 0.92, rows_per_session),
            "pqi_breath_mean": np.linspace(0.65, 0.92, rows_per_session),
            "hr_confidence_mean": np.linspace(0.6, 0.9, rows_per_session),
            "hr_valid_frac": np.ones(rows_per_session),
            "rr_valid_frac": np.ones(rows_per_session),
            "logged_hr_valid_mean": np.ones(rows_per_session),
            "logged_rr_valid_mean": np.ones(rows_per_session),
            "phase_warmup_complete_mean": np.ones(rows_per_session),
            "phase_valid_run_len_mean": np.full(rows_per_session, 20.0),
            "rr_source_latched_ok_mean": np.ones(rows_per_session),
            "rr_source_current_ok_mean": np.ones(rows_per_session),
            "rr_phase_backed_publish_ready_mean": np.ones(rows_per_session),
            "trusted_hr_fresh_mean": np.ones(rows_per_session),
            "trusted_rr_fresh_mean": np.ones(rows_per_session),
            "raw_hr_corrected_mean": hr_sig + 0.3,
            "hr_spec_bpm_mean": hr_sig + 0.2,
            "hr_zc_bpm_mean": hr_sig - 0.2,
            "hr_triple_agree_mean": np.ones(rows_per_session),
            "rr_triple_agree_mean": np.ones(rows_per_session),
        }
        if with_study_cols:
            pid = f"P-{(s_idx % 3) + 1:03d}"
            base_dict.update({
                "participant_id": pid,
                "trial_id": f"T-{s_idx + 1:03d}",
                "condition_id": "d060_none",
                "distance_m": 0.6,
                "barrier_type": "none",
                "trial_number": s_idx + 1,
                "planned_duration_s": 150.0,
                "study_classification": "confirmatory",
                "confirmatory_eligible": True,
            })
        frames.append(pd.DataFrame(base_dict))
    return pd.concat(frames, ignore_index=True)


def test_build_causal_windows_never_leaks_future_rows():
    rng = np.random.default_rng(42)
    base = rng.normal(size=(24, 3)).astype(np.float32)
    sessions = ["s01"] * 24
    expected_windows, _ = build_causal_windows(base, sessions, window_size=6)

    for endpoint in (0, 3, 5, 11, 22):
        corrupted = base.copy()
        corrupted[endpoint + 1 :] = 99_999.0
        corrupted_windows, _ = build_causal_windows(corrupted, sessions, window_size=6)
        np.testing.assert_array_equal(corrupted_windows[endpoint], expected_windows[endpoint])


def test_build_causal_windows_never_crosses_session_boundary():
    s1 = np.full((5, 2), 100.0, dtype=np.float32)
    s2 = np.arange(10, dtype=np.float32).reshape(5, 2) - 500.0
    features = np.vstack([s1, s2])
    windows, _ = build_causal_windows(features, ["s1"] * 5 + ["s2"] * 5, window_size=4)

    for idx in range(5, 10):
        assert np.all(windows[idx] < -400.0)
    np.testing.assert_array_equal(windows[5], np.vstack([s2[0], s2[0], s2[0], s2[0]]))


def test_chronological_split_single_session_enforces_purge_gap():
    df = pd.DataFrame({
        "session_id": ["s1"] * 120,
        "timestamp_s": np.arange(120, dtype=float),
        "value": np.linspace(60.0, 90.0, 120),
    })
    train_df, val_df = chronological_split_single_session(df, val_ratio=0.2, purge_gap_s=10.0)
    assert val_df["timestamp_s"].min() > train_df["timestamp_s"].max() + 10.0


def test_session_splits_keep_every_session_strictly_on_one_side():
    df = _synthetic_session_frame(["s1", "s2", "s3", "s4"], rows_per_session=15)

    tr2, va2 = split_sessions(df, val_ratio=0.2, purge_gap_s=10.0)
    assert set(tr2["session_id"]).isdisjoint(set(va2["session_id"]))
    assert set(tr2["session_id"]) | set(va2["session_id"]) == {"s1", "s2", "s3", "s4"}
    assert len(tr2) + len(va2) == len(df)

    tr3, st3, te3, _ = split_three_way(df, test_ratio=0.2, early_stop_ratio=0.2, purge_gap_s=10.0)
    sets = [set(tr3["session_id"]), set(st3["session_id"]), set(te3["session_id"])]
    assert sets[0].isdisjoint(sets[1]) and sets[0].isdisjoint(sets[2]) and sets[1].isdisjoint(sets[2])
    assert sets[0] | sets[1] | sets[2] == {"s1", "s2", "s3", "s4"}
    assert len(tr3) + len(st3) + len(te3) == len(df)


def _loso_args(out_dir: Path) -> types.SimpleNamespace:
    return types.SimpleNamespace(
        model_family=MODEL_FAMILY_GRADIENT_BOOSTING,
        feature_mode="core",
        max_nan_frac=0.95,
        min_variance=1e-9,
        allow_policy_features=False,
        val_ratio=0.2,
        early_stop_ratio=0.2,
        purge_gap_s=2.0,
        random_state=7,
        sample_weight_mode="none",
        disable_early_stopping=True,
        early_stop_strategy="val_best",
        slew_limit_hr_per_s=2.0,
        slew_limit_rr_per_s=1.0,
        out=str(out_dir),
    )


def test_loso_evaluation_keeps_holdout_group_disjoint_and_emits_oof(tmp_path: Path):
    params = {"n_estimators": 5, "early_stop_max_estimators": 5, "max_depth": 2, "learning_rate": 0.1, "subsample": 1.0}

    # Case 1: session-grouped LOSO when study metadata is absent
    sess_out = tmp_path / "loso_sessions"
    sess_out.mkdir()
    df_sess = _synthetic_session_frame(["s1", "s2", "s3"], rows_per_session=35, with_study_cols=False)
    res_sess = _run_loso_evaluation(df_sess, _loso_args(sess_out), params, ["hr", "rr"])
    assert res_sess["enabled"] is True
    assert res_sess["complete"] is True
    assert res_sess["mode"] == "leave_one_session_out"
    oof_sess = pd.read_csv(res_sess["outer_oof_predictions"]["path"])
    assert set(oof_sess["outer_holdout_group"]) == {"s1", "s2", "s3"}
    assert (oof_sess["outer_holdout_group"] == oof_sess["session_id"]).all()

    # Case 2: participant-disjoint LOSO with multiple sessions per participant
    part_out = tmp_path / "loso_participants"
    part_out.mkdir()
    df_part = _synthetic_session_frame(["s1", "s2", "s3", "s4"], rows_per_session=35, with_study_cols=True)
    res_part = _run_loso_evaluation(df_part, _loso_args(part_out), params, ["hr", "rr"])
    assert res_part["enabled"] is True
    assert res_part["complete"] is True
    assert res_part["mode"] == "leave_one_participant_out"
    oof_part = pd.read_csv(res_part["outer_oof_predictions"]["path"])
    assert set(oof_part["outer_holdout_group"]) == {"P-001", "P-002", "P-003"}
    assert (oof_part["outer_holdout_group"] == oof_part["participant_id"]).all()
    assert set(oof_part["session_id"]) == {"s1", "s2", "s3", "s4"}

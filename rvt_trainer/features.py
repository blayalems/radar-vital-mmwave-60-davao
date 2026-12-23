"""Temporal feature engineering and ML feature-schema leakage firewall."""

from __future__ import annotations

import hashlib
import json
from typing import TYPE_CHECKING, Any, Dict, Iterable, List, Sequence, Tuple

if TYPE_CHECKING:
    import numpy as np
    import pandas as pd

from rvt_trainer.constants import FEATURE_SCHEMA_VERSION, safe_series

TEMPORAL_BASE_COLS_CORE = [
    "reported_hr_mean", "reported_rr_mean", "raw_hr_mean", "raw_rr_mean", "raw_rr_effective_mean",
    "candidate_hr_mean", "candidate_rr_mean", "candidate_hr_conf_mean", "candidate_rr_conf_mean",
    "candidate_hr_minus_reported_hr_mean", "candidate_rr_minus_reported_hr_mean",
    "candidate_hr_minus_raw_hr_mean", "candidate_rr_minus_raw_rr_mean",
    "candidate_hr_minus_raw_hr_corrected_mean", "candidate_rr_minus_raw_rr_effective_mean",
    "pqi_heart_mean", "pqi_breath_mean", "hr_confidence_mean",
    "hr_valid_frac", "rr_valid_frac", "hr_triple_agree_mean", "rr_triple_agree_mean",
]

TEMPORAL_BASE_COLS_FULL = TEMPORAL_BASE_COLS_CORE + [
    "reported_distance_cm_mean", "reflector_distance_cm_mean", "dist_sd_cm_mean",
    "heart_phase_mean", "breath_phase_mean",
    "heart_phase_excursion", "breath_phase_excursion",
    "harmonic_mode_max", "session_phase_mean", "session_phase_last", "phase_valid_this_frame_mean",
    "current_clutter_alpha_mean", "current_clutter_alpha_last",
    "num_targets_mean", "max_dop_abs_mean", "max_dop_speed_cms_mean", "primary_dop_mean", "primary_dop_speed_cms_mean",
    "doppler_motion_mean", "cluster_anomaly_mean", "use_fast_path_mean",
]

BASE_FEATURES_CORE = [
    "heart_phase_dom_freq_hz", "heart_phase_band_contrast",
    "breath_phase_dom_freq_hz", "breath_phase_band_contrast",
    "reported_hr_mean", "reported_hr_std", "reported_hr_median",
    "reported_rr_mean", "reported_rr_std", "reported_rr_median",
    "candidate_hr_mean", "candidate_hr_std", "candidate_hr_median",
    "candidate_rr_mean", "candidate_rr_std", "candidate_rr_median",
    "candidate_hr_conf_mean", "candidate_hr_conf_std", "candidate_hr_conf_max",
    "candidate_rr_conf_mean", "candidate_rr_conf_std", "candidate_rr_conf_max",
    "candidate_hr_minus_reported_hr_mean", "candidate_hr_minus_reported_hr_std",
    "candidate_rr_minus_reported_rr_mean", "candidate_rr_minus_reported_rr_std",
    "candidate_hr_minus_raw_hr_mean", "candidate_hr_minus_raw_hr_std",
    "candidate_rr_minus_raw_rr_mean", "candidate_rr_minus_raw_rr_std",
    "candidate_hr_minus_raw_hr_corrected_mean", "candidate_hr_minus_raw_hr_corrected_std",
    "candidate_rr_minus_raw_rr_effective_mean", "candidate_rr_minus_raw_rr_effective_std",
    "raw_hr_mean", "raw_hr_std", "raw_rr_mean", "raw_rr_std", "raw_rr_effective_mean", "raw_rr_effective_std",
    "hr_zc_bpm_mean", "hr_zc_bpm_std", "hr_zc_conf_mean",
    "hr_spec_bpm_mean", "hr_spec_bpm_std", "hr_spec_mag_mean",
    "rr_zc_bpm_mean", "rr_zc_bpm_std", "rr_zc_conf_mean",
    "rr_spec_bpm_mean", "rr_spec_bpm_std", "rr_spec_conf_mean",
    "pqi_heart_mean", "pqi_heart_std", "pqi_heart_max",
    "pqi_breath_mean", "pqi_breath_std", "pqi_breath_max",
    "hr_confidence_mean", "hr_confidence_std", "hr_confidence_max",
    "reported_distance_cm_mean", "reflector_distance_cm_mean", "dist_sd_cm_mean",
    "hr_state_last", "ghost_suspect_mean", "human_detected_mean", "radar_is_present_mean",
    "hr_valid_frac", "rr_valid_frac", "hr_valid_count", "rr_valid_count",
    "samples_per_sec",
    "phase_fresh_mean", "trusted_vital_fresh_mean",
    "harmonic_mode_mean", "harmonic_mode_max", "session_phase_mean", "session_phase_last",
    "phase_valid_this_frame_mean", "current_clutter_alpha_mean", "current_clutter_alpha_last",
    "hr_triple_agree_mean", "rr_triple_agree_mean",
    "harm_rr_raw_harmonic", "harm_hr_arbiter_corrected", "harm_hr_half_rate", "harm_hr_ambiguous",
    "harm_rr_subharmonic", "harm_rr_harmonic",
    "phase_absent", "phase_warmup", "phase_settling", "phase_locked", "phase_post_motion", "phase_leaving",
    "hr_rr_ratio", "pqi_product", "raw_reported_hr_diff", "raw_reported_rr_diff",
    "hr_raw_candidate_delta", "spec_zc_delta", "rr_source_latched_ok_frac", "buffer_zero_injected_mean",
]

BASE_FEATURES_FULL = BASE_FEATURES_CORE + [
    "heart_phase_peak_power", "heart_phase_bandpower",
    "heart_phase_spectral_entropy", "heart_phase_peak_ratio",
    "breath_phase_peak_power", "breath_phase_bandpower",
    "breath_phase_spectral_entropy", "breath_phase_peak_ratio",
    "reported_hr_min", "reported_hr_max", "reported_rr_min", "reported_rr_max",
    "reported_distance_cm_std", "reflector_distance_cm_std", "dist_sd_cm_std",
    "heart_phase_mean", "heart_phase_std", "heart_phase_last", "heart_phase_excursion",
    "breath_phase_mean", "breath_phase_std", "breath_phase_last", "breath_phase_excursion",
    "present_votes_mean", "absent_votes_mean",
    "logged_hr_valid_mean", "logged_rr_valid_mean",
    "point_cloud_ok_mean", "target_info_ok_mean",
    "num_targets_mean", "num_targets_max", "num_targets_last",
    "spatial_source_last", "spatial_age_ms_mean", "spatial_age_ms_last", "position_radius_cm_mean", "position_radius_cm_std", "position_radius_cm_last",
    "max_dop_abs_mean", "max_dop_abs_max", "max_dop_abs_last",
    "max_dop_speed_cms_mean", "max_dop_speed_cms_max", "max_dop_speed_cms_last",
    "doppler_motion_mean", "cluster_anomaly_mean", "multi_target_mean",
    "primary_x_mean", "primary_x_last", "primary_y_mean", "primary_y_last",
    "primary_dop_mean", "primary_dop_last", "primary_dop_speed_cms_mean", "primary_dop_speed_cms_max", "primary_dop_speed_cms_last",
    "primary_cluster_last", "harmonic_mode_max", "harmonic_mode_last",
    "session_phase_mean", "session_phase_last", "phase_valid_this_frame_mean",
    "current_clutter_alpha_mean", "current_clutter_alpha_last", "use_fast_path_mean", "hr_path_source_last",
    "fw_major_last", "fw_sub_last", "fw_mod_last",
]

TEMPORAL_SUFFIXES_CORE = ["lag1", "lag2", "lag5", "d1",
                           "roll3_mean", "roll3_std", "roll5_mean", "roll5_std"]
TEMPORAL_SUFFIXES_FULL = TEMPORAL_SUFFIXES_CORE + ["roll10_mean", "roll10_std"]

TRAINING_EXCLUDE_COLS = {"rr_fundamental_recovery_triggered"}
LABEL_FEATURES = {
    "ref_hr", "ref_rr", "ref_spo2", "ref_pi", "ref_timestamp_s", "ref_dt_s",
}
POLICY_FEATURE_PREFIXES = (
    "reported_hr", "reported_rr", "logged_hr_valid", "logged_rr_valid",
    "allow_logged_hr_vitals", "allow_logged_rr_vitals",
    "trusted_hr_fresh", "trusted_rr_fresh",
    "hr_publish_reason", "rr_publish_reason",
    "hr_gate_reason", "rr_gate_reason",
    "hr_publish_block_stage", "rr_publish_block_stage",
    "hr_publish_source_class", "rr_publish_source_class",
    "rr_source_", "logged_rr_valid_current", "logged_rr_valid_latched",
    "hr_freeze_", "hr_raw_disagree_",
)
POLICY_FEATURE_EXACT = {
    "hr_valid_frac", "rr_valid_frac", "hr_valid_count", "rr_valid_count",
    "phase_backed_publish_ready_mean", "phase_backed_publish_ready_last", "phase_backed_publish_ready_max",
    "logged_hr_quality_gate_mean", "logged_hr_quality_gate_last",
    "logged_rr_quality_gate_mean", "logged_rr_quality_gate_last",
}


def _strip_missing_flag(col: str) -> str:
    text = str(col)
    return text[:-9] if text.endswith("__missing") else text


def _temporal_derivatives(cols: Iterable[str], suffixes: Iterable[str]) -> List[str]:
    out: List[str] = []
    for col in cols:
        for suffix in suffixes:
            out.append(f"{col}_{suffix}")
    return out


def _build_feature_category() -> Dict[str, str]:
    categories: Dict[str, str] = {}
    for col in LABEL_FEATURES:
        categories[col] = "label"
    physio = set(BASE_FEATURES_CORE) | set(BASE_FEATURES_FULL)
    physio |= set(TEMPORAL_BASE_COLS_CORE) | set(TEMPORAL_BASE_COLS_FULL)
    physio |= set(_temporal_derivatives(TEMPORAL_BASE_COLS_CORE, TEMPORAL_SUFFIXES_CORE))
    physio |= set(_temporal_derivatives(TEMPORAL_BASE_COLS_FULL, TEMPORAL_SUFFIXES_FULL))
    for col in sorted(physio):
        categories.setdefault(col, "physio")
    for col in POLICY_FEATURE_EXACT:
        categories[col] = "policy"
    for prefix in POLICY_FEATURE_PREFIXES:
        categories[prefix] = "policy"
        for suffix in ("mean", "std", "min", "max", "median", "last", "sum"):
            categories[f"{prefix}_{suffix}"] = "policy"
    return categories


FEATURE_CATEGORY: Dict[str, str] = _build_feature_category()


def feature_schema_hash() -> str:
    payload = {
        "schema_version": FEATURE_SCHEMA_VERSION,
        "feature_category": FEATURE_CATEGORY,
        "policy_prefixes": POLICY_FEATURE_PREFIXES,
        "policy_exact": sorted(POLICY_FEATURE_EXACT),
        "training_exclude": sorted(TRAINING_EXCLUDE_COLS),
    }
    blob = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(blob).hexdigest()


def feature_category(col: str) -> str:
    base = _strip_missing_flag(col)
    if base in FEATURE_CATEGORY:
        return FEATURE_CATEGORY[base]
    if base in LABEL_FEATURES or base.startswith("ref_"):
        return "label"
    if base in POLICY_FEATURE_EXACT:
        return "policy"
    if any(base == pref or base.startswith(pref + "_") for pref in POLICY_FEATURE_PREFIXES):
        return "policy"
    return "physio"


def policy_feature_columns(cols: Sequence[str]) -> List[str]:
    return [str(c) for c in cols if feature_category(str(c)) == "policy"]


def label_feature_columns(cols: Sequence[str]) -> List[str]:
    return [str(c) for c in cols if feature_category(str(c)) == "label"]


def assert_ml_feature_schema(cols: Sequence[str], *, allow_policy_features: bool = False) -> None:
    labels = label_feature_columns(cols)
    if labels:
        raise ValueError(
            "Label columns are not allowed in the ML feature matrix: "
            + ", ".join(labels[:20])
        )
    policies = policy_feature_columns(cols)
    if policies and not allow_policy_features:
        raise ValueError(
            "Policy/gate columns are blocked by the leakage firewall. "
            "Pass --allow-policy-features only for an explicit ablation. "
            "Blocked: " + ", ".join(policies[:30])
        )


def _to_float64_matrix(df: pd.DataFrame, cols: Sequence[str]) -> np.ndarray:
    import numpy as np
    import pandas as pd

    sub = df.reindex(columns=cols)
    non_num = [c for c in cols if not pd.api.types.is_numeric_dtype(sub[c].dtype)]
    if non_num:
        sub = sub.copy()
        for c in non_num:
            sub[c] = pd.to_numeric(sub[c], errors="coerce")
    return sub.to_numpy(dtype=np.float64, copy=True)


def engineer_temporal_features(df: pd.DataFrame, feature_mode: str = "full") -> pd.DataFrame:
    import numpy as np
    import pandas as pd

    lag_cols = TEMPORAL_BASE_COLS_FULL if feature_mode == "full" else TEMPORAL_BASE_COLS_CORE
    is_full = feature_mode == "full"

    def add_group_features(g: pd.DataFrame) -> pd.DataFrame:
        g = g.sort_values("timestamp_s").copy()
        new_cols: Dict[str, Any] = {}
        rr = safe_series(g, "reported_rr_mean")
        rr_safe = rr.where(rr > 0, np.nan)
        hr_mean = safe_series(g, "reported_hr_mean")
        raw_hr = safe_series(g, "raw_hr_mean")
        raw_rr = safe_series(g, "raw_rr_mean")
        cand_hr = safe_series(g, "candidate_hr_mean")
        cand_rr = safe_series(g, "candidate_rr_mean")
        new_cols["hr_rr_ratio"] = hr_mean / rr_safe
        new_cols["pqi_product"] = safe_series(g, "pqi_heart_mean") * safe_series(g, "pqi_breath_mean")
        new_cols["raw_reported_hr_diff"] = raw_hr - hr_mean
        new_cols["raw_reported_rr_diff"] = raw_rr - rr
        new_cols["hr_raw_candidate_delta"] = (raw_hr - cand_hr).abs()
        new_cols["spec_zc_delta"] = (safe_series(g, "hr_spec_bpm_mean") - safe_series(g, "hr_zc_bpm_mean")).abs()
        d_cand_hr_rep = cand_hr - hr_mean
        d_cand_rr_rep = cand_rr - rr
        d_cand_hr_raw = cand_hr - raw_hr
        d_cand_rr_raw = cand_rr - raw_rr
        d_cand_hr_corr = cand_hr - safe_series(g, "raw_hr_corrected_mean")
        d_cand_rr_eff = cand_rr - safe_series(g, "raw_rr_effective_mean")
        new_cols["candidate_hr_minus_reported_hr"] = d_cand_hr_rep
        new_cols["candidate_rr_minus_reported_rr"] = d_cand_rr_rep
        new_cols["candidate_hr_minus_raw_hr"] = d_cand_hr_raw
        new_cols["candidate_rr_minus_raw_rr"] = d_cand_rr_raw
        new_cols["candidate_hr_minus_raw_hr_corrected"] = d_cand_hr_corr
        new_cols["candidate_rr_minus_raw_rr_effective"] = d_cand_rr_eff
        new_cols["candidate_hr_minus_reported_hr_mean"] = d_cand_hr_rep
        new_cols["candidate_rr_minus_reported_rr_mean"] = d_cand_rr_rep
        new_cols["candidate_hr_minus_raw_hr_mean"] = d_cand_hr_raw
        new_cols["candidate_rr_minus_raw_rr_mean"] = d_cand_rr_raw
        new_cols["candidate_hr_minus_raw_hr_corrected_mean"] = d_cand_hr_corr
        new_cols["candidate_rr_minus_raw_rr_effective_mean"] = d_cand_rr_eff
        zeros = np.zeros(len(g), dtype=float)
        for delta_col in (
            "candidate_hr_minus_reported_hr",
            "candidate_rr_minus_reported_rr",
            "candidate_hr_minus_raw_hr",
            "candidate_rr_minus_raw_rr",
            "candidate_hr_minus_raw_hr_corrected",
            "candidate_rr_minus_raw_rr_effective",
        ):
            new_cols[f"{delta_col}_std"] = zeros
        new_cols["rr_source_latched_ok_frac"] = safe_series(g, "rr_source_latched_ok_mean", default=0.0)
        new_cols["buffer_zero_injected_mean"] = safe_series(g, "buffer_zero_injected_mean", default=0.0)
        harmonic = safe_series(g, "harmonic_mode_max", default=0.0).fillna(0.0).round().astype(int)
        new_cols["harm_rr_raw_harmonic"] = ((harmonic & 0x01) > 0).astype(float)
        new_cols["harm_hr_arbiter_corrected"] = ((harmonic & 0x02) > 0).astype(float)
        new_cols["harm_hr_half_rate"] = ((harmonic & 0x04) > 0).astype(float)
        new_cols["harm_hr_ambiguous"] = ((harmonic & 0x08) > 0).astype(float)
        new_cols["harm_rr_subharmonic"] = ((harmonic & 0x10) > 0).astype(float)
        new_cols["harm_rr_harmonic"] = ((harmonic & 0x20) > 0).astype(float)
        phase = safe_series(g, "session_phase_last", default=0.0).fillna(0.0).round().astype(int)
        new_cols["phase_absent"] = (phase == 0).astype(float)
        new_cols["phase_warmup"] = (phase == 1).astype(float)
        new_cols["phase_settling"] = (phase == 2).astype(float)
        new_cols["phase_locked"] = (phase == 3).astype(float)
        new_cols["phase_post_motion"] = (phase == 4).astype(float)
        new_cols["phase_leaving"] = (phase == 5).astype(float)
        present_lag_cols = [c for c in lag_cols if c in g.columns or c in new_cols]
        if present_lag_cols:
            base_lag = pd.DataFrame(
                {c: (new_cols[c] if c in new_cols else safe_series(g, c)) for c in present_lag_cols},
                index=g.index,
            )
            lag1 = base_lag.shift(1)
            lag2 = base_lag.shift(2)
            lag5 = base_lag.shift(5)
            d1 = base_lag.diff()
            roll3_mean = base_lag.rolling(window=3, min_periods=1).mean()
            roll3_std = base_lag.rolling(window=3, min_periods=2).std(ddof=0)
            roll5_mean = base_lag.rolling(window=5, min_periods=1).mean()
            roll5_std = base_lag.rolling(window=5, min_periods=2).std(ddof=0)
            if is_full:
                roll10_mean = base_lag.rolling(window=10, min_periods=1).mean()
                roll10_std = base_lag.rolling(window=10, min_periods=2).std(ddof=0)
            for col in present_lag_cols:
                new_cols[f"{col}_lag1"] = lag1[col]
                new_cols[f"{col}_lag2"] = lag2[col]
                new_cols[f"{col}_lag5"] = lag5[col]
                new_cols[f"{col}_d1"] = d1[col]
                new_cols[f"{col}_roll3_mean"] = roll3_mean[col]
                new_cols[f"{col}_roll3_std"] = roll3_std[col]
                new_cols[f"{col}_roll5_mean"] = roll5_mean[col]
                new_cols[f"{col}_roll5_std"] = roll5_std[col]
                if is_full:
                    new_cols[f"{col}_roll10_mean"] = roll10_mean[col]
                    new_cols[f"{col}_roll10_std"] = roll10_std[col]
        for col in list(new_cols):
            if col in g.columns:
                g[col] = new_cols.pop(col)
        if not new_cols:
            return g
        return pd.concat([g, pd.DataFrame(new_cols, index=g.index)], axis=1)

    groups = [add_group_features(g) for _, g in df.groupby("session_id", sort=False)]
    return pd.concat(groups, ignore_index=True)


def pick_feature_columns(
    df: pd.DataFrame, feature_mode: str,
    max_nan_frac: float, min_variance: float,
    allow_policy_features: bool = False,
) -> List[str]:
    import numpy as np
    import pandas as pd

    base     = BASE_FEATURES_FULL if feature_mode == "full" else BASE_FEATURES_CORE
    suffixes = TEMPORAL_SUFFIXES_FULL if feature_mode == "full" else TEMPORAL_SUFFIXES_CORE
    temporal = [c for c in df.columns if any(c.endswith("_" + s) for s in suffixes)]
    cols = [c for c in base if c in df.columns] + sorted(temporal)
    cols = [c for c in cols if c not in TRAINING_EXCLUDE_COLS]
    if not allow_policy_features:
        cols = [c for c in cols if feature_category(c) != "policy"]
    cols = [c for c in cols if c in df.columns and pd.api.types.is_numeric_dtype(df[c])]
    kept = []
    for c in cols:
        s = pd.to_numeric(df[c], errors="coerce")
        if s.isna().all():
            continue
        if float(s.isna().mean()) > max_nan_frac:
            continue
        var = float(s.var(skipna=True))
        if (not np.isfinite(var)) or var <= min_variance:
            continue
        kept.append(c)
    return kept


def prepare_feature_matrix(
    train_df: pd.DataFrame, apply_df: pd.DataFrame, feature_cols: Sequence[str],
) -> Tuple[pd.DataFrame, pd.DataFrame, Dict[str, float], List[str]]:
    import numpy as np
    import pandas as pd

    cols = list(feature_cols)
    arr_train = _to_float64_matrix(train_df, cols)
    arr_apply = _to_float64_matrix(apply_df, cols)
    mask_train = np.isnan(arr_train)
    mask_apply = np.isnan(arr_apply)
    n_cols = len(cols)
    medians = np.zeros(n_cols, dtype=np.float64)
    if n_cols:
        has_valid = ~np.all(mask_train, axis=0)
        if has_valid.any():
            m_valid = np.nanmedian(arr_train[:, has_valid], axis=0)
            m_valid = np.where(np.isfinite(m_valid), m_valid, 0.0)
            medians[has_valid] = m_valid
    impute_values = {c: float(medians[i]) for i, c in enumerate(cols)}
    r_tr, c_tr = np.where(mask_train)
    if r_tr.size:
        arr_train[r_tr, c_tr] = medians[c_tr]
    r_ap, c_ap = np.where(mask_apply)
    if r_ap.size:
        arr_apply[r_ap, c_ap] = medians[c_ap]
    missing_idx = np.flatnonzero(mask_train.any(axis=0) | mask_apply.any(axis=0)) if n_cols else np.array([], dtype=int)
    missing_cols = [cols[int(i)] for i in missing_idx]
    out_cols = cols + [f"{c}__missing" for c in missing_cols]
    if missing_idx.size:
        train_mat = np.hstack([arr_train.astype(np.float32, copy=False), mask_train[:, missing_idx].astype(np.float32, copy=False)])
        apply_mat = np.hstack([arr_apply.astype(np.float32, copy=False), mask_apply[:, missing_idx].astype(np.float32, copy=False)])
    else:
        train_mat = arr_train.astype(np.float32, copy=False)
        apply_mat = arr_apply.astype(np.float32, copy=False)
    X_train = pd.DataFrame(train_mat, index=train_df.index, columns=out_cols)
    X_apply = pd.DataFrame(apply_mat, index=apply_df.index, columns=out_cols)
    return X_train, X_apply, impute_values, missing_cols


def transform_feature_matrix(
    apply_df: pd.DataFrame, feature_cols: Sequence[str],
    impute_values: Dict[str, float], missing_flag_cols: Sequence[str],
) -> pd.DataFrame:
    import numpy as np
    import pandas as pd

    cols = list(feature_cols)
    arr_apply = _to_float64_matrix(apply_df, cols)
    mask_apply = np.isnan(arr_apply)
    fill_vec = np.array([impute_values.get(c, 0.0) for c in cols], dtype=np.float64)
    r_ap, c_ap = np.where(mask_apply)
    if r_ap.size:
        arr_apply[r_ap, c_ap] = fill_vec[c_ap]
    flag_cols = list(missing_flag_cols)
    if flag_cols:
        col_pos = {c: i for i, c in enumerate(cols)}
        flag_mat = np.zeros((len(apply_df), len(flag_cols)), dtype=np.float32)
        for j, c in enumerate(flag_cols):
            pos = col_pos.get(c)
            if pos is not None:
                flag_mat[:, j] = mask_apply[:, pos].astype(np.float32, copy=False)
        out_mat = np.hstack([arr_apply.astype(np.float32, copy=False), flag_mat])
        out_cols = cols + [f"{c}__missing" for c in flag_cols]
    else:
        out_mat = arr_apply.astype(np.float32, copy=False)
        out_cols = cols
    return pd.DataFrame(out_mat, index=apply_df.index, columns=out_cols)

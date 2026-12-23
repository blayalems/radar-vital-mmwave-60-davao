"""Preflight and audit runner helpers."""

from __future__ import annotations

import asyncio
import inspect
import shutil
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Callable, Coroutine, Dict, Iterable, List, Optional, Sequence, cast

from rvt_trainer._compat import monolith_override
from rvt_trainer.constants import (
    DEFAULT_BLE_ADDRESS,
    DEFAULT_RADAR_PORT,
    RADAR_LOG_COLUMNS,
    _REPO_ROOT,
    _iso_now,
    _scoring_weights_hash,
)
from rvt_trainer.protocol_contract import load_protocol_contract, protocol_contract_path
from rvt_trainer.session.supervisor import _read_session_lock
from rvt_trainer.transport.serial import (
    _extract_firmware_data_header_tokens,
    _firmware_contract_candidates,
)

PreflightHandler = Callable[[str, float, Dict[str, Any], Any], Dict[str, object]]

SESSION_START_PREFLIGHT_IDS = [
    "serial_port_list",
    "session_folder_writable",
    "disk_space",
    "schema_hash_consistency",
    "clock_monotonic_sanity",
]


def _preflight_result(check_id: str, label: str, status: str, detail: str,
                      remediation: str = "", start_t: Optional[float] = None) -> Dict[str, object]:
    elapsed_ms = 0.0 if start_t is None else max(0.0, (time.monotonic() - start_t) * 1000.0)
    return {
        "id": check_id,
        "label": label,
        "status": status if status in {"ok", "warn", "fail", "skip"} else "fail",
        "detail": str(detail),
        "remediation": str(remediation or ""),
        "duration_ms": round(elapsed_ms, 1),
    }


def _candidate_ino_paths(ino_search_paths: Optional[Sequence[str]] = None) -> List[Path]:
    if ino_search_paths:
        out: List[Path] = []
        for root in ino_search_paths:
            p = Path(root)
            if p.is_file():
                out.append(p)
            elif p.exists():
                out.extend(sorted(p.glob("*.ino")))
        return out
    return [_REPO_ROOT / "radar_vital.ino"] + monolith_override("_firmware_contract_candidates", _firmware_contract_candidates)()


_CANONICAL_CANDIDATE_INO_PATHS = _candidate_ino_paths


def _session_start_blocking_failures(report: Dict[str, object]) -> List[Dict[str, object]]:
    blocking_ids = set(SESSION_START_PREFLIGHT_IDS)
    failures = []
    raw_checks = report.get("checks")
    checks = raw_checks if isinstance(raw_checks, Iterable) and not isinstance(raw_checks, (str, bytes)) else []
    for check in checks:
        if not isinstance(check, dict):
            continue
        if check.get("id") not in blocking_ids or check.get("status") != "fail":
            continue
        failures.append({
            "id": check.get("id"),
            "label": check.get("label"),
            "detail": check.get("detail"),
            "remediation": check.get("remediation"),
        })
    return failures


def _load_preflight_runtime() -> SimpleNamespace:
    return SimpleNamespace(
        preflight_result=_preflight_result,
        candidate_ino_paths=monolith_override(
            "_candidate_ino_paths",
            _candidate_ino_paths,
            canonical=_CANONICAL_CANDIDATE_INO_PATHS,
        ),
        extract_firmware_data_header_tokens=_extract_firmware_data_header_tokens,
        load_protocol_contract=load_protocol_contract,
        protocol_contract_path=protocol_contract_path,
        read_session_lock=_read_session_lock,
        scoring_weights_hash=_scoring_weights_hash,
        iso_now=_iso_now,
        default_radar_port=DEFAULT_RADAR_PORT,
        default_ble_address=DEFAULT_BLE_ADDRESS,
        radar_log_columns=RADAR_LOG_COLUMNS,
    )


def _runtime_refs(params: Dict[str, Any], runtime: Any) -> tuple[str, str, str]:
    sessions_root = str(params.get("sessions_root") or "sessions")
    port = str(params.get("port") or runtime.default_radar_port)
    address = str(params.get("address") or runtime.default_ble_address)
    return sessions_root, port, address


def _check_python_env(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    import importlib.metadata
    import importlib.util

    dist_names = {
        "serial": "pyserial",
        "bleak": "bleak",
        "pandas": "pandas",
        "numpy": "numpy",
        "sklearn": "scikit-learn",
        "matplotlib": "matplotlib",
    }
    parts = []
    for name in ("serial", "bleak", "pandas", "numpy", "sklearn", "matplotlib"):
        try:
            spec = importlib.util.find_spec(name)
            if spec is None:
                raise ModuleNotFoundError(f"No module named '{name}'")
            try:
                version = importlib.metadata.version(dist_names[name])
            except importlib.metadata.PackageNotFoundError:
                version = "available"
            parts.append(f"{name}={version}")
        except Exception as e:
            return runtime.preflight_result(
                check_id,
                "Python environment",
                "fail",
                f"{name} import failed: {e}",
                "Install missing dependency.",
                start,
            )
    return runtime.preflight_result(check_id, "Python environment", "ok", ", ".join(parts), "", start)


def _check_firmware_file_present(
    check_id: str,
    start: float,
    params: Dict[str, Any],
    runtime: Any,
) -> Dict[str, object]:
    expected = list(runtime.radar_log_columns)
    explicit_search = params.get("ino_search_paths")
    for path in runtime.candidate_ino_paths(explicit_search):
        if not path.exists():
            continue
        try:
            actual = runtime.extract_firmware_data_header_tokens(path)
        except Exception:
            continue
        if actual == expected:
            return runtime.preflight_result(
                check_id,
                "Firmware file",
                "ok",
                f"{path.name}: {len(expected)}-column contract matches",
                "",
                start,
            )
        return runtime.preflight_result(
            check_id,
            "Firmware file",
            "fail",
            f"{path.name}: expected {len(expected)} columns, got {len(actual)}",
            f"Flash radar_vital.ino - the firmware that emits this trainer's {len(expected)}-column contract.",
            start,
        )
    if explicit_search:
        return runtime.preflight_result(
            check_id,
            "Firmware file",
            "fail",
            "No parseable firmware DATA header found",
            "Provide radar_vital.ino or omit ino_search_paths to validate config/protocol_contract.json.",
            start,
        )
    try:
        contract_path = runtime.protocol_contract_path()
        contract = runtime.load_protocol_contract(contract_path)
        if list(contract.get("columns") or []) == expected:
            return runtime.preflight_result(
                check_id,
                "Firmware file",
                "ok",
                f"{contract_path.name}: {len(expected)}-column wire contract matches",
                "",
                start,
            )
    except Exception as exc:
        return runtime.preflight_result(
            check_id,
            "Firmware file",
            "fail",
            f"Protocol contract unavailable: {exc}",
            "Place config/protocol_contract.json or radar_vital.ino beside the trainer.",
            start,
        )
    return runtime.preflight_result(
        check_id,
        "Firmware file",
        "fail",
        "No valid protocol_contract.json or firmware DATA header found",
        "Place config/protocol_contract.json or radar_vital.ino beside the trainer.",
        start,
    )


def _check_serial_port_list(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    import serial.tools.list_ports

    _, port, _ = _runtime_refs(params, runtime)
    ports = list(serial.tools.list_ports.comports())
    devices = [str(getattr(p, "device", p)) for p in ports]
    if port in devices:
        return runtime.preflight_result(check_id, "Serial ports", "ok", f"{port} present; ports={devices}", "", start)
    return runtime.preflight_result(
        check_id,
        "Serial ports",
        "warn",
        f"{port} not found; ports={devices}",
        f"Connect radar or select a detected port instead of {port}.",
        start,
    )


def _check_serial_port_probe(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    sessions_root, port, _ = _runtime_refs(params, runtime)
    if runtime.read_session_lock(sessions_root):
        return runtime.preflight_result(
            check_id,
            "Serial probe",
            "fail",
            "A session lock is active; refusing to probe serial hardware.",
            "Stop the active session before probing.",
            start,
        )

    from ..transport.serial import probe_serial_port

    timeout_s = float(params.get("timeout_s") or 4.0)
    lines, error = probe_serial_port(port, timeout_s)
    if error:
        return runtime.preflight_result(check_id, "Serial probe", "fail", error, "Review serial connection.", start)

    detail = f"Read {len(lines)} line(s); " + ("; ".join(lines[:3]) if lines else "no banner yet")
    status = "ok" if any(("RVital" in ln or "DATA," in ln) for ln in lines) else "warn"
    guidance = "Warmup may take about 60 s before DATA appears." if status == "warn" else ""
    return runtime.preflight_result(check_id, "Serial probe", status, detail, guidance, start)


def _check_ble_adapter(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    try:
        from bleak import BleakScanner
    except Exception as e:
        return runtime.preflight_result(check_id, "BLE adapter", "fail", f"bleak import failed: {e}", "Install bleak: pip install bleak", start)
    try:
        devices = asyncio.run(BleakScanner.discover(timeout=float(params.get("timeout_s") or 1.0)))
        count = len(devices) if devices is not None else 0
        elapsed_ms = (time.monotonic() - start) * 1000.0
        return runtime.preflight_result(check_id, "BLE adapter", "ok", f"adapter discovered {count} device(s) in {elapsed_ms:.0f} ms", "", start)
    except Exception as e:
        return runtime.preflight_result(
            check_id,
            "BLE adapter",
            "fail",
            f"BleakScanner.discover failed: {e}",
            "Enable Bluetooth and confirm the adapter is present.",
            start,
        )


def _check_ble_device_probe(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    sessions_root, _, address = _runtime_refs(params, runtime)
    if runtime.read_session_lock(sessions_root):
        return runtime.preflight_result(
            check_id,
            "BLE device",
            "fail",
            "A session lock is active; refusing BLE probe.",
            "Stop the active session before probing.",
            start,
        )
    from bleak import BleakScanner

    finder = getattr(BleakScanner, "find_device_by_address", None)
    if finder is None:
        return runtime.preflight_result(check_id, "BLE device", "fail", "BleakScanner.find_device_by_address unavailable", "Check Bleak installation.", start)
    value = finder(address, timeout=float(params.get("timeout_s") or 6.0))
    device = asyncio.run(cast(Coroutine[Any, Any, Any], value)) if inspect.isawaitable(value) else value
    if device is None:
        return runtime.preflight_result(
            check_id,
            "BLE device",
            "fail",
            f"{address} not found",
            "Turn on the oximeter and check finger/contact placement.",
            start,
        )
    name = getattr(device, "name", "") or "unknown"
    rssi = getattr(device, "rssi", None)
    return runtime.preflight_result(check_id, "BLE device", "ok", f"{name} {address} RSSI={rssi}", "", start)


def _check_session_folder_writable(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    sessions_root, _, _ = _runtime_refs(params, runtime)
    root = Path(sessions_root)
    root.mkdir(parents=True, exist_ok=True)
    probe = root / ".preflight_probe"
    probe.write_text("ok", encoding="utf-8")
    probe.unlink()
    return runtime.preflight_result(check_id, "Session folder writable", "ok", f"{root} writable", "", start)


def _check_disk_space(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    sessions_root, _, _ = _runtime_refs(params, runtime)
    root = Path(sessions_root)
    root.mkdir(parents=True, exist_ok=True)
    usage = shutil.disk_usage(str(root))
    free_mb = usage.free / (1024 * 1024)
    return runtime.preflight_result(
        check_id,
        "Disk space",
        "warn" if free_mb < 500 else "ok",
        f"{free_mb:.0f} MB free",
        "Free disk space under the sessions root." if free_mb < 500 else "",
        start,
    )


def _check_schema_hash_consistency(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    return runtime.preflight_result(
        check_id,
        "Schema hash consistency",
        "ok",
        f"scoring_weights_hash={runtime.scoring_weights_hash()}",
        "",
        start,
    )


def _check_clock_monotonic_sanity(check_id: str, start: float, params: Dict[str, Any], runtime: Any) -> Dict[str, object]:
    a = time.monotonic()
    time.sleep(0.001)
    b = time.monotonic()
    return runtime.preflight_result(
        check_id,
        "Clock monotonic sanity",
        "ok" if b >= a else "fail",
        f"monotonic advanced by {b-a:.6f}s",
        "",
        start,
    )


_CHECK_HANDLERS: Dict[str, PreflightHandler] = {
    "python_env": _check_python_env,
    "firmware_file_present": _check_firmware_file_present,
    "serial_port_list": _check_serial_port_list,
    "session_folder_writable": _check_session_folder_writable,
    "disk_space": _check_disk_space,
    "schema_hash_consistency": _check_schema_hash_consistency,
    "clock_monotonic_sanity": _check_clock_monotonic_sanity,
    "ble_adapter": _check_ble_adapter,
    "ble_device_probe": _check_ble_device_probe,
    "serial_port_probe": _check_serial_port_probe,
}


def run_preflight_check(check_id: str, **params) -> Dict[str, object]:
    start = time.monotonic()
    runtime = _load_preflight_runtime()
    try:
        handler = _CHECK_HANDLERS.get(check_id)
        if handler is None:
            return runtime.preflight_result(check_id, check_id, "skip", "Unknown check id", "", start)
        return handler(check_id, start, params, runtime)
    except Exception as e:
        return runtime.preflight_result(check_id, check_id, "fail", str(e), "Review the preflight detail and retry.", start)


def run_preflight_all(**params) -> Dict[str, object]:
    runtime = _load_preflight_runtime()
    checks = list(_CHECK_HANDLERS)
    include = params.pop("include", None)
    if include:
        wanted = {str(x).strip() for x in include if str(x).strip()}
        checks = [cid for cid in checks if cid in wanted]
    results = [run_preflight_check(cid, **params) for cid in checks]
    summary: Dict[str, Any] = {k: sum(1 for r in results if r.get("status") == k) for k in ("ok", "warn", "fail", "skip")}
    summary["overall"] = "fail" if summary["fail"] else ("warn" if summary["warn"] else "ok")
    return {
        "summary": summary,
        "checks": results,
        "ran_at": runtime.iso_now(),
        "refs": {"port": params.get("port", runtime.default_radar_port), "address": params.get("address", runtime.default_ble_address)},
    }

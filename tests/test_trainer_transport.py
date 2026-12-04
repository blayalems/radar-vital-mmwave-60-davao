"""Unit tests for rvt_trainer.transport.{ble,serial}.

These modules own the Phase 5–extracted hardware-discovery helpers that
back the trainer's BLE scan and radar serial-port auto-detection. The
real hardware path is exercised in the field; here we pin the pure logic:

* serial port scoring + fallback semantics (no real radar attached),
* BLE scan returning a structured, never-raising payload,
* the monolith re-export aliases stay wired to these implementations.
"""

from __future__ import annotations

import sys
import types

import rvt_trainer.monolith as monolith
from rvt_trainer.transport import ble, serial


# --------------------------------------------------------------------------
# serial.auto_detect_radar_port
# --------------------------------------------------------------------------

class _StubPort:
    def __init__(self, device, description="", manufacturer="", hwid=""):
        self.device = device
        self.description = description
        self.manufacturer = manufacturer
        self.hwid = hwid


def _install_fake_comports(monkeypatch, ports):
    """Install a fake serial.tools.list_ports.comports() returning *ports*."""
    fake_list_ports = types.ModuleType("serial.tools.list_ports")
    fake_list_ports.comports = lambda: list(ports)
    fake_tools = types.ModuleType("serial.tools")
    fake_tools.list_ports = fake_list_ports
    fake_serial = types.ModuleType("serial")
    fake_serial.tools = fake_tools
    monkeypatch.setitem(sys.modules, "serial", fake_serial)
    monkeypatch.setitem(sys.modules, "serial.tools", fake_tools)
    monkeypatch.setitem(sys.modules, "serial.tools.list_ports", fake_list_ports)


def test_auto_detect_prefers_known_chipset_hint(monkeypatch):
    ports = [
        _StubPort("/dev/ttyS0", description="standard serial"),
        _StubPort("/dev/ttyUSB0", description="XIAO ESP32-C3 USB Serial", manufacturer="WCH"),
    ]
    _install_fake_comports(monkeypatch, ports)
    assert serial.auto_detect_radar_port("COM10") == "/dev/ttyUSB0"


def test_auto_detect_returns_default_when_no_ports(monkeypatch):
    _install_fake_comports(monkeypatch, [])
    assert serial.auto_detect_radar_port("COM10") == "COM10"


def test_auto_detect_single_unscored_port_is_returned(monkeypatch):
    # A lone serial port with no chipset hints is still the best guess.
    _install_fake_comports(monkeypatch, [_StubPort("/dev/ttyS0", description="plain")])
    assert serial.auto_detect_radar_port("COM10") == "/dev/ttyS0"


def test_auto_detect_multiple_unscored_ports_fall_back_to_default(monkeypatch):
    ports = [
        _StubPort("/dev/ttyS0", description="plain a"),
        _StubPort("/dev/ttyS1", description="plain b"),
    ]
    _install_fake_comports(monkeypatch, ports)
    assert serial.auto_detect_radar_port("COM10") == "COM10"


def test_auto_detect_returns_default_when_pyserial_missing(monkeypatch):
    # Simulate pyserial not being importable.
    monkeypatch.setitem(sys.modules, "serial", None)
    assert serial.auto_detect_radar_port("COM10") == "COM10"


def test_auto_detect_highest_score_wins(monkeypatch):
    ports = [
        _StubPort("/dev/ttyUSB0", description="cp210 usb serial"),                # 2 hints
        _StubPort("/dev/ttyUSB1", description="xiao esp32 usb-serial wch ch340"),  # 5 hints
    ]
    _install_fake_comports(monkeypatch, ports)
    assert serial.auto_detect_radar_port("COM10") == "/dev/ttyUSB1"


# --------------------------------------------------------------------------
# ble.scan_ble_devices_payload
# --------------------------------------------------------------------------

def test_ble_scan_returns_structured_error_when_bleak_missing(monkeypatch):
    # No bleak in the sandbox → structured failure payload, never raises.
    monkeypatch.setitem(sys.modules, "bleak", None)
    payload = ble.scan_ble_devices_payload(timeout_s=0.5)
    assert payload["ok"] is False
    assert payload["devices"] == []
    assert payload["count"] == 0
    assert payload["error"]["code"] == "BLE_SCAN_FAILED"
    assert "scanned_at" in payload


def test_ble_scan_maps_discovered_devices(monkeypatch):
    class _Dev:
        def __init__(self, address, name, rssi):
            self.address = address
            self.name = name
            self.rssi = rssi

    class _FakeScanner:
        @staticmethod
        async def discover(timeout):  # noqa: D401 - async stub
            return [
                _Dev("AA:BB:CC:DD:EE:FF", "Oximeter", -55),
                _Dev("11:22:33:44:55:66", "", -80),  # unnamed → default label
            ]

    fake_bleak = types.ModuleType("bleak")
    fake_bleak.BleakScanner = _FakeScanner
    monkeypatch.setitem(sys.modules, "bleak", fake_bleak)

    payload = ble.scan_ble_devices_payload(timeout_s=1.0)
    assert payload["ok"] is True
    assert payload["count"] == 2
    first, second = payload["devices"]
    assert first == {"address": "AA:BB:CC:DD:EE:FF", "name": "Oximeter", "rssi": -55}
    assert second["name"] == "BLE device"  # empty name defaulted


# --------------------------------------------------------------------------
# monolith re-export wiring (back-compat for legacy underscored names)
# --------------------------------------------------------------------------

def test_monolith_reexports_point_at_extracted_modules():
    assert monolith._scan_ble_devices_payload is ble.scan_ble_devices_payload
    assert monolith._auto_detect_radar_port is serial.auto_detect_radar_port


# --------------------------------------------------------------------------
# AiLink frame decode, profile defaults, addressing, and quality fixtures
# --------------------------------------------------------------------------

def test_apply_ble_profile_defaults_sets_ailink_offsets_without_clobbering_overrides():
    args = types.SimpleNamespace(
        ble_profile="ailink_oximeter",
        notify_char=None,
        hr_byte_index=None,
        spo2_byte_index=None,
        rr_byte_index=None,
        pi_byte_index=None,
        hr_scale=None,
        spo2_scale=None,
        rr_scale=None,
        pi_scale=None,
    )
    out = ble._apply_ble_profile_defaults(args)
    assert out.notify_char == "0000ffe2-0000-1000-8000-00805f9b34fb"
    assert (out.hr_byte_index, out.spo2_byte_index, out.rr_byte_index, out.pi_byte_index) == (7, 6, 11, 8)
    assert (out.hr_scale, out.spo2_scale, out.rr_scale, out.pi_scale) == (1.0, 1.0, 0.1, 0.1)

    custom = types.SimpleNamespace(
        ble_profile="ailink_oximeter",
        notify_char="0000ffe3-0000-1000-8000-00805f9b34fb",
        hr_byte_index=4,
        spo2_byte_index=None,
        rr_byte_index=None,
        pi_byte_index=None,
        hr_scale=2.0,
        spo2_scale=None,
        rr_scale=None,
        pi_scale=None,
    )
    out_custom = ble._apply_ble_profile_defaults(custom)
    assert out_custom.notify_char == "0000ffe3-0000-1000-8000-00805f9b34fb"
    assert out_custom.hr_byte_index == 4
    assert out_custom.hr_scale == 2.0
    assert out_custom.rr_scale == 0.1


def test_parse_ble_vitals_packet_ailink_valid_truncated_and_out_of_range():
    # Standard 12-byte AiLink oximeter frame: spo2[6]=98, hr[7]=74, pi[8]=45 (4.5%), rr[11]=155 (15.5 br/min)
    valid_frame = bytes([0xAA, 0x55, 0x0F, 0x08, 0x01, 0x02, 98, 74, 45, 0x00, 0x00, 155])
    hr, rr, spo2, pi, hr_i, rr_i, spo2_i, pi_i = ble._parse_ble_vitals_packet(
        valid_frame,
        hr_byte_index=7,
        spo2_byte_index=6,
        rr_byte_index=11,
        pi_byte_index=8,
        hr_scale=1.0,
        spo2_scale=1.0,
        rr_scale=0.1,
        pi_scale=0.1,
    )
    assert (hr, spo2, pi, rr) == (74.0, 98.0, 4.5, 15.5)
    assert (hr_i, spo2_i, pi_i, rr_i) == (7, 6, 8, 11)

    # Short/split notification missing index 11 still decodes present fields and returns rr=None
    short_frame = valid_frame[:10]
    hr_s, rr_s, spo2_s, pi_s, _, rr_si, _, _ = ble._parse_ble_vitals_packet(
        short_frame,
        hr_byte_index=7,
        spo2_byte_index=6,
        rr_byte_index=11,
        pi_byte_index=8,
        rr_scale=0.1,
        pi_scale=0.1,
    )
    assert (hr_s, spo2_s, pi_s) == (74.0, 98.0, 4.5)
    assert rr_s is None and rr_si is None

    # Out-of-range vitals (HR=250 > 220, SpO2=40 < 70, RR=20*0.1=2.0 < 4) are rejected
    invalid_frame = bytes([0xAA, 0x55, 0x0F, 0x08, 0x01, 0x02, 40, 250, 20, 0x00, 0x00, 20])
    hr_o, rr_o, spo2_o, pi_o, *_ = ble._parse_ble_vitals_packet(
        invalid_frame,
        hr_byte_index=7,
        spo2_byte_index=6,
        rr_byte_index=11,
        pi_byte_index=8,
        rr_scale=0.1,
        pi_scale=0.1,
    )
    assert hr_o is None and rr_o is None and spo2_o is None
    assert pi_o == 2.0


def test_ble_address_normalization_and_write_ops():
    import pytest

    assert ble._normalize_ble_address("DEV_1022339e8f63") == "10:22:33:9E:8F:63"
    assert ble._normalize_ble_address("  ") is None
    assert ble._prepare_ble_write_ops(
        ["0000ffe1-0000-1000-8000-00805f9b34fb"],
        ["aa 55 01", "aa5502"],
    ) == [
        ("0000ffe1-0000-1000-8000-00805f9b34fb", b"\xaa\x55\x01"),
        ("0000ffe1-0000-1000-8000-00805f9b34fb", b"\xaa\x55\x02"),
    ]
    with pytest.raises(ValueError, match="whole bytes"):
        ble._prepare_ble_write_ops(["0000ffe1"], ["abc"])


def test_compute_ble_ref_quality_uses_raw_and_summary_counts(tmp_path):
    import json

    ref_csv = tmp_path / "ref.csv"
    raw_csv = tmp_path / "ref_ble_raw.csv"
    summary_json = tmp_path / "ref_ble_summary.json"
    ref_csv.write_text(
        "timestamp_ms,ref_hr,ref_rr,ref_pi\n"
        "0,72,15,2.5\n"
        "1000,73,15,2.6\n"
        "2000,72,16,0.2\n",
        encoding="utf-8",
    )
    raw_csv.write_text(
        "timestamp_ms,source_uuid,sender,packet_len,raw_hex\n"
        "0,ffe2,s,12,00\n"
        "500,ffe2,s,12,00\n"
        "1000,ffe2,s,12,00\n"
        "1500,ffe2,s,12,00\n"
        "2000,ffe2,s,12,00\n",
        encoding="utf-8",
    )
    summary_json.write_text(
        json.dumps({"stats_by_source": {"ffe2": {"packet_count": 10, "parsed_count": 9}}}),
        encoding="utf-8",
    )
    quality = ble._compute_ble_ref_quality([str(ref_csv)], pi_threshold=0.5)
    assert quality["raw_packets"] == 5
    assert quality["parsed_rows"] == 3
    assert quality["decode_error_pct"] == 10.0
    assert abs(quality["pi_below_threshold_pct"] - (100.0 / 3.0)) < 1e-6


if __name__ == "__main__":
    import pytest

    raise SystemExit(pytest.main([__file__, "-v"]))

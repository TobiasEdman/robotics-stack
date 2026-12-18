import json
import sys
import types
import pytest

from ugv_turret.esp32_protocol import (
    Esp32SerialLink,
    T_GIMBAL_ABS,
    T_LIGHT,
    T_MODULE,
    build_gimbal_abs,
    build_light,
    build_module_pan_tilt,
    command_to_wire_messages,
    encode_wire,
)
from ugv_turret.tracker import Detection, TurretConfig, TurretTracker


def test_small_step_wire_command_is_t133_never_t141():
    """Regression pin for Claude Code's PR #16 review: small angle step must emit T=133, not T=141."""
    payload = build_gimbal_abs(1.4, 0.3, speed=60, acc=10)
    assert payload == {"T": 133, "X": 1.4, "Y": 0.3, "SPD": 60, "ACC": 10}
    assert payload["T"] == T_GIMBAL_ABS and payload["T"] != 141
    raw = encode_wire(payload)
    assert raw.endswith(b"\n")
    parsed = json.loads(raw.decode("utf-8"))
    assert parsed["T"] == 133 and parsed["X"] == pytest.approx(1.4) and parsed["Y"] == pytest.approx(0.3)


def test_tracker_step_to_wire_json_never_emits_t141_or_t1():
    tr = TurretTracker(TurretConfig())
    tr.arm()
    # Small offset produces a gentle ~2.1 deg pan, ~1.6 deg tilt step
    cmd = tr.step([Detection(cx=0.60, cy=0.40, w=0.2, h=0.4, score=0.95)], dt=0.05, now=1.0)
    assert 0.5 < cmd.pan_deg < 5.0 and 0.5 < cmd.tilt_deg < 5.0

    msgs = command_to_wire_messages(cmd, acc=10)
    parsed = [json.loads(encode_wire(m).decode("utf-8")) for m in msgs]
    assert len(parsed) == 2
    gimbal, light = parsed
    assert gimbal["T"] == 133 and gimbal["T"] != 141
    assert gimbal["X"] == pytest.approx(cmd.pan_deg, abs=0.02)
    assert gimbal["Y"] == pytest.approx(cmd.tilt_deg, abs=0.02)
    assert gimbal["SPD"] == cmd.speed and gimbal["ACC"] == 10
    assert light == {"T": T_LIGHT, "IO4": 0, "IO5": cmd.led_head}
    assert all(m["T"] not in (1, 141) for m in parsed)


def test_stop_wire_messages_centre_via_t133_and_zero_led():
    tr = TurretTracker()
    tr.arm()
    tr.step([Detection(cx=0.85, cy=0.2, w=0.2, h=0.4, score=0.9)], dt=0.2, now=1.0)
    stop_cmd = tr.stop()
    msgs = command_to_wire_messages(stop_cmd, acc=10)
    assert msgs == [
        {"T": 133, "X": 0.0, "Y": 0.0, "SPD": 60, "ACC": 10},
        {"T": 132, "IO4": 0, "IO5": 0},
    ]


def test_wire_clamping_validation_and_module_init():
    assert build_gimbal_abs(999.0, -99.0, speed=999, acc=0) == {
        "T": 133,
        "X": 180.0,
        "Y": -30.0,
        "SPD": 200,
        "ACC": 1,
    }
    assert build_light(-5, 300) == {"T": 132, "IO4": 0, "IO5": 255}
    assert build_module_pan_tilt() == {"T": T_MODULE, "main": 2, "module": 2}
    with pytest.raises(ValueError):
        build_gimbal_abs(float("nan"), 0.0)
    with pytest.raises(ValueError):
        build_gimbal_abs(0.0, float("inf"))


def test_serial_link_opens_with_exclusive_lock(monkeypatch):
    captured = {}

    class FakeSerial:
        def __init__(self, port, baudrate, timeout, write_timeout, **kwargs):
            captured["port"] = port
            captured["baudrate"] = baudrate
            captured["kwargs"] = kwargs
            self.writes = []
            self.is_open = True

        def write(self, data):
            self.writes.append(data)

        def flush(self):
            pass

        def close(self):
            self.is_open = False

    fake_mod = types.SimpleNamespace(Serial=FakeSerial)
    monkeypatch.setitem(sys.modules, "serial", fake_mod)

    link = Esp32SerialLink("/dev/ttyTHS1", 115200)
    link.send(build_gimbal_abs(1.0, 2.0))
    assert captured["port"] == "/dev/ttyTHS1"
    assert captured["baudrate"] == 115200
    assert captured["kwargs"] == {"exclusive": True}
    link.close()


def test_send_module_init_defaults_to_false_and_never_emits_t900():
    from ugv_turret.node import DEFAULT_SEND_MODULE_INIT, initial_arm_wire_messages

    assert DEFAULT_SEND_MODULE_INIT is False
    assert initial_arm_wire_messages() == []
    assert all(m.get("T") != T_MODULE for m in initial_arm_wire_messages())
    assert initial_arm_wire_messages(True) == [{"T": T_MODULE, "main": 2, "module": 2}]


def test_serial_link_warns_when_exclusive_unsupported(monkeypatch, caplog):
    class LegacySerial:
        def __init__(self, port, baudrate, timeout, write_timeout):
            self.is_open = True

        def flush(self):
            pass

        def close(self):
            self.is_open = False

    monkeypatch.setitem(sys.modules, "serial", types.SimpleNamespace(Serial=LegacySerial))
    link = Esp32SerialLink("/dev/ttyTHS1", 115200)
    with caplog.at_level("WARNING"):
        link.open()
    assert any("exclusive=True" in r.message for r in caplog.records)
    link.close()




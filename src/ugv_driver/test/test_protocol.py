"""Unit tests for ``ugv_driver.protocol``.

Pure-Python — no rclpy, no serial. Run with::

    pytest src/ugv_driver/test/test_protocol.py
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver import protocol  # noqa: E402


def test_build_drive_round_trip():
    cmd = protocol.build_drive(0.5, -0.25)
    assert cmd == {"T": 1, "L": 0.5, "R": -0.25}
    decoded = json.loads(protocol.encode(cmd))
    assert decoded == cmd


def test_build_drive_coerces_ints_to_floats():
    cmd = protocol.build_drive(1, 0)
    assert isinstance(cmd["L"], float)
    assert isinstance(cmd["R"], float)


def test_build_gimbal_round_trip():
    cmd = protocol.build_gimbal(0.1, -0.2, 60)
    assert cmd == {"T": 141, "X": 0.1, "Y": -0.2, "SPD": 60}
    decoded = json.loads(protocol.encode(cmd))
    assert decoded == cmd


def test_build_gimbal_coerces_speed_to_int():
    cmd = protocol.build_gimbal(0.0, 0.0, 60.7)
    assert cmd["SPD"] == 60
    assert isinstance(cmd["SPD"], int)


def test_build_light_round_trip():
    cmd = protocol.build_light(128, 0)
    assert cmd == {"T": 132, "IO4": 128, "IO5": 0}


def test_build_oled_round_trip():
    cmd = protocol.build_oled(0, "hello")
    assert cmd == {"T": 3, "lineNum": 0, "Text": "hello"}


def test_build_oled_reset():
    assert protocol.build_oled_reset() == {"T": -3}


def test_encode_is_newline_terminated():
    raw = protocol.encode(protocol.build_drive(0, 0))
    assert raw.endswith(b"\n")
    # Exactly one newline at the end, no embedded newlines.
    assert raw.count(b"\n") == 1


def test_encode_is_compact_no_whitespace():
    raw = protocol.encode(protocol.build_drive(0, 0))
    # Compact JSON: no space after separators.
    assert b": " not in raw
    assert b", " not in raw


def test_encode_handles_unicode_text():
    cmd = protocol.build_oled(1, "Hej\u00e5")  # "Hejå"
    raw = protocol.encode(cmd)
    decoded = json.loads(raw)
    assert decoded["Text"] == "Hej\u00e5"


# --- T=1001 feedback --------------------------------------------------------

FEEDBACK = {"T": 1001, "L": 0.19, "R": 0, "ax": 98, "ay": -64, "az": 8440,
            "gx": -26, "gy": 12, "gz": 3, "mx": -118, "my": 1, "mz": 964,
            "odl": 26, "odr": 23, "v": 1086}


def test_parse_voltage_reads_the_rover_message():
    assert protocol.parse_voltage(FEEDBACK) == 10.86


def test_parse_voltage_needs_only_v():
    assert protocol.parse_voltage({"T": 1001, "v": 1200}) == 12.0
    assert protocol.parse_voltage({k: v for k, v in FEEDBACK.items() if k != "v"}) is None


def test_parse_voltage_ignores_other_t_numbers():
    assert protocol.parse_voltage({"T": 1003, "v": 1086}) is None
    assert protocol.parse_voltage(dict(FEEDBACK, T=1)) is None


def test_parse_voltage_rejects_non_numbers():
    for bad in ("1086", None, True, float("nan"), float("inf"), [1086]):
        assert protocol.parse_voltage(dict(FEEDBACK, v=bad)) is None, bad


def test_parse_voltage_rejects_an_int_too_large_for_a_float():
    assert protocol.parse_voltage(dict(FEEDBACK, v=10 ** 400)) is None


def test_parse_voltage_rejects_non_dicts():
    assert protocol.parse_voltage([1001]) is None
    assert protocol.parse_voltage(None) is None


# --- raw T=1001 feedback ------------------------------------------------------

def test_parse_feedback_keeps_every_number_unchanged_in_order():
    fields = protocol.parse_feedback(FEEDBACK)
    expected = {k: v for k, v in FEEDBACK.items() if k != "T"}
    assert fields == expected
    assert list(fields) == list(expected)
    assert type(fields["odl"]) is int and type(fields["L"]) is float


def test_parse_feedback_leaves_out_missing_and_bad_fields():
    msg = dict(FEEDBACK, ax="98", gy=None, gz=True, mx=float("nan"),
               my=float("inf"), mz=10 ** 400, R=[0])
    del msg["odl"]
    gone = {"ax", "gy", "gz", "mx", "my", "mz", "R", "odl", "T"}
    assert protocol.parse_feedback(msg) == {k: v for k, v in FEEDBACK.items() if k not in gone}


def test_parse_feedback_keeps_numeric_fields_it_does_not_know():
    assert protocol.parse_feedback(dict(FEEDBACK, temp=36.5))["temp"] == 36.5


def test_parse_feedback_needs_a_t1001_dict():
    assert protocol.parse_feedback(dict(FEEDBACK, T=1003)) is None
    assert protocol.parse_feedback([1001]) is None
    assert protocol.parse_feedback(None) is None
    assert protocol.parse_feedback({"T": 1001}) == {}

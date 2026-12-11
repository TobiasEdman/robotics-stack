"""JSON command builders for the Waveshare UGV Rover ESP32 protocol.

Each builder returns a dict ready to serialize as a single JSON line
(terminated with '\n' on the wire). Pure functions, no I/O — see
``serial_link`` for the wire layer.

Command surface is intentionally limited to these T-numbers, as
documented in Waveshare's published JSON command set,
https://www.waveshare.com/wiki/08_Sub-controller_JSON_Command_Set. Only
that documented wire format is used; no Waveshare code is included:

* T=1   drive   — left/right wheel speed
* T=141 gimbal  — pan/tilt with speed
* T=132 lights  — base + head LED PWM
* T=3   oled    — write a line of text to the onboard OLED
* T=-3  oled    — reset OLED to default screen

Telemetry: ``parse_voltage`` reads the pack voltage from the T=1001
base feedback that the ESP32 streams at about 20 Hz. ``parse_feedback``
returns every numeric field of that message unchanged, for calibration;
its wheel speeds, IMU fields and encoder counts are not converted to SI
units until their scales are measured.
"""
from __future__ import annotations

import json
import math
from typing import Any, Optional


# --- T-number constants -----------------------------------------------------

T_DRIVE = 1
T_OLED_WRITE = 3
T_OLED_RESET = -3
T_LIGHT = 132
T_GIMBAL = 141
T_FEEDBACK = 1001


def build_drive(left: float, right: float) -> dict[str, Any]:
    """T=1: left/right wheel speed.

    Units are documented downstream — the ESP32 firmware accepts a
    signed float; the unit interpretation (m/s vs PWM-scaled) is a
    known unknown until hardware bringup. Caller is responsible for
    saturating to the physical envelope.
    """
    return {"T": T_DRIVE, "L": float(left), "R": float(right)}


def build_gimbal(pan_rad: float, tilt_rad: float, speed: int) -> dict[str, Any]:
    """T=141: gimbal base control. X=pan (rad), Y=tilt (rad), SPD=speed.

    ``speed`` is the servo speed parameter (integer) passed straight
    through to the ST3215 bus servos.
    """
    return {
        "T": T_GIMBAL,
        "X": float(pan_rad),
        "Y": float(tilt_rad),
        "SPD": int(speed),
    }


def build_light(io4_pwm: int, io5_pwm: int) -> dict[str, Any]:
    """T=132: light control. IO4 = base lights, IO5 = head lights.

    Values are 0–255 PWM duty.
    """
    return {"T": T_LIGHT, "IO4": int(io4_pwm), "IO5": int(io5_pwm)}


def build_oled(line_num: int, text: str) -> dict[str, Any]:
    """T=3: write ``text`` to OLED line ``line_num``."""
    return {"T": T_OLED_WRITE, "lineNum": int(line_num), "Text": str(text)}


def build_oled_reset() -> dict[str, Any]:
    """T=-3: reset OLED to default screen."""
    return {"T": T_OLED_RESET}


def parse_voltage(msg: Any) -> Optional[float]:
    """Return the pack voltage in volts from a T=1001 message, or None.

    None means the message is not a dict, is another T-number, or has no
    finite numeric ``v`` (a bool is not a number). ``v`` is taken to be
    in hundredths of a volt: the rover reported 1086, which fits its 3S
    pack (inferred from plausibility on 2026-11-05, not measured).
    """
    if not isinstance(msg, dict) or msg.get("T") != T_FEEDBACK:
        return None
    value = msg.get("v")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        volts = float(value) / 100.0
    except OverflowError:  # an int too large for a float
        return None
    return volts if math.isfinite(volts) else None


def _finite_number(value: Any) -> bool:
    """True for an int or float that is finite as a float (not a bool)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(float(value))
    except OverflowError:  # an int too large for a float
        return False


def parse_feedback(msg: Any) -> Optional[dict[str, Any]]:
    """Return the numeric fields of a T=1001 message, unchanged, or None.

    None means the message is not a dict or is another T-number. The
    result keeps the message's order and each value's int or float type,
    for example ``L``, ``R``, ``ax``..``mz``, ``odl``, ``odr`` and ``v``
    on the rover. ``T`` and any field that is not a finite number are
    left out, and fields not listed here are kept, so a firmware that
    adds one still shows it. The units are not converted.
    """
    if not isinstance(msg, dict) or msg.get("T") != T_FEEDBACK:
        return None
    return {key: value for key, value in msg.items()
            if key != "T" and _finite_number(value)}


def encode(command: dict[str, Any]) -> bytes:
    """Serialize a command dict as a single newline-terminated JSON line."""
    return (json.dumps(command, separators=(",", ":")) + "\n").encode("utf-8")

"""ESP32 wheel drive wire format for ugv_follow (T=1).

Unlike ``ugv_turret`` (which never drives), ugv_follow owns /dev/ttyTHS1 and sends
wheel speeds. Format matches ugv_driver.protocol.build_drive: ``{"T":1,"L":m/s,"R":m/s}``.
Never run this together with ugv_driver (hardware.launch.py) or ugv_turret: only one
process may own the UART.
"""
from __future__ import annotations

import math
from typing import Any

T_DRIVE = 1
TRACK_WIDTH_M = 0.172  # same as ugv_driver default
WHEEL_HARD_LIMIT = 0.80  # m/s per wheel, never exceeded on the wire


def twist_to_wheels(linear_x: float, angular_z: float, track_width: float = TRACK_WIDTH_M) -> tuple[float, float]:
    half = track_width / 2.0
    return linear_x - angular_z * half, linear_x + angular_z * half


def build_drive(left: float, right: float) -> dict[str, Any]:
    for v in (left, right):
        if not math.isfinite(v):
            raise ValueError("wheel speed must be finite")
    peak = max(abs(left), abs(right))
    if peak > WHEEL_HARD_LIMIT:
        s = WHEEL_HARD_LIMIT / peak
        left, right = left * s, right * s
    return {"T": T_DRIVE, "L": round(float(left), 3), "R": round(float(right), 3)}


def build_stop() -> dict[str, Any]:
    return {"T": T_DRIVE, "L": 0.0, "R": 0.0}

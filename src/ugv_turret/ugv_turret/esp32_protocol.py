"""Waveshare ESP32 JSON wire protocol for pan-tilt turret (T=133) and LEDs (T=132).

IMPORTANT — why T=133 and NEVER T=141:
In Waveshare's ESP32 firmware (waveshareteam/ugv_base_ros):
  - T=141 (CMD_GIMBAL_USER_CTRL) is a JOYSTICK command taking ints (-1/0/1):
    sending X=1.4 truncates to X=1 and swings pan to +180 deg!
  - T=133 (CMD_GIMBAL_CTRL_SIMPLE) is the ABSOLUTE angle command in degrees:
    {"T": 133, "X": pan_deg, "Y": tilt_deg, "SPD": spd, "ACC": acc}
    clamped to pan [-180, 180], tilt [-30, 90].
  - T=132 controls base (IO4) and head (IO5) LED PWM in 0..255.
  - T=900 selects mainType=2 (UGV Rover) and moduleType=2 (pan-tilt).

This module NEVER builds T=1 (wheel drive) or T=141 (joystick gimbal) commands.
"""
from __future__ import annotations

import json
import logging
import math
import threading
from typing import Any, Optional

from .tracker import (
    HW_PAN_MAX_DEG,
    HW_PAN_MIN_DEG,
    HW_TILT_MAX_DEG,
    HW_TILT_MIN_DEG,
    TurretCommand,
    clamp,
)

T_LIGHT = 132
T_GIMBAL_ABS = 133
T_MODULE = 900


def build_gimbal_abs(pan_deg: float, tilt_deg: float, speed: int = 60, acc: int = 10) -> dict[str, Any]:
    """Build T=133 absolute pan-tilt command in degrees (clamped to hardware envelope)."""
    if not (math.isfinite(pan_deg) and math.isfinite(tilt_deg)):
        raise ValueError(f"pan_deg and tilt_deg must be finite, got ({pan_deg}, {tilt_deg})")
    pan = round(clamp(float(pan_deg), HW_PAN_MIN_DEG, HW_PAN_MAX_DEG), 2)
    tilt = round(clamp(float(tilt_deg), HW_TILT_MIN_DEG, HW_TILT_MAX_DEG), 2)
    spd = int(clamp(int(speed), 1, 200))
    accel = int(clamp(int(acc), 1, 100))
    return {"T": T_GIMBAL_ABS, "X": pan, "Y": tilt, "SPD": spd, "ACC": accel}


def build_light(base_pwm: int, head_pwm: int) -> dict[str, Any]:
    """Build T=132 LED PWM command (IO4 = base lights, IO5 = head LED, 0..255)."""
    return {
        "T": T_LIGHT,
        "IO4": int(clamp(int(base_pwm), 0, 255)),
        "IO5": int(clamp(int(head_pwm), 0, 255)),
    }


def build_module_pan_tilt() -> dict[str, Any]:
    """Build T=900 command enabling the UGV Rover (main=2) pan-tilt module (module=2)."""
    return {"T": T_MODULE, "main": 2, "module": 2}


def encode_wire(payload: dict[str, Any]) -> bytes:
    """Serialize one ESP32 JSON command line (newline-terminated UTF-8)."""
    return (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")


def command_to_wire_messages(cmd: TurretCommand, *, acc: int = 10) -> list[dict[str, Any]]:
    """Convert a TurretCommand into the exact ordered ESP32 JSON payloads (T=133 + T=132)."""
    return [
        build_gimbal_abs(cmd.pan_deg, cmd.tilt_deg, speed=cmd.speed, acc=acc),
        build_light(0, cmd.led_head),
    ]


class Esp32SerialLink:
    """Thread-safe newline-JSON writer for Waveshare ESP32 over UART (/dev/ttyTHS1)."""

    def __init__(
        self,
        port: str = "/dev/ttyTHS1",
        baud_rate: int = 115200,
        timeout: float = 0.5,
        exclusive: bool = True,
    ) -> None:
        self.port = port
        self.baud_rate = int(baud_rate)
        self.timeout = float(timeout)
        self.exclusive = bool(exclusive)
        self._lock = threading.Lock()
        self._ser: Optional[Any] = None

    def _open_unlocked(self) -> None:
        import serial

        if self._ser is None or not self._ser.is_open:
            try:
                self._ser = serial.Serial(
                    self.port,
                    self.baud_rate,
                    timeout=self.timeout,
                    write_timeout=self.timeout,
                    exclusive=self.exclusive,
                )
            except TypeError:
                logging.getLogger(__name__).warning(
                    "pyserial does not support exclusive=True on %s; opening without TIOCEXCL lock",
                    self.port,
                )
                self._ser = serial.Serial(
                    self.port,
                    self.baud_rate,
                    timeout=self.timeout,
                    write_timeout=self.timeout,
                )

    def open(self) -> None:
        with self._lock:
            self._open_unlocked()

    def send(self, payload: dict[str, Any]) -> None:
        raw = encode_wire(payload)
        with self._lock:
            self._open_unlocked()
            self._ser.write(raw)
            self._ser.flush()

    def close(self) -> None:
        with self._lock:
            if self._ser is not None:
                try:
                    if self._ser.is_open:
                        self._ser.flush()
                        self._ser.close()
                finally:
                    self._ser = None

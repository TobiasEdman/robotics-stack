"""Pure-Python pan-tilt turret tracking controller and safety limits.

Zero ROS or OpenCV dependencies so the full tracking loop, angle clamping,
rate limiting, LED lock indicator, and stop/centering behaviour are tested
directly on a laptop before touching hardware.

Angle units are DEGREES matching Waveshare's ESP32 firmware (T=133 / T=141):
  pan  in [-180, +180] deg (+pan = right in image)
  tilt in [ -30,  +90] deg (+tilt = up in image)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Optional

HW_PAN_MIN_DEG = -180.0
HW_PAN_MAX_DEG = 180.0
HW_TILT_MIN_DEG = -30.0
HW_TILT_MAX_DEG = 90.0


def clamp(value: float, lo: float, hi: float) -> float:
    return lo if value < lo else (hi if value > hi else value)


@dataclass(frozen=True)
class TurretConfig:
    """Safety envelope and proportional tracking parameters (all angles in degrees)."""

    # Conservative default envelope inside mechanical limits to protect cable slack & rear mast.
    pan_min_deg: float = -90.0
    pan_max_deg: float = 90.0
    tilt_min_deg: float = -20.0
    tilt_max_deg: float = 45.0
    # Default upward idle/search tilt so a floor-level rover looks up at seated/standing faces.
    home_tilt_deg: float = 40.0

    # Motion rate and servo speed limits.
    max_speed_deg_s: float = 60.0
    servo_speed: int = 60

    # Proportional gains in deg/s per unit normalized image error ([-0.5, +0.5]).
    # Tuned for ~70° x 52° FOV at 10 Hz (closed-loop gain ~0.30/tick: fast lock, no overshoot).
    kp_pan: float = 210.0
    kp_tilt: float = 160.0
    deadband: float = 0.06
    lock_error: float = 0.14
    lost_center_sec: float = 3.0
    min_score: float = 0.4

    # Head LED brightness (T=132 IO5, 0..255 PWM).
    led_idle: int = 0
    led_searching: int = 40
    led_locked: int = 200

    # Axis sign flips (+1.0 or -1.0) in case camera/servo polarity differs.
    pan_sign: float = 1.0
    tilt_sign: float = 1.0

    def __post_init__(self) -> None:
        if not (HW_PAN_MIN_DEG <= self.pan_min_deg < 0.0 < self.pan_max_deg <= HW_PAN_MAX_DEG):
            raise ValueError(
                f"pan limits must span 0 inside [{HW_PAN_MIN_DEG}, {HW_PAN_MAX_DEG}], "
                f"got [{self.pan_min_deg}, {self.pan_max_deg}]"
            )
        if not (HW_TILT_MIN_DEG <= self.tilt_min_deg < 0.0 < self.tilt_max_deg <= HW_TILT_MAX_DEG):
            raise ValueError(
                f"tilt limits must span 0 inside [{HW_TILT_MIN_DEG}, {HW_TILT_MAX_DEG}], "
                f"got [{self.tilt_min_deg}, {self.tilt_max_deg}]"
            )
        if not math.isfinite(self.home_tilt_deg) or not (HW_TILT_MIN_DEG <= self.home_tilt_deg <= HW_TILT_MAX_DEG):
            raise ValueError(
                f"home_tilt_deg must be inside [{HW_TILT_MIN_DEG}, {HW_TILT_MAX_DEG}], got {self.home_tilt_deg}"
            )
        if not math.isfinite(self.max_speed_deg_s) or self.max_speed_deg_s <= 0.0:
            raise ValueError("max_speed_deg_s must be > 0")
        if not (1 <= int(self.servo_speed) <= 200):
            raise ValueError("servo_speed must be in [1, 200]")
        if self.kp_pan < 0.0 or self.kp_tilt < 0.0:
            raise ValueError("proportional gains must be >= 0")
        if not (0.0 <= self.deadband < self.lock_error <= 1.0):
            raise ValueError("require 0 <= deadband < lock_error <= 1")
        if self.lost_center_sec < 0.0:
            raise ValueError("lost_center_sec must be >= 0")
        if not (0.0 <= self.min_score <= 1.0):
            raise ValueError("min_score must be in [0, 1]")
        for name, pwm in (
            ("led_idle", self.led_idle),
            ("led_searching", self.led_searching),
            ("led_locked", self.led_locked),
        ):
            if not (0 <= int(pwm) <= 255):
                raise ValueError(f"{name} must be in [0, 255], got {pwm}")
        if self.pan_sign not in (-1.0, 1.0) or self.tilt_sign not in (-1.0, 1.0):
            raise ValueError("pan_sign and tilt_sign must be -1.0 or 1.0")

    @property
    def effective_home_tilt_deg(self) -> float:
        """Home tilt clamped to the active [tilt_min_deg, tilt_max_deg] safety envelope."""
        return clamp(self.home_tilt_deg, self.tilt_min_deg, self.tilt_max_deg)


@dataclass(frozen=True)
class Detection:
    """Normalized image bounding box (0..1, origin at top-left)."""

    cx: float
    cy: float
    w: float
    h: float
    score: float = 1.0
    label: str = "person"

    def to_dict(self) -> dict:
        return {
            "cx": round(float(self.cx), 4),
            "cy": round(float(self.cy), 4),
            "w": round(float(self.w), 4),
            "h": round(float(self.h), 4),
            "score": round(float(self.score), 3),
            "label": str(self.label),
        }


@dataclass(frozen=True)
class TurretCommand:
    pan_deg: float
    tilt_deg: float
    speed: int
    led_head: int
    mode: str
    locked: bool
    error_x: float
    error_y: float

    def to_dict(self) -> dict:
        return {
            "pan_deg": round(self.pan_deg, 2),
            "tilt_deg": round(self.tilt_deg, 2),
            "speed": int(self.speed),
            "led_head": int(self.led_head),
            "mode": self.mode,
            "locked": bool(self.locked),
            "error_x": round(self.error_x, 4),
            "error_y": round(self.error_y, 4),
        }


def select_target(detections: Iterable[Detection], min_score: float = 0.4) -> Optional[Detection]:
    """Choose the most prominent valid detection (largest area * score)."""
    best: Optional[Detection] = None
    best_rank = -1.0
    for d in detections:
        if not (
            math.isfinite(d.cx)
            and math.isfinite(d.cy)
            and math.isfinite(d.w)
            and math.isfinite(d.h)
            and math.isfinite(d.score)
        ):
            continue
        if d.score < min_score or d.w <= 0.0 or d.h <= 0.0:
            continue
        if not (0.0 <= d.cx <= 1.0 and 0.0 <= d.cy <= 1.0):
            continue
        rank = d.w * d.h * d.score
        if rank > best_rank:
            best_rank = rank
            best = d
    return best


class TurretTracker:
    """Stateful proportional pan-tilt tracker with hard limits, deadband, and LED lock."""

    def __init__(self, cfg: Optional[TurretConfig] = None) -> None:
        self.cfg = cfg or TurretConfig()
        self.armed: bool = False
        self.pan_deg: float = 0.0
        self.tilt_deg: float = 0.0
        self._last_seen: Optional[float] = None
        self.last_target: Optional[Detection] = None

    def arm(self) -> None:
        self.armed = True

    def disarm(self) -> None:
        self.armed = False

    def stop(self) -> TurretCommand:
        """Disarm immediately, centre turret to (0, 0), and turn head LED off."""
        self.armed = False
        self.pan_deg = 0.0
        self.tilt_deg = 0.0
        self._last_seen = None
        self.last_target = None
        return TurretCommand(
            pan_deg=0.0,
            tilt_deg=0.0,
            speed=int(self.cfg.servo_speed),
            led_head=0,
            mode="stopped",
            locked=False,
            error_x=0.0,
            error_y=0.0,
        )

    def center(self) -> TurretCommand:
        """Command immediate home pose (0, effective_home_tilt_deg) with LED off (keeps current armed state)."""
        home_tilt = self.cfg.effective_home_tilt_deg
        self.pan_deg = 0.0
        self.tilt_deg = home_tilt
        self._last_seen = None
        self.last_target = None
        return TurretCommand(
            pan_deg=0.0,
            tilt_deg=home_tilt,
            speed=int(self.cfg.servo_speed),
            led_head=int(self.cfg.led_idle),
            mode="idle" if self.armed else "disarmed",
            locked=False,
            error_x=0.0,
            error_y=0.0,
        )

    def _slew_toward(self, target_pan: float, target_tilt: float, max_delta: float) -> None:
        d_pan = clamp(target_pan - self.pan_deg, -max_delta, max_delta)
        d_tilt = clamp(target_tilt - self.tilt_deg, -max_delta, max_delta)
        self.pan_deg = clamp(self.pan_deg + d_pan, self.cfg.pan_min_deg, self.cfg.pan_max_deg)
        self.tilt_deg = clamp(self.tilt_deg + d_tilt, self.cfg.tilt_min_deg, self.cfg.tilt_max_deg)

    def step(self, detections: Iterable[Detection], dt: float, now: float) -> TurretCommand:
        """Advance tracking by ``dt`` seconds at monotonic timestamp ``now``."""
        cfg = self.cfg
        dt_clamped = clamp(float(dt) if math.isfinite(dt) else 0.0, 0.0, 1.0)
        target = select_target(detections, cfg.min_score)
        self.last_target = target

        if not self.armed:
            return TurretCommand(
                pan_deg=self.pan_deg,
                tilt_deg=self.tilt_deg,
                speed=int(cfg.servo_speed),
                led_head=0,
                mode="disarmed",
                locked=False,
                error_x=(target.cx - 0.5) if target else 0.0,
                error_y=(0.5 - target.cy) if target else 0.0,
            )

        max_delta = cfg.max_speed_deg_s * dt_clamped

        if target is not None:
            self._last_seen = now
            err_x = target.cx - 0.5  # +right
            err_y = 0.5 - target.cy  # +up
            eff_x = 0.0 if abs(err_x) <= cfg.deadband else err_x
            eff_y = 0.0 if abs(err_y) <= cfg.deadband else err_y

            d_pan = clamp(cfg.pan_sign * cfg.kp_pan * eff_x * dt_clamped, -max_delta, max_delta)
            d_tilt = clamp(cfg.tilt_sign * cfg.kp_tilt * eff_y * dt_clamped, -max_delta, max_delta)

            self.pan_deg = clamp(self.pan_deg + d_pan, cfg.pan_min_deg, cfg.pan_max_deg)
            self.tilt_deg = clamp(self.tilt_deg + d_tilt, cfg.tilt_min_deg, cfg.tilt_max_deg)

            locked = math.hypot(err_x, err_y) <= cfg.lock_error
            led = int(cfg.led_locked if locked else cfg.led_searching)
            return TurretCommand(
                pan_deg=self.pan_deg,
                tilt_deg=self.tilt_deg,
                speed=int(cfg.servo_speed),
                led_head=led,
                mode="locked" if locked else "tracking",
                locked=locked,
                error_x=err_x,
                error_y=err_y,
            )

        # No target in frame: wait lost_center_sec before smoothly returning to (0, home_tilt_deg).
        if self._last_seen is None or (now - self._last_seen) >= cfg.lost_center_sec:
            home_tilt = cfg.effective_home_tilt_deg
            self._slew_toward(0.0, home_tilt, max_delta)
            centred = abs(self.pan_deg) < 1e-3 and abs(self.tilt_deg - home_tilt) < 1e-3
            if centred:
                self.pan_deg = 0.0
                self.tilt_deg = home_tilt
            return TurretCommand(
                pan_deg=self.pan_deg,
                tilt_deg=self.tilt_deg,
                speed=int(cfg.servo_speed),
                led_head=int(cfg.led_idle),
                mode="idle" if centred else "centering",
                locked=False,
                error_x=0.0,
                error_y=0.0,
            )

        return TurretCommand(
            pan_deg=self.pan_deg,
            tilt_deg=self.tilt_deg,
            speed=int(cfg.servo_speed),
            led_head=int(cfg.led_searching),
            mode="searching",
            locked=False,
            error_x=0.0,
            error_y=0.0,
        )

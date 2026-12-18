"""Pure-Python person-following wheel controller (no ROS, no OpenCV).

The turret (ugv_turret.TurretTracker) keeps the camera on the person. This controller
turns that into wheel commands:

  - drive forward when the person is farther than ``follow_dist_m`` (never reverses),
    capped at ``max_speed`` (0.60 m/s by default) and slew-limited;
  - turn the body towards where the turret is pointing, so the pan angle unwinds to zero;
  - a LiDAR front-sector guard that limits speed so the rover can always stop before
    ``stop_dist_m`` (and refuses to move forward on a stale scan);
  - voice commands always win over following (stop / manual drive / resume).

Units: metres, seconds, radians (angular z positive = counter-clockwise = left).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from ugv_turret.tracker import Detection, clamp

HW_MAX_SPEED = 0.80  # hard ceiling for any configured speed cap (m/s)

MODE_DISARMED = "disarmed"
MODE_FOLLOWING = "following"
MODE_SEARCHING = "searching"
MODE_HOLD = "hold"
MODE_MANUAL = "manual"
MODE_BLOCKED = "blocked"


@dataclass(frozen=True)
class FollowConfig:
    max_speed: float = 0.60  # m/s cap while following (requested demo speed)
    min_speed_cap: float = 0.10  # "slower" never goes below this
    follow_dist_m: float = 1.20
    dist_deadband_m: float = 0.15
    kv: float = 0.8  # (m/s) per metre of distance error
    max_accel: float = 0.6  # m/s^2
    max_decel: float = 1.5  # m/s^2
    min_drive_speed: float = 0.20  # breakaway speed on carpet (0.08 did not move the rover)
    max_turn: float = 0.8  # rad/s
    kp_turn: float = 1.2  # rad/s per rad of turret pan
    pan_deadband_deg: float = 4.0
    pan_slow_start_deg: float = 15.0  # above this, forward speed is scaled down...
    pan_slow_span_deg: float = 45.0  # ...reaching zero at start+span
    lost_timeout_s: float = 0.30  # coast this long on a missed detection, then brake
    # LiDAR guard
    stop_dist_m: float = 0.40
    brake_decel: float = 1.0  # m/s^2 assumed braking when computing the safe speed
    reaction_s: float = 0.35  # detector loop + wheel lag: distance covered before braking bites
    scan_timeout_s: float = 0.50
    front_half_width_deg: float = 25.0
    near_ignore_m: float = 0.12  # rear mast reads 2.7-6.5 cm
    max_range_m: float = 8.0
    forward_offset_deg: float = -90.0  # LiDAR angle that points forward on this rover
    angle_sign: float = 1.0
    # Voice manual override
    override_speed: float = 0.30
    override_turn: float = 0.8
    override_sec: float = 1.0
    speed_step: float = 0.10
    # Camera model (640 px wide, 70 deg HFOV) for distance from apparent width
    image_width_px: float = 640.0
    fx_px: float = 457.0
    face_width_m: float = 0.16
    person_width_m: float = 0.50

    def __post_init__(self) -> None:
        if not (0.0 < self.max_speed <= HW_MAX_SPEED):
            raise ValueError(f"max_speed must be in (0, {HW_MAX_SPEED}], got {self.max_speed}")
        if not (0.0 < self.min_speed_cap <= self.max_speed):
            raise ValueError("min_speed_cap must be in (0, max_speed]")
        if self.follow_dist_m <= self.stop_dist_m + self.dist_deadband_m:
            raise ValueError("follow_dist_m must exceed stop_dist_m + dist_deadband_m")
        if self.max_accel <= 0 or self.max_decel <= 0 or self.brake_decel <= 0:
            raise ValueError("accelerations must be > 0")
        if self.max_turn <= 0 or self.max_turn > 1.2:
            raise ValueError("max_turn must be in (0, 1.2] rad/s")
        if not (0.0 < self.override_speed <= self.max_speed):
            raise ValueError("override_speed must be in (0, max_speed]")
        if self.angle_sign not in (-1.0, 1.0):
            raise ValueError("angle_sign must be -1.0 or 1.0")


@dataclass(frozen=True)
class FollowCommand:
    linear: float
    angular: float
    mode: str
    dist_m: Optional[float] = None
    speed_cap: float = 0.0
    front_m: Optional[float] = None
    reason: str = ""


def estimate_distance_m(det: Detection, cfg: FollowConfig) -> Optional[float]:
    """Distance from the apparent width of the box (works for partial bodies / faces)."""
    width_px = float(det.w) * cfg.image_width_px
    if not math.isfinite(width_px) or width_px < 4.0:
        return None
    real_w = cfg.face_width_m if det.label == "face" else cfg.person_width_m
    return cfg.fx_px * real_w / width_px


def _wrap(a: float) -> float:
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


def front_min_m(
    angle_min: float, angle_increment: float, ranges: Sequence[float], cfg: FollowConfig
) -> Optional[float]:
    """Closest valid LiDAR return in the front sector; ``None`` if there is none (clear)."""
    best: Optional[float] = None
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r < cfg.near_ignore_m or r > cfg.max_range_m:
            continue
        a = _wrap(cfg.angle_sign * (math.degrees(angle_min + i * angle_increment) - cfg.forward_offset_deg))
        if abs(a) <= cfg.front_half_width_deg and (best is None or r < best):
            best = r
    return best


def safe_speed_limit(front_m: Optional[float], cfg: FollowConfig) -> float:
    """Highest forward speed from which the rover can still stop before ``stop_dist_m``.

    Solves ``margin = v * reaction + v^2 / (2 * decel)`` for ``v``.
    """
    if front_m is None:
        return HW_MAX_SPEED
    margin = front_m - cfg.stop_dist_m
    if margin <= 0.0:
        return 0.0
    a, r = cfg.brake_decel, cfg.reaction_s
    return a * (-r + math.sqrt(r * r + 2.0 * margin / a))


class FollowController:
    def __init__(self, cfg: Optional[FollowConfig] = None) -> None:
        self.cfg = cfg or FollowConfig()
        self.armed = False
        self.voice_hold = False
        self.speed_cap = self.cfg.max_speed
        self._v = 0.0
        self._last_target_t: Optional[float] = None
        self._last_target_v = 0.0
        self._manual: Optional[tuple[float, float]] = None
        self._manual_until = 0.0

    # ------------------------------------------------------------------ control
    def arm(self) -> None:
        self.armed = True
        self.voice_hold = False

    def disarm(self) -> None:
        self.armed = False
        self._v = 0.0
        self._manual = None
        self._last_target_t = None

    def stop(self) -> None:
        """Immediate stop (voice or UI). Following stays paused until ``follow()``."""
        self.voice_hold = True
        self._manual = None
        self._v = 0.0
        self._last_target_t = None

    def follow(self) -> None:
        self.voice_hold = False
        self._manual = None

    def manual(self, linear: float, angular: float, now: float) -> None:
        """Voice-commanded timed motion; following stays paused afterwards."""
        self.voice_hold = True
        self._manual = (clamp(linear, 0.0, self.cfg.override_speed), clamp(angular, -self.cfg.override_turn, self.cfg.override_turn))
        self._manual_until = now + self.cfg.override_sec

    def faster(self) -> float:
        self.speed_cap = min(self.cfg.max_speed, self.speed_cap + self.cfg.speed_step)
        return self.speed_cap

    def slower(self) -> float:
        self.speed_cap = max(self.cfg.min_speed_cap, self.speed_cap - self.cfg.speed_step)
        return self.speed_cap

    # --------------------------------------------------------------------- step
    def step(
        self,
        target: Optional[Detection],
        pan_deg: float,
        front_m: Optional[float],
        scan_age_s: Optional[float],
        now: float,
        dt: float,
    ) -> FollowCommand:
        cfg = self.cfg
        dt = clamp(float(dt) if math.isfinite(dt) else 0.0, 0.0, 0.5)
        if not self.armed:
            self._v = 0.0
            return FollowCommand(0.0, 0.0, MODE_DISARMED, speed_cap=self.speed_cap, front_m=front_m)

        scan_ok = scan_age_s is not None and scan_age_s <= cfg.scan_timeout_s
        limit = safe_speed_limit(front_m, cfg) if scan_ok else 0.0

        if self._manual is not None:
            if now < self._manual_until:
                lin, ang = self._manual
                lin = min(lin, limit)
                self._v = lin
                return FollowCommand(lin, ang, MODE_MANUAL, speed_cap=self.speed_cap, front_m=front_m,
                                     reason="voice override")
            self._manual = None
            self._v = 0.0

        if self.voice_hold:
            self._v = 0.0
            return FollowCommand(0.0, 0.0, MODE_HOLD, speed_cap=self.speed_cap, front_m=front_m,
                                 reason="voice hold: say 'follow me'")

        dist = estimate_distance_m(target, cfg) if target is not None else None
        if target is not None and dist is not None:
            self._last_target_t = now

        seen_recently = self._last_target_t is not None and (now - self._last_target_t) <= cfg.lost_timeout_s
        angular = 0.0
        if target is not None and dist is not None:
            err = dist - cfg.follow_dist_m
            if err > cfg.dist_deadband_m:
                v_target = min(self.speed_cap, cfg.kv * (err - cfg.dist_deadband_m) + cfg.min_drive_speed)
            else:
                v_target = 0.0  # in the band, or too close: never reverse
            apan = abs(pan_deg)
            if apan > cfg.pan_deadband_deg:
                angular = clamp(-cfg.kp_turn * math.radians(pan_deg), -cfg.max_turn, cfg.max_turn)
            slow = clamp(1.0 - (apan - cfg.pan_slow_start_deg) / cfg.pan_slow_span_deg, 0.0, 1.0)
            v_target *= slow
            self._last_target_v = v_target
            mode = MODE_FOLLOWING
        elif seen_recently:
            v_target = self._last_target_v  # coast through a single missed frame
            mode = MODE_FOLLOWING
        else:
            v_target = 0.0
            mode = MODE_SEARCHING

        # slew limit (with a jump to breakaway speed when starting from rest)
        if v_target > self._v:
            v_new = min(v_target, self._v + cfg.max_accel * dt)
            if v_target >= cfg.min_drive_speed and v_new < cfg.min_drive_speed:
                v_new = cfg.min_drive_speed
        else:
            v_new = max(v_target, self._v - cfg.max_decel * dt)

        reason = ""
        if v_new > limit:
            v_new = limit
            mode = MODE_BLOCKED if limit < cfg.min_drive_speed else mode
            reason = "stale LiDAR scan" if not scan_ok else "obstacle ahead"
        if 0.0 < v_new < cfg.min_drive_speed and v_target >= cfg.min_drive_speed and limit >= cfg.min_drive_speed:
            v_new = cfg.min_drive_speed
        self._v = max(0.0, v_new)
        return FollowCommand(self._v, angular, mode, dist_m=dist, speed_cap=self.speed_cap,
                             front_m=front_m, reason=reason)

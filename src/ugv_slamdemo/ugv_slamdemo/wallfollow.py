"""Wall following from a 2D LiDAR scan. Pure Python, no ROS, so it is tested on a laptop.

Frames: rover x forward, y left, angles counter-clockwise from forward (REP-103).
``forward_offset_deg`` is the LiDAR angle that points forward (-90 on this rover,
from the README). Output is a (linear m/s, angular rad/s) command, always within
the configured limits, never reversing.

Method: two beams on the wall side (perpendicular, and ``lookahead_deg`` ahead of it)
give the wall's angle and distance; a proportional-derivative-style controller
steers to hold ``target_m`` from the wall at a point ``lookahead_m`` ahead. An
obstacle in front slows the rover and then turns it on the spot away from the wall.
If the wall disappears (an open door or outside corner) the rover arcs towards
where it was.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple


@dataclass
class WallFollowConfig:
    forward_offset_deg: float = -90.0
    angle_sign: float = 1.0
    side: str = "right"  # wall to follow: "right" or "left"
    target_m: float = 0.45  # distance to hold from the wall
    max_speed: float = 0.12  # m/s, deliberately slow for the demo
    max_turn: float = 0.8  # rad/s
    kp: float = 2.0  # rad/s per metre of distance error
    lookahead_m: float = 0.30
    lookahead_deg: float = 45.0  # second beam, this far ahead of the perpendicular one
    beam_half_width_deg: float = 4.0  # median over this window around each beam
    front_half_width_deg: float = 25.0
    front_stop_m: float = 0.35  # turn on the spot if anything is this close in front
    front_slow_m: float = 0.80  # start slowing down here
    lost_wall_m: float = 1.20  # beyond this the wall is "gone"
    body_m: float = 0.25  # anything closer than this, in any direction, is avoided first
    near_ignore_m: float = 0.12  # rear mast reads 2.7-6.5 cm
    max_range_m: float = 8.0

    def __post_init__(self) -> None:
        if self.side not in ("right", "left"):
            raise ValueError("side must be 'right' or 'left'")
        if not 0 < self.front_stop_m < self.front_slow_m:
            raise ValueError("need 0 < front_stop_m < front_slow_m")
        if self.max_speed <= 0 or self.max_turn <= 0 or self.target_m <= 0:
            raise ValueError("max_speed, max_turn and target_m must be positive")

    @property
    def wall_sign(self) -> float:
        """+1 for a wall on the left, -1 for a wall on the right."""
        return 1.0 if self.side == "left" else -1.0


@dataclass
class Command:
    linear: float
    angular: float
    mode: str  # "follow", "slow", "turn", "find", "search", "avoid", "blind" (for logs and the demo page)
    wall_m: Optional[float] = None
    front_m: Optional[float] = None


def _wrap(a: float) -> float:
    a = math.fmod(a, 360.0)
    if a <= -180.0:
        a += 360.0
    elif a > 180.0:
        a -= 360.0
    return a


def _valid(r: float, cfg: WallFollowConfig) -> bool:
    return r is not None and math.isfinite(r) and cfg.near_ignore_m <= r <= cfg.max_range_m


def _rover_angles(angle_min: float, angle_increment: float, n: int, cfg: WallFollowConfig):
    for i in range(n):
        yield i, _wrap(cfg.angle_sign * (math.degrees(angle_min + i * angle_increment) - cfg.forward_offset_deg))


def _window(angle_min, angle_increment, ranges, centre_deg, half_deg, cfg) -> list:
    vals = []
    for i, a in _rover_angles(angle_min, angle_increment, len(ranges), cfg):
        if abs(_wrap(a - centre_deg)) <= half_deg and _valid(ranges[i], cfg):
            vals.append(ranges[i])
    return vals


def _median(vals) -> Optional[float]:
    if not vals:
        return None
    s = sorted(vals)
    m = len(s) // 2
    return s[m] if len(s) % 2 else 0.5 * (s[m - 1] + s[m])


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def step(angle_min: float, angle_increment: float, ranges: Sequence[float], cfg: WallFollowConfig) -> Command:
    """One control step from one scan."""
    s = cfg.wall_sign
    perp_deg = 90.0 * s  # -90 for a right wall
    ahead_deg = perp_deg - s * cfg.lookahead_deg  # towards the front: -45 for a right wall

    front_vals = _window(angle_min, angle_increment, ranges, 0.0, cfg.front_half_width_deg, cfg)
    front = min(front_vals) if front_vals else None

    # 0. Anything inside the body margin, in any direction (door frames, chair legs): move away.
    nearest = None
    for i, a_deg in _rover_angles(angle_min, angle_increment, len(ranges), cfg):
        r = ranges[i]
        if _valid(r, cfg) and (nearest is None or r < nearest[0]):
            nearest = (r, a_deg)
    if nearest is not None and nearest[0] < cfg.body_m:
        r_n, a_n = nearest
        away = -1.0 if a_n > 0 else 1.0  # obstacle on the left: turn right, and the other way round
        # Turn on the spot if the obstacle is in the front half, or if moving forward is
        # not safe either; only creep forward when the way ahead is clear.
        if abs(a_n) < 100.0 or (front is not None and front < cfg.front_slow_m):
            return Command(0.0, away * 0.6 * cfg.max_turn, "avoid", None, r_n)
        return Command(0.5 * cfg.max_speed, away * 0.3 * cfg.max_turn, "avoid", None, r_n)

    b = _median(_window(angle_min, angle_increment, ranges, perp_deg, cfg.beam_half_width_deg, cfg))
    a = _median(_window(angle_min, angle_increment, ranges, ahead_deg, cfg.beam_half_width_deg, cfg))

    # 1. Something close in front: stop and turn on the spot, away from the wall.
    if front is not None and front < cfg.front_stop_m:
        return Command(0.0, -s * 0.6 * cfg.max_turn, "turn", b, front)

    speed = cfg.max_speed
    mode = "follow"
    if front is not None and front < cfg.front_slow_m:
        speed *= clamp((front - cfg.front_stop_m) / (cfg.front_slow_m - cfg.front_stop_m), 0.25, 1.0)
        mode = "slow"

    # 2. No wall on our side: arc towards where it should be (outside corner, doorway).
    # The arc's radius is the target distance, so the rover swings round the end of a
    # wall (a door frame) at about that distance instead of clipping it.
    # If there is no wall behind us on that side either, we are in open space: head on
    # gently curving towards the wall side until something turns up in front.
    if b is None or b > cfg.lost_wall_m:
        v = 0.6 * speed
        behind = _window(angle_min, angle_increment, ranges, perp_deg + s * 35.0, 30.0, cfg)
        if behind and min(behind) < cfg.lost_wall_m:
            return Command(v, clamp(s * v / cfg.target_m, -cfg.max_turn, cfg.max_turn), "find", b, front)
        return Command(speed, clamp(s * speed / 3.0, -cfg.max_turn, cfg.max_turn), "search", b, front)

    # 3. Follow: wall angle from two beams, distance projected ahead.
    th = math.radians(cfg.lookahead_deg)
    if a is None:
        alpha = 0.0
    else:
        alpha = math.atan2(a * math.cos(th) - b, a * math.sin(th))  # >0: heading away from the wall
    dist = b * math.cos(alpha)
    future = dist + cfg.lookahead_m * math.sin(alpha)
    err = future - cfg.target_m  # >0: too far from the wall
    ang = clamp(s * cfg.kp * err, -cfg.max_turn, cfg.max_turn)
    # Slow down while turning hard, so corners stay tidy.
    speed *= 1.0 - 0.5 * abs(ang) / cfg.max_turn
    if front is not None and front < cfg.front_slow_m:
        ang = clamp(ang - s * 0.3 * cfg.max_turn, -cfg.max_turn, cfg.max_turn)  # start turning before the corner
    return Command(clamp(speed, 0.0, cfg.max_speed), ang, mode, dist, front)


def stop(reason: str = "blind") -> Command:
    return Command(0.0, 0.0, reason)

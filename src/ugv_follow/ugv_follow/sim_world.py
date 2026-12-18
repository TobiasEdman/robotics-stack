"""Headless 2D simulation of person following (used by tests and runnable directly).

    cd src/ugv_follow && python3 -m ugv_follow.sim_world

World: a rectangular room with a person walking waypoints, a skid-steer rover with the
exact ``TurretTracker`` + ``FollowController`` control loops, a pinhole camera model that
feeds them box detections, and a LiDAR front-sector range cast against walls and the
person. The rover's real speed/accel limits are applied to the simulated wheels.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Optional

from ugv_turret.tracker import Detection, TurretConfig, TurretTracker

from .controller import FollowConfig, FollowController

HFOV_DEG = 70.0
PERSON_R = 0.25  # person as a disc for the LiDAR


@dataclass
class World:
    room: tuple[float, float, float, float] = (-4.0, -3.0, 4.0, 3.0)  # xmin, ymin, xmax, ymax
    rover: list = field(default_factory=lambda: [-3.0, 0.0, 0.0])  # x, y, heading
    person: list = field(default_factory=lambda: [-1.0, 0.0])
    present: bool = True


def _ray_wall(world: World, x: float, y: float, a: float) -> float:
    xmin, ymin, xmax, ymax = world.room
    dx, dy = math.cos(a), math.sin(a)
    ts = []
    if abs(dx) > 1e-9:
        ts += [(xmin - x) / dx, (xmax - x) / dx]
    if abs(dy) > 1e-9:
        ts += [(ymin - y) / dy, (ymax - y) / dy]
    return min(t for t in ts if t > 1e-6)


def _ray_disc(x: float, y: float, a: float, cx: float, cy: float, r: float) -> Optional[float]:
    dx, dy = math.cos(a), math.sin(a)
    fx, fy = x - cx, y - cy
    b = 2 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - r * r
    disc = b * b - 4 * c
    if disc < 0:
        return None
    t = (-b - math.sqrt(disc)) / 2
    return t if t > 1e-6 else None


def lidar_front_min(world: World, half_deg: float = 25.0) -> Optional[float]:
    x, y, th = world.rover
    best = None
    n = int(2 * half_deg) + 1
    for k in range(n):
        a = th + math.radians(-half_deg + k * (2 * half_deg) / max(1, n - 1))
        r = _ray_wall(world, x, y, a)
        if world.present:
            rp = _ray_disc(x, y, a, world.person[0], world.person[1], PERSON_R)
            if rp is not None:
                r = min(r, rp)
        best = r if best is None else min(best, r)
    return best


def camera_detection(world: World, pan_deg: float, tilt_deg: float, cfg: FollowConfig) -> Optional[Detection]:
    if not world.present:
        return None
    x, y, th = world.rover
    px, py = world.person
    dx, dy = px - x, py - y
    dist = math.hypot(dx, dy)
    if dist < 0.15:
        return None
    bearing = math.degrees(math.atan2(dy, dx) - th)
    bearing = (bearing + 180.0) % 360.0 - 180.0
    cam = -pan_deg  # +pan = right = clockwise = negative world angle
    rel = bearing - cam
    cx = 0.5 - rel / HFOV_DEG  # left of the optical axis (rel > 0) appears at smaller cx
    if cx < 0.02 or cx > 0.98:
        return None
    w = cfg.fx_px * cfg.person_width_m / dist / cfg.image_width_px
    return Detection(cx=cx, cy=0.5, w=min(w, 0.9), h=min(w * 3.2, 0.95), score=0.9, label="person")


@dataclass
class SimResult:
    max_speed: float = 0.0
    max_accel: float = 0.0
    min_front: float = 99.0
    min_front_driving: float = 99.0  # LiDAR front distance at any tick where the rover drove forward
    min_person_dist: float = 99.0
    dist_samples: list = field(default_factory=list)
    speeds: list = field(default_factory=list)
    events: list = field(default_factory=list)


def run(
    seconds: float,
    person_path: Callable[[float], tuple[float, float, bool]],
    *,
    follow_cfg: Optional[FollowConfig] = None,
    turret_cfg: Optional[TurretConfig] = None,
    voice_script: Optional[dict] = None,
    dt: float = 0.1,
    world: Optional[World] = None,
    wheel_lag: float = 0.15,
) -> tuple[World, SimResult]:
    fcfg = follow_cfg or FollowConfig()
    tcfg = turret_cfg or TurretConfig()
    world = world or World()
    tracker = TurretTracker(tcfg)
    tracker.arm()
    ctl = FollowController(fcfg)
    ctl.arm()
    res = SimResult()
    v_wheel, w_wheel = 0.0, 0.0
    prev_v = 0.0
    n = int(seconds / dt)
    for k in range(n):
        t = k * dt
        px, py, present = person_path(t)
        world.person[0], world.person[1], world.present = px, py, present
        if voice_script:
            for vt in [vt for vt in voice_script if vt <= t]:
                action = voice_script.pop(vt)
                action(ctl, t)
                res.events.append((t, "voice"))
        det = camera_detection(world, tracker.pan_deg, tracker.tilt_deg, fcfg)
        tracker.step([det] if det else [], dt, t)
        target = tracker.last_target
        front = lidar_front_min(world)
        cmd = ctl.step(target, tracker.pan_deg, front, 0.05, t, dt)
        # first-order wheel response
        a = dt / (wheel_lag + dt)
        v_wheel += a * (cmd.linear - v_wheel)
        w_wheel += a * (cmd.angular - w_wheel)
        x, y, th = world.rover
        x += v_wheel * math.cos(th) * dt
        y += v_wheel * math.sin(th) * dt
        th += w_wheel * dt
        world.rover = [x, y, th]
        res.max_speed = max(res.max_speed, cmd.linear)
        res.max_accel = max(res.max_accel, abs(cmd.linear - prev_v) / dt)
        prev_v = cmd.linear
        res.min_front = min(res.min_front, lidar_front_min(world) or 99.0)
        if cmd.linear > 0.01:
            res.min_front_driving = min(res.min_front_driving, front if front is not None else 99.0)
        if present:
            res.min_person_dist = min(res.min_person_dist, math.hypot(px - x, py - y) - PERSON_R)
            res.dist_samples.append((t, math.hypot(px - x, py - y)))
        res.speeds.append((t, cmd.linear, cmd.mode))
    return world, res


def lap_path(t: float) -> tuple[float, float, bool]:
    """Person walks a slow rectangle at ~0.5 m/s, pausing now and then."""
    pts = [(-1.0, 0.0), (2.5, 0.0), (2.5, 2.0), (-2.0, 2.0), (-2.0, -1.5), (1.0, -1.5)]
    speed = 0.5
    seg_t = [math.dist(pts[i], pts[(i + 1) % len(pts)]) / speed for i in range(len(pts))]
    total = sum(seg_t) + 2.0 * len(pts)  # 2 s pause at each corner
    tt = t % total
    for i, st in enumerate(seg_t):
        if tt < st:
            a, b = pts[i], pts[(i + 1) % len(pts)]
            f = tt / st
            return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, True
        tt -= st
        if tt < 2.0:
            b = pts[(i + 1) % len(pts)]
            return b[0], b[1], True
        tt -= 2.0
    return pts[0][0], pts[0][1], True


def main() -> None:
    world, res = run(120.0, lap_path)
    ds = [d for _, d in res.dist_samples]
    print(f"max speed {res.max_speed:.2f} m/s, max accel {res.max_accel:.2f} m/s^2")
    print(f"min LiDAR front {res.min_front:.2f} m (while driving forward: {res.min_front_driving:.2f} m), "
          f"closest to person {res.min_person_dist:.2f} m")
    print(f"person distance: min {min(ds):.2f} / median {sorted(ds)[len(ds)//2]:.2f} / max {max(ds):.2f} m")


if __name__ == "__main__":
    main()

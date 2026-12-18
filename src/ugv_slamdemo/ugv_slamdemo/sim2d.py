"""Tiny 2D world for testing the wall follower without Gazebo.

A world is a list of wall segments. The rover is a point with a heading, driven as a
unicycle; scans are ray-cast from it and returned in the LiDAR's own frame, so the
same angle conversion as on the rover is exercised.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Segment = Tuple[Tuple[float, float], Tuple[float, float]]


def box(cx: float, cy: float, hx: float, hy: float) -> List[Segment]:
    p = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
    return [(p[i], p[(i + 1) % 4]) for i in range(4)]


def polygon(points: Sequence[Tuple[float, float]]) -> List[Segment]:
    return [(points[i], points[(i + 1) % len(points)]) for i in range(len(points))]


def _ray_segment(ox, oy, dx, dy, seg: Segment) -> Optional[float]:
    (x1, y1), (x2, y2) = seg
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    t = ((x1 - ox) * ey - (y1 - oy) * ex) / den
    u = ((x1 - ox) * dy - (y1 - oy) * dx) / den
    return t if t > 0 and 0 <= u <= 1 else None


def point_segment_distance(px, py, seg: Segment) -> float:
    (x1, y1), (x2, y2) = seg
    ex, ey = x2 - x1, y2 - y1
    L2 = ex * ex + ey * ey
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / L2))
    return math.hypot(px - (x1 + t * ex), py - (y1 + t * ey))


@dataclass
class Pose:
    x: float
    y: float
    yaw: float  # radians


def scan(world: List[Segment], pose: Pose, forward_offset_deg: float = -90.0, angle_sign: float = 1.0,
         n_rays: int = 450, max_range: float = 12.0, noise_m: float = 0.0, rng=None):
    """Ranges in the LiDAR frame: (angle_min, angle_increment, ranges)."""
    angle_min, inc = -math.pi, 2 * math.pi / n_rays
    ranges = []
    for i in range(n_rays):
        lidar_deg = math.degrees(angle_min + i * inc)
        rover_rad = math.radians(angle_sign * (lidar_deg - forward_offset_deg))
        a = pose.yaw + rover_rad
        dx, dy = math.cos(a), math.sin(a)
        best = math.inf
        for seg in world:
            t = _ray_segment(pose.x, pose.y, dx, dy, seg)
            if t is not None and t < best:
                best = t
        if best > max_range:
            best = math.inf
        elif noise_m and rng is not None:
            best += rng.gauss(0.0, noise_m)
        ranges.append(best)
    return angle_min, inc, ranges


def drive(pose: Pose, linear: float, angular: float, dt: float) -> Pose:
    yaw = pose.yaw + angular * dt
    return Pose(pose.x + linear * math.cos(yaw) * dt, pose.y + linear * math.sin(yaw) * dt, yaw)


def clearance(world: List[Segment], pose: Pose) -> float:
    return min(point_segment_distance(pose.x, pose.y, s) for s in world)


def office_world() -> List[Segment]:
    """A 12 m x 8 m floor: a hall at the bottom, two rooms at the top, doors between them, one pillar."""
    world = box(0, 0, 6, 4)
    world += [((-6, 0), (-4, 0)), ((-3, 0), (2, 0)), ((3, 0), (6, 0))]  # wall with two doors
    world += [((0, 0), (0, 2.5)), ((0, 3.3), (0, 4))]  # wall between the rooms, with a door
    world += box(-2, -2, 0.3, 0.3)  # pillar in the hall
    return world

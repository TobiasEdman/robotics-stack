"""Synthetic LiDAR scans for playing the theremin without the rover.

Hands are circles placed in the rover frame (x forward, y left, metres). The scan is
produced in the LiDAR's own frame, so the simulator exercises the same angle
conversion as the real rover. The rear camera mast and a square room are included,
like the real surroundings.
"""
from __future__ import annotations

import math
from typing import Iterable, Optional, Tuple

from .mapping import Scan, ThereminConfig, lidar_to_rover_deg

HAND_RADIUS_M = 0.04
MAST_RANGE_M = 0.05  # measured on our Waveshare UGV Rover PT: rear mast returns 2.7-6.5 cm
MAST_HALF_WIDTH_DEG = 8.0
ROOM_HALF_SIZE_M = 2.5


def _ray_circle(ux: float, uy: float, cx: float, cy: float, r: float) -> Optional[float]:
    proj = ux * cx + uy * cy
    d2 = cx * cx + cy * cy - proj * proj
    if d2 > r * r:
        return None
    t = proj - math.sqrt(r * r - d2)
    return t if t > 0 else None


def _ray_room(ux: float, uy: float, half: float) -> float:
    ts = [half / abs(c) for c in (ux, uy) if abs(c) > 1e-9]
    return min(ts)


def synth_scan(
    hands: Iterable[Tuple[float, float]],
    cfg: ThereminConfig,
    n_rays: int = 450,  # about what a D500/LD19 gives per turn
    hand_radius_m: float = HAND_RADIUS_M,
    mast: bool = True,
    room_half_size_m: Optional[float] = ROOM_HALF_SIZE_M,
) -> Scan:
    hands = list(hands)
    inc = 2.0 * math.pi / n_rays
    angle_min = -math.pi
    ranges = []
    for i in range(n_rays):
        a_rover = math.radians(lidar_to_rover_deg(angle_min + i * inc, cfg))
        ux, uy = math.cos(a_rover), math.sin(a_rover)
        best = math.inf
        if room_half_size_m:
            best = _ray_room(ux, uy, room_half_size_m)
        for cx, cy in hands:
            t = _ray_circle(ux, uy, cx, cy, hand_radius_m)
            if t is not None and t < best:
                best = t
        if mast and abs(abs(math.degrees(a_rover)) - 180.0) <= MAST_HALF_WIDTH_DEG:
            best = min(best, MAST_RANGE_M)
        ranges.append(best)
    return Scan(angle_min=angle_min, angle_increment=inc, ranges=ranges)

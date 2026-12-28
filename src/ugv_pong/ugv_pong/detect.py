"""Find the two Pong players in a LiDAR scan. Pure Python, no ROS.

Players stand on either side of the rover. Walking forward or back moves their
paddle up or down. Frames as in ugv_theremin: rover x forward, y left, angles
counter-clockwise from forward.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

from ugv_theremin.mapping import Scan, lidar_to_rover_deg, scan_points


@dataclass
class PongConfig:
    forward_offset_deg: float = -90.0  # LiDAR angle pointing forward (measured on our Waveshare UGV Rover PT; 0.0 in sim)
    angle_sign: float = 1.0
    left_sector_deg: Tuple[float, float] = (20.0, 160.0)
    right_sector_deg: Tuple[float, float] = (-160.0, -20.0)
    near_m: float = 0.30  # closer is the rover itself, or someone leaning over it
    far_m: float = 2.50  # beyond this is the room, not a player
    cluster_m: float = 0.35  # points within this distance belong to the same cluster
    max_width_m: float = 0.80  # wider clusters (for example walls) are rejected
    min_points: int = 3  # fewer returns is noise, not a person
    court_half_m: float = 1.0  # walking this far forward or back moves the paddle to the end

    def __post_init__(self) -> None:
        if not 0 < self.near_m < self.far_m:
            raise ValueError("need 0 < near_m < far_m")
        if self.court_half_m <= 0 or self.cluster_m <= 0 or self.max_width_m <= 0 or self.min_points < 1:
            raise ValueError("court_half_m, cluster_m and max_width_m must be positive, min_points at least 1")


@dataclass
class Player:
    x: float  # rover frame, metres forward
    y: float  # rover frame, metres left
    paddle: float  # -1 (back) .. 1 (forward)
    points: int

    def to_dict(self) -> dict:
        return {"x": round(self.x, 3), "y": round(self.y, 3), "paddle": round(self.paddle, 3), "points": self.points}


def _cluster_width(comp: List[Tuple[float, float, float]]) -> float:
    """Fast 2-pass lower-bound/approximate diameter of a 2D point cluster."""
    p0 = comp[0]
    p1 = max(comp, key=lambda p: math.hypot(p[1] - p0[1], p[2] - p0[2]))
    return max(math.hypot(p[1] - p1[1], p[2] - p1[2]) for p in comp)


def find_player(scan: Scan, sector_deg: Tuple[float, float], cfg: PongConfig) -> Optional[Player]:
    """The nearest person-sized cluster of returns in a sector."""
    lo, hi = sector_deg
    pts: List[Tuple[float, float, float]] = []
    for i, r in enumerate(scan.ranges):
        if r is None or not math.isfinite(r) or r < cfg.near_m or r > cfg.far_m:
            continue
        a = lidar_to_rover_deg(scan.angle_min + i * scan.angle_increment, cfg)
        if lo <= a <= hi:
            t = math.radians(a)
            pts.append((r, r * math.cos(t), r * math.sin(t)))
    if len(pts) < cfg.min_points:
        return None
    # Connected-component clustering by Euclidean distance avoids +/-180 deg wrap
    # splits and prevents a single closer stray return from masking a real player.
    visited = [False] * len(pts)
    candidates: List[List[Tuple[float, float, float]]] = []
    cluster_m = cfg.cluster_m
    for start in range(len(pts)):
        if visited[start]:
            continue
        visited[start] = True
        queue = [start]
        comp: List[Tuple[float, float, float]] = []
        while queue:
            idx = queue.pop()
            p = pts[idx]
            comp.append(p)
            for j in range(len(pts)):
                if not visited[j]:
                    q = pts[j]
                    if math.hypot(p[1] - q[1], p[2] - q[2]) <= cluster_m:
                        visited[j] = True
                        queue.append(j)
        if len(comp) >= cfg.min_points and _cluster_width(comp) <= cfg.max_width_m:
            candidates.append(comp)
    if not candidates:
        return None
    cluster = min(candidates, key=lambda comp: min(r for r, _, _ in comp))
    cx = sum(x for _, x, _ in cluster) / len(cluster)
    cy = sum(y for _, _, y in cluster) / len(cluster)
    paddle = max(-1.0, min(1.0, cx / cfg.court_half_m))
    return Player(x=cx, y=cy, paddle=paddle, points=len(cluster))


def detect(scan: Scan, cfg: PongConfig, with_points: bool = True) -> dict:
    """One message for the page: both players (or None) and the scan for drawing."""
    left = find_player(scan, cfg.left_sector_deg, cfg)
    right = find_player(scan, cfg.right_sector_deg, cfg)
    pts = scan_points(scan, cfg, max_range_m=cfg.far_m + 0.5, step=2) if with_points else []
    return {
        "left": left.to_dict() if left else None,
        "right": right.to_dict() if right else None,
        "points": [[round(x, 3), round(y, 3)] for x, y in pts],
    }

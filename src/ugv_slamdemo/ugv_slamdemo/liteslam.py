"""Lightweight 2D LiDAR SLAM: scan-to-map matching, no odometry needed. Pure Python.

For when slam_toolbox or calibrated wheel odometry is not available. Each scan is
matched against the map built so far (a correlative search around the predicted
pose, coarse then fine), then added to the map. It suits a slow indoor rover; it
has no loop closure, so a long run drifts slowly.

Frames: map x/y in metres, yaw anticlockwise. Scans come in the LiDAR frame and are
turned into rover-frame points with ``forward_offset_deg`` / ``angle_sign``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float]


@dataclass
class LiteSlamConfig:
    forward_offset_deg: float = -90.0
    angle_sign: float = 1.0
    resolution: float = 0.05
    size_m: float = 40.0  # square map centred on the start
    min_range: float = 0.15  # rear mast
    max_range: float = 8.0
    match_points: int = 120  # points used for matching (subsampled)
    search_xy_m: float = 0.10  # coarse search half-width (step 5 cm)
    search_yaw_deg: float = 6.0  # (step 2 degrees); then a fine search at 1 cm and 0.5 degrees
    min_score: float = 0.25  # fraction of points that must land on walls to accept a match
    update_move_m: float = 0.04  # add a scan to the map after this much motion...
    update_turn_deg: float = 2.5  # ...or this much turning


def scan_to_points(angle_min: float, angle_increment: float, ranges: Sequence[float],
                   cfg: LiteSlamConfig) -> List[Point]:
    pts = []
    for i, r in enumerate(ranges):
        if r is None or not math.isfinite(r) or r < cfg.min_range or r > cfg.max_range:
            continue
        a = math.radians(cfg.angle_sign * (math.degrees(angle_min + i * angle_increment) - cfg.forward_offset_deg))
        pts.append((r * math.cos(a), r * math.sin(a)))
    return pts


class LiteSlam:
    def __init__(self, cfg: Optional[LiteSlamConfig] = None) -> None:
        self.cfg = cfg or LiteSlamConfig()
        c = self.cfg
        self.n = int(c.size_m / c.resolution)
        self.origin = -c.size_m / 2.0
        self.logodds = [0.0] * (self.n * self.n)
        self.seen = bytearray(self.n * self.n)
        self.pose = (0.0, 0.0, 0.0)
        self.last_map_pose: Optional[Tuple[float, float, float]] = None
        self.scans = 0
        self.last_score = 1.0
        self.version = 0
        self.bbox: Optional[List[int]] = None  # [c0, r0, c1, r1] of everything seen

    def reset(self) -> None:
        """Clear the map and return the pose to the origin."""
        self.logodds = [0.0] * (self.n * self.n)
        self.seen = bytearray(self.n * self.n)
        self.pose = (0.0, 0.0, 0.0)
        self.last_map_pose = None
        self.scans = 0
        self.last_score = 1.0
        self.bbox = None
        self.version += 1

    # --- grid helpers ---
    def _cell(self, x: float, y: float) -> int:
        c = int((x - self.origin) / self.cfg.resolution)
        r = int((y - self.origin) / self.cfg.resolution)
        if 0 <= c < self.n and 0 <= r < self.n:
            return r * self.n + c
        return -1

    def _hit_value(self, x: float, y: float) -> float:
        i = self._cell(x, y)
        if i < 0:
            return 0.0
        v = self.logodds[i]
        return 1.0 if v > 1.5 else (0.5 if v > 0.4 else 0.0)

    # --- matching ---
    def _score(self, pts: Sequence[Point], x: float, y: float, yaw: float) -> float:
        c, s = math.cos(yaw), math.sin(yaw)
        total = 0.0
        for px, py in pts:
            total += self._hit_value(x + c * px - s * py, y + s * px + c * py)
        return total / max(1, len(pts))

    def _search(self, pts, x0, y0, t0, half_xy, step_xy, half_yaw, step_yaw):
        best = (-1.0, x0, y0, t0)
        nxy = int(round(half_xy / step_xy))
        nyaw = int(round(half_yaw / step_yaw))
        for k in range(-nyaw, nyaw + 1):
            t = t0 + k * step_yaw
            for i in range(-nxy, nxy + 1):
                for j in range(-nxy, nxy + 1):
                    sc = self._score(pts, x0 + i * step_xy, y0 + j * step_xy, t)
                    # On a tie keep the predicted pose (k = i = j = 0), so it does not drift at rest.
                    if sc > best[0] + 1e-9 or (abs(sc - best[0]) <= 1e-9 and abs(i) + abs(j) + abs(k) < 1e-9):
                        best = (sc, x0 + i * step_xy, y0 + j * step_xy, t)
        return best

    def match(self, pts: Sequence[Point], predicted: Tuple[float, float, float]) -> Tuple[float, Tuple[float, float, float]]:
        c = self.cfg
        step = max(1, len(pts) // c.match_points)
        sub = pts[::step]
        x0, y0, t0 = predicted
        sc, x, y, t = self._search(sub, x0, y0, t0, c.search_xy_m, 0.05, math.radians(c.search_yaw_deg), math.radians(2.0))
        sc, x, y, t = self._search(sub, x, y, t, 0.02, 0.01, math.radians(1.0), math.radians(0.5))
        return sc, (x, y, t)

    # --- mapping ---
    def _integrate(self, pts: Sequence[Point], pose: Tuple[float, float, float]) -> None:
        x0, y0, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        res = self.cfg.resolution
        for px, py in pts[::2]:
            hx, hy = x0 + c * px - s * py, y0 + s * px + c * py
            d = math.hypot(hx - x0, hy - y0)
            n = int(d / res)
            if n > 0:
                dx, dy = (hx - x0) / d * res, (hy - y0) / d * res
                for k in range(n - 1):
                    i = self._cell(x0 + k * dx, y0 + k * dy)
                    if i >= 0:
                        self.logodds[i] = max(-3.0, self.logodds[i] - 0.4)
                        self.seen[i] = 1
            i = self._cell(hx, hy)
            if i >= 0:
                self.logodds[i] = min(5.0, self.logodds[i] + 1.6)
                self.seen[i] = 1
                self._grow(i)
        self._grow(self._cell(x0, y0))
        self.last_map_pose = pose
        self.version += 1

    def update(self, pts: Sequence[Point], predicted_delta: Tuple[float, float, float] = (0.0, 0.0, 0.0)
               ) -> Tuple[float, float, float]:
        """Add one scan (rover-frame points). ``predicted_delta`` is the expected motion since
        the last scan in the rover frame (for example from the velocity command): dx, dy, dyaw."""
        if len(pts) < 10:
            # Empty or nearly empty scan (LiDAR spinning up, or nothing in range): keep the
            # pose and do not start the map from it.
            return self.pose
        x, y, t = self.pose
        ddx, ddy, dt = predicted_delta
        pred = (x + math.cos(t) * ddx - math.sin(t) * ddy, y + math.sin(t) * ddx + math.cos(t) * ddy, t + dt)
        if self.scans == 0:
            self.pose = (0.0, 0.0, 0.0)
            self._integrate(pts, self.pose)
            # A second pass makes the first walls solid enough to match against.
            self._integrate(pts, self.pose)
        else:
            sc, est = self.match(pts, pred)
            self.last_score = sc
            if sc >= self.cfg.min_score:
                self.pose = est
            else:
                self.pose = pred  # poor match (too few walls): trust the prediction for now
            lx, ly, lt = self.last_map_pose
            moved = math.hypot(self.pose[0] - lx, self.pose[1] - ly)
            turned = abs(math.degrees(math.atan2(math.sin(self.pose[2] - lt), math.cos(self.pose[2] - lt))))
            if sc >= self.cfg.min_score and (moved > self.cfg.update_move_m or turned > self.cfg.update_turn_deg):
                self._integrate(pts, self.pose)
        self.scans += 1
        return self.pose

    def occupancy(self) -> List[int]:
        """nav_msgs/OccupancyGrid-style data: -1 unknown, 0 free, 100 occupied."""
        return [-1 if not s else (100 if v > 1.5 else (0 if v < 0 else 50)) for v, s in zip(self.logodds, self.seen)]

    def _grow(self, i: int) -> None:
        if i < 0:
            return
        r, c = divmod(i, self.n)
        if self.bbox is None:
            self.bbox = [c, r, c, r]
        else:
            b = self.bbox
            b[0], b[1], b[2], b[3] = min(b[0], c), min(b[1], r), max(b[2], c), max(b[3], r)

    def cropped(self):
        """The seen part of the map: (width, height, origin_x, origin_y, data) for an OccupancyGrid."""
        if self.bbox is None:
            return None
        c0, r0, c1, r1 = self.bbox
        c0, r0 = max(0, c0 - 2), max(0, r0 - 2)
        c1, r1 = min(self.n - 1, c1 + 2), min(self.n - 1, r1 + 2)
        w, h = c1 - c0 + 1, r1 - r0 + 1
        data = []
        for r in range(r0, r1 + 1):
            row_lo = self.logodds[r * self.n + c0:r * self.n + c1 + 1]
            row_seen = self.seen[r * self.n + c0:r * self.n + c1 + 1]
            data.extend(-1 if not sn else (100 if v > 1.5 else (0 if v < 0 else 50)) for v, sn in zip(row_lo, row_seen))
        res = self.cfg.resolution
        return w, h, self.origin + c0 * res, self.origin + r0 * res, data

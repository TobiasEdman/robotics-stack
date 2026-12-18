"""The whole demo on a laptop: an office floor, the wall follower and a live map.

    cd src/ugv_slamdemo && python3 -m ugv_slamdemo.sim_demo     # then open http://127.0.0.1:8092/

No ROS and no rover. By default the map and the rover's position come from the
lightweight SLAM (liteslam), the same code the rover runs, working from noisy
simulated scans only. ``--slam truth`` maps from the true position instead.
"""
from __future__ import annotations

import argparse
import math
import random
import threading
import time

from . import sim2d
from .mapview import MapViewServer
from .liteslam import LiteSlam, scan_to_points
from .wallfollow import WallFollowConfig, step, stop

RES = 0.05
X0, Y0, X1, Y1 = -6.5, -4.5, 6.5, 4.5


class Grid:
    def __init__(self) -> None:
        self.w, self.h = int((X1 - X0) / RES), int((Y1 - Y0) / RES)
        self.lo = [0.0] * (self.w * self.h)
        self.seen = [False] * (self.w * self.h)

    def _idx(self, x: float, y: float):
        c, r = int((x - X0) / RES), int((y - Y0) / RES)
        return r * self.w + c if 0 <= c < self.w and 0 <= r < self.h else None

    def add_ray(self, x, y, a, r, hit: bool) -> None:
        n = int(r / RES)
        dx, dy = math.cos(a) * RES, math.sin(a) * RES
        for k in range(n):
            i = self._idx(x + k * dx, y + k * dy)
            if i is not None:
                self.lo[i] = max(-4.0, self.lo[i] - 0.6)
                self.seen[i] = True
        if hit:
            i = self._idx(x + r * math.cos(a), y + r * math.sin(a))
            if i is not None:
                self.lo[i] = min(6.0, self.lo[i] + 2.5)
                self.seen[i] = True

    def data(self):
        return [-1 if not s else (100 if v > 1.0 else 0) for v, s in zip(self.lo, self.seen)]


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Wall following + mapping demo on a laptop")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8092)
    ap.add_argument("--speed", type=float, default=4.0, help="simulation speed-up (1 = real time)")
    ap.add_argument("--side", default="right", choices=["right", "left"])
    ap.add_argument("--slam", default="lite", choices=["lite", "truth"])
    args = ap.parse_args(argv)

    cfg = WallFollowConfig(side=args.side)
    world = sim2d.office_world()
    start_pose = sim2d.Pose(4.0, -4 + cfg.target_m, 0.0)
    pose = start_pose
    grid = Grid()
    rng = random.Random(1)
    lock = threading.Lock()
    armed = True
    reset_pending = False

    def on_stop() -> None:
        nonlocal armed
        with lock:
            armed = False

    def on_reset() -> None:
        nonlocal reset_pending, armed
        with lock:
            reset_pending = True
            armed = True

    server = MapViewServer(args.host, args.port, title="Wall following + SLAM (laptop simulation)",
                           on_stop=on_stop, on_reset=on_reset)
    server.start()
    print(f"Demo simulation: open http://{args.host}:{server.port}/  (Ctrl-C to stop)")
    dt, trail, k = 0.1, [], 0
    slam, last_cmd = LiteSlam(), (0.0, 0.0)
    try:
        while True:
            with lock:
                do_reset = reset_pending
                reset_pending = False
                is_armed = armed
            if do_reset:
                pose = start_pose
                grid = Grid()
                slam.reset()
                trail, last_cmd, k = [], (0.0, 0.0), 0
                server.clear_map()
            a0, inc, rr = sim2d.scan(world, pose, cfg.forward_offset_deg, cfg.angle_sign, n_rays=360,
                                     max_range=8.0, noise_m=0.01, rng=rng)
            cmd = step(a0, inc, rr, cfg) if is_armed else stop("disarmed")
            if args.slam == "lite":
                if k % 2 == 0:  # SLAM at 5 Hz, like on the rover
                    spts = scan_to_points(a0, inc, rr, slam.cfg)
                    v, w = last_cmd
                    ex, ey, eyaw = slam.update(spts, (v * 2 * dt, 0.0, w * 2 * dt))
                    c, sn = math.cos(eyaw), math.sin(eyaw)
                    est_pts = [[round(ex + c * px - sn * py, 3), round(ey + sn * px + c * py, 3)] for px, py in spts[::2]]
                    if not trail or math.hypot(ex - trail[-1][0], ey - trail[-1][1]) > 0.05:
                        trail.append([round(ex, 3), round(ey, 3)])
                    if k % 10 == 0:
                        crop = slam.cropped()
                        if crop:
                            server.update_map(crop[0], crop[1], slam.cfg.resolution, crop[2], crop[3], crop[4])
                    server.update_state(pose=[round(ex, 3), round(ey, 3), round(eyaw, 3)], trail=trail, points=est_pts,
                                        status=f"simulation ×{args.speed:g} · lightweight SLAM, scan match {slam.last_score:.2f}",
                                        follower={"armed": is_armed, "mode": cmd.mode, "v": cmd.linear, "w": cmd.angular})
                last_cmd = (cmd.linear, cmd.angular)
                pose = sim2d.drive(pose, cmd.linear, cmd.angular, dt)
                k += 1
                time.sleep(dt / args.speed)
                continue
            pts = []
            for i in range(0, len(rr), 2):
                rover = math.radians(cfg.angle_sign * (math.degrees(a0 + i * inc) - cfg.forward_offset_deg))
                a = pose.yaw + rover
                r = rr[i]
                if math.isfinite(r):
                    grid.add_ray(pose.x, pose.y, a, r, True)
                    pts.append([round(pose.x + r * math.cos(a), 3), round(pose.y + r * math.sin(a), 3)])
                else:
                    grid.add_ray(pose.x, pose.y, a, 8.0, False)
            pose = sim2d.drive(pose, cmd.linear, cmd.angular, dt)
            if not trail or math.hypot(pose.x - trail[-1][0], pose.y - trail[-1][1]) > 0.05:
                trail.append([round(pose.x, 3), round(pose.y, 3)])
            if k % 10 == 0:
                server.update_map(grid.w, grid.h, RES, X0, Y0, grid.data())
            server.update_state(pose=[round(pose.x, 3), round(pose.y, 3), round(pose.yaw, 3)], trail=trail,
                                points=pts, status=f"simulation ×{args.speed:g}",
                                follower={"armed": is_armed, "mode": cmd.mode, "v": cmd.linear, "w": cmd.angular})
            k += 1
            time.sleep(dt / args.speed)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()

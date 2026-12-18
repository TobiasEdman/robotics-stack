"""Interactive laptop simulator for the pan-tilt turret person tracker.

    cd src/ugv_turret && python3 -m ugv_turret.sim   # open http://127.0.0.1:8093/

No ROS, no OpenCV, and no physical rover needed. Projects a virtual walking
person into a 70° x 52° pan-tilt camera view and runs the exact TurretTracker
control loop, angle limits, LED lock indicator, and Stop/Center controls.
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from typing import Optional

from .server import TurretWebServer
from .tracker import Detection, TurretConfig, TurretTracker

HFOV_DEG = 70.0
VFOV_DEG = 52.0


def project_person(
    person_pan_deg: float,
    person_tilt_deg: float,
    turret_pan_deg: float,
    turret_tilt_deg: float,
    *,
    present: bool = True,
) -> Optional[Detection]:
    """Project a virtual person's world pan/tilt into normalized camera coordinates."""
    if not present:
        return None
    d_pan = person_pan_deg - turret_pan_deg
    d_tilt = person_tilt_deg - turret_tilt_deg
    cx = 0.5 + d_pan / HFOV_DEG
    cy = 0.5 - d_tilt / VFOV_DEG
    if cx < 0.02 or cx > 0.98 or cy < 0.02 or cy > 0.98:
        return None
    return Detection(cx=cx, cy=cy, w=0.20, h=0.48, score=0.92, label="person")


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Pan-tilt turret person tracker laptop simulator")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8093)
    ap.add_argument("--speed", type=float, default=1.0, help="simulation speed-up")
    args = ap.parse_args(argv)

    cfg = TurretConfig()
    tracker = TurretTracker(cfg)
    tracker.arm()

    lock = threading.Lock()
    person = {"pan_deg": 25.0, "tilt_deg": 8.0, "present": True, "auto": True}

    def on_stop() -> None:
        with lock:
            tracker.stop()

    def on_center() -> None:
        with lock:
            tracker.center()
            tracker.arm()

    def on_target(update: dict) -> None:
        with lock:
            person.update(update)

    server = TurretWebServer(
        args.host,
        args.port,
        title="Pan-tilt turret tracker (laptop simulation)",
        sim_mode=True,
        on_stop=on_stop,
        on_center=on_center,
        on_target=on_target,
    )
    server.start()
    print(f"Turret simulator: open http://{args.host}:{server.port}/  (Ctrl-C to stop)")

    dt = 0.05
    sim_t = 0.0
    try:
        while True:
            with lock:
                if person["auto"] and person["present"]:
                    # Walk smoothly back and forth, occasionally pausing off-centre.
                    person["pan_deg"] = 75.0 * math.sin(sim_t * 0.45)
                    person["tilt_deg"] = 12.0 + 14.0 * math.sin(sim_t * 0.31)
                det = project_person(
                    person["pan_deg"],
                    person["tilt_deg"],
                    tracker.pan_deg,
                    tracker.tilt_deg,
                    present=person["present"],
                )
                dets = [det] if det is not None else []
                cmd = tracker.step(dets, dt, sim_t)
                snap_person = dict(person)
                is_armed = tracker.armed
            server.update_state(
                armed=is_armed,
                pan_limits=[cfg.pan_min_deg, cfg.pan_max_deg],
                tilt_limits=[cfg.tilt_min_deg, cfg.tilt_max_deg],
                deadband=cfg.deadband,
                detections=[d.to_dict() for d in dets],
                target=tracker.last_target.to_dict() if tracker.last_target else None,
                status=f"simulation ×{args.speed:g}",
                sim_person=snap_person,
                **cmd.to_dict(),
            )
            sim_t += dt
            time.sleep(dt / max(0.1, args.speed))
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()

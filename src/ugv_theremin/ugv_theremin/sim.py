"""Play the theremin on a laptop, with no rover and no ROS.

    python3 -m ugv_theremin.sim            # then open http://127.0.0.1:8090

Drag the two hands on the page. The server builds a synthetic LiDAR scan from
them, runs it through the same mapping as on the rover, and streams the result
back to the page, which plays it.
"""
from __future__ import annotations

import argparse
import threading
import time

from .mapping import SCALES, ThereminConfig, play
from .server import ThereminServer
from .simscan import HAND_RADIUS_M, synth_scan


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="LiDAR theremin simulator (no rover needed)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8090)
    p.add_argument("--rate", type=float, default=10.0, help="scans per second (the real LiDAR gives about 10)")
    p.add_argument("--scale", default="minor_pentatonic", choices=sorted(SCALES) + ["none"])
    args = p.parse_args(argv)

    cfg = ThereminConfig(scale=args.scale)
    lock = threading.Lock()
    # Start with the pitch hand on the right inside the zone, the volume hand out of it.
    hands = [(0.0, -0.35), (0.0, 0.9)]

    def on_hands(new):
        nonlocal hands
        with lock:
            hands = new

    server = ThereminServer(cfg, args.host, args.port, on_hands=on_hands, extra_config={"hand_radius_m": HAND_RADIUS_M})
    server.start()
    print(f"Theremin simulator: open http://{args.host}:{server.port}/  (Ctrl-C to stop)")
    try:
        while True:
            with lock:
                current = list(hands)
            server.publish(play(synth_scan(current, cfg), cfg))
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()

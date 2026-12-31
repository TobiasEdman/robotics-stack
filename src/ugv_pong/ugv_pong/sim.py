"""Play LiDAR Pong on a laptop, with no rover and no ROS.

    cd src/ugv_pong && PYTHONPATH=../ugv_theremin python3 -m ugv_pong.sim
    # then open http://127.0.0.1:8091

Drag the two players beside the rover in the small radar view. Leave a player
outside the playing zone and the computer plays that side.
"""
from __future__ import annotations

import argparse
import threading
import time
from pathlib import Path

from ugv_theremin.server import ThereminServer
from ugv_theremin.simscan import synth_scan

from .detect import PongConfig, detect

PAGE = Path(__file__).with_name("web") / "index.html"
PLAYER_RADIUS_M = 0.15  # a person's legs or body, as the LiDAR sees them


def main(argv=None) -> None:
    p = argparse.ArgumentParser(description="LiDAR Pong simulator (no rover needed)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8091)
    p.add_argument("--rate", type=float, default=10.0, help="scans per second (the real LiDAR gives about 10)")
    args = p.parse_args(argv)

    cfg = PongConfig()
    lock = threading.Lock()
    players = [(0.0, 1.0), (0.0, -1.0)]  # left player, right player

    def on_hands(new):
        nonlocal players
        with lock:
            players = new

    server = ThereminServer(cfg, args.host, args.port, on_hands=on_hands, page=PAGE,
                            extra_config={"player_radius_m": PLAYER_RADIUS_M})
    server.start()
    print(f"LiDAR Pong simulator: open http://{args.host}:{server.port}/  (Ctrl-C to stop)")
    try:
        while True:
            with lock:
                current = list(players)
            server.publish(detect(synth_scan(current, cfg, hand_radius_m=PLAYER_RADIUS_M, room_half_size_m=3.5), cfg))
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


if __name__ == "__main__":
    main()

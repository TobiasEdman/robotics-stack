"""Live map page for the SLAM demo. Python standard library only.

GET /          the page
GET /state     JSON: robot pose, trail, scan points (map frame), wall-follower state
GET /map.png   the occupancy grid as a PNG (walls bright, free space dim, unknown dark)
GET /map.json  map geometry: width, height, resolution, origin, version
POST /stop     optional: disarm the wall follower and send zero velocity (stop-only)
POST /reset    optional: clear the map and trail and restart from the origin

Used by the ROS 2 node (real SLAM map) and by the laptop simulator.
"""
from __future__ import annotations

import json
import struct
import threading
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Optional, Sequence

PAGE = Path(__file__).with_name("web") / "map.html"

UNKNOWN, FREE, OCCUPIED = 22, 52, 235  # grey levels on the dark page
STOP_FAILED_HINT = "STOP FAILED: use `ros2 param set /wall_follower armed false` or the power switch"


def disarm_wall_follower(
    publish_zero: Callable[[], None],
    wait_ready: Callable[[float], bool],
    call_disarm: Callable[[], Any],
    *,
    service_timeout: float = 1.0,
    call_timeout: float = 2.0,
) -> tuple[bool, str]:
    """Send 3 zero-velocity commands and verify that /wall_follower disarmed."""
    for _ in range(3):
        publish_zero()
    if not wait_ready(service_timeout):
        return False, f"{STOP_FAILED_HINT} (/wall_follower/set_parameters not ready)"
    fut = call_disarm()
    done = threading.Event()
    fut.add_done_callback(lambda _f: done.set())
    if getattr(fut, "done", lambda: False)():
        done.set()
    if not done.wait(call_timeout):
        return False, f"{STOP_FAILED_HINT} (disarm call timed out)"
    if fut.cancelled():
        return False, f"{STOP_FAILED_HINT} (disarm call cancelled)"
    exc = fut.exception()
    if exc is not None:
        return False, f"{STOP_FAILED_HINT} ({exc})"
    resp = fut.result()
    results = getattr(resp, "results", None) or []
    if not results or not getattr(results[0], "successful", False):
        reason = getattr(results[0], "reason", "rejected") if results else "empty response"
        return False, f"{STOP_FAILED_HINT} ({reason})"
    publish_zero()
    return True, ""


def occupancy_to_png(width: int, height: int, data: Sequence[int]) -> bytes:
    """nav_msgs/OccupancyGrid data (row 0 at the bottom, -1 unknown, 0..100) to a greyscale PNG."""
    if len(data) != width * height:
        raise ValueError("data size does not match width * height")
    rows = []
    for r in range(height - 1, -1, -1):  # flip: image row 0 is the top
        row = data[r * width:(r + 1) * width]
        rows.append(b"\x00" + bytes(UNKNOWN if v < 0 else (OCCUPIED if v >= 65 else (FREE if v <= 25 else 120))
                                    for v in row))
    raw = b"".join(rows)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0)  # 8-bit greyscale
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")


class MapViewServer:
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 8092,
        title: str = "SLAM demo",
        on_stop: Optional[Callable[[], Any]] = None,
        on_reset: Optional[Callable[[], Any]] = None,
        reset_label: str = "Reset",
        reset_title: str = "Clear map, trail, and timer",
    ) -> None:
        self._lock = threading.Lock()
        self._png: Optional[bytes] = None
        self._map_meta = {"version": 0}
        self._reset_count = 0
        self._state = {"title": title}
        self.on_stop = on_stop
        self.on_reset = on_reset
        self.reset_label = reset_label
        self.reset_title = reset_title
        self._httpd = ThreadingHTTPServer((host, port), self._handler())
        self._httpd.daemon_threads = True

    @property
    def port(self) -> int:
        return self._httpd.server_address[1]

    def start(self) -> None:
        threading.Thread(target=self._httpd.serve_forever, name="mapview-http", daemon=True).start()

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()

    def update_map(self, width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                   data: Sequence[int]) -> None:
        png = occupancy_to_png(width, height, data)
        known = sum(1 for v in data if v >= 0)
        with self._lock:
            self._png = png
            self._map_meta = {"version": self._map_meta["version"] + 1, "width": width, "height": height,
                              "resolution": resolution, "origin": [origin_x, origin_y],
                              "known_m2": round(known * resolution * resolution, 1)}

    def clear_map(self) -> None:
        """Clear the served map, trail, and pose and bump reset_count for open browsers."""
        with self._lock:
            self._png = None
            self._map_meta = {"version": 0}
            self._reset_count += 1
            self._state["trail"] = []
            self._state["points"] = []
            self._state["pose"] = None

    def update_state(self, **fields) -> None:
        with self._lock:
            self._state.update(fields)

    def _handler(self):
        srv = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype):
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                with srv._lock:
                    png, meta, state = srv._png, dict(srv._map_meta), dict(srv._state)
                    reset_count = srv._reset_count
                if path in ("/", "/index.html"):
                    self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif path == "/state":
                    state["map_version"] = meta["version"]
                    state["reset_count"] = reset_count
                    state["can_stop"] = srv.on_stop is not None
                    state["can_reset"] = srv.on_reset is not None
                    state["reset_label"] = srv.reset_label
                    state["reset_title"] = srv.reset_title
                    self._send(200, json.dumps(state).encode(), "application/json")
                elif path == "/map.json":
                    self._send(200, json.dumps(meta).encode(), "application/json")
                elif path == "/map.png":
                    if png is None:
                        self._send(404, b"no map yet\n", "text/plain")
                    else:
                        self._send(200, png, "image/png")
                else:
                    self._send(404, b"not found\n", "text/plain")

            def _run_action(self, fn):
                try:
                    result = fn()
                except Exception as exc:
                    self._send(500, json.dumps({"ok": False, "error": str(exc)}).encode(), "application/json")
                    return
                if isinstance(result, tuple) and len(result) >= 2 and isinstance(result[0], bool):
                    ok, msg = result[0], str(result[1])
                    code = int(result[2]) if len(result) > 2 else (200 if ok else 503)
                    payload = {"ok": ok} if ok else {"ok": False, "error": msg}
                    if ok and msg:
                        payload["message"] = msg
                    self._send(code, json.dumps(payload).encode(), "application/json")
                elif result is False:
                    self._send(503, json.dumps({"ok": False, "error": "action failed"}).encode(), "application/json")
                else:
                    self._send(200, b'{"ok":true}', "application/json")

            def do_POST(self):
                path = self.path.split("?", 1)[0]
                if path == "/stop" and srv.on_stop is not None:
                    self._run_action(srv.on_stop)
                elif path == "/reset" and srv.on_reset is not None:
                    self._run_action(srv.on_reset)
                else:
                    self._send(404, b"not found\n", "text/plain")

        return H

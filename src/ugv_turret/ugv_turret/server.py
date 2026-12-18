"""Live web UI server for the pan-tilt turret tracker (Python stdlib only).

GET  /           the live turret tracker page
GET  /state      JSON: pan/tilt angles, limits, lock state, LED PWM, detections
GET  /frame.jpg  latest annotated camera JPEG frame (rover mode)
POST /stop       disarm, centre turret (0, 0), and turn head LED off (stop-only)
POST /center     centre turret (0, 0)
POST /target     simulator only: set virtual person position or resume auto-walk
"""
from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable, Optional

PAGE = Path(__file__).with_name("web") / "index.html"
STOP_FAILED_HINT = "STOP FAILED: use `ros2 param set /turret_tracker armed false` or the power switch"


def parse_sim_target(raw: bytes) -> dict[str, Any]:
    """Validate POST /target body for simulator mode."""
    try:
        data = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ValueError("JSON body must be an object")
    out: dict[str, Any] = {}
    if "auto" in data:
        if not isinstance(data["auto"], bool):
            raise ValueError("auto must be boolean")
        out["auto"] = data["auto"]
    if "present" in data:
        if not isinstance(data["present"], bool):
            raise ValueError("present must be boolean")
        out["present"] = data["present"]
    for key, lo, hi in (("pan_deg", -180.0, 180.0), ("tilt_deg", -60.0, 90.0)):
        if key in data:
            v = data[key]
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                raise ValueError(f"{key} must be a finite number")
            out[key] = max(lo, min(hi, float(v)))
    if not out:
        raise ValueError("expected at least one of: auto, present, pan_deg, tilt_deg")
    return out


class TurretWebServer:
    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 8093,
        title: str = "Pan-tilt turret tracker",
        sim_mode: bool = False,
        on_stop: Optional[Callable[[], Any]] = None,
        on_center: Optional[Callable[[], Any]] = None,
        on_target: Optional[Callable[[dict[str, Any]], Any]] = None,
        on_cmd: Optional[Callable[[str], Any]] = None,
    ) -> None:
        self._lock = threading.Lock()
        self._frame: Optional[bytes] = None
        self._frame_version = 0
        self._state: dict[str, Any] = {"title": title, "sim_mode": sim_mode}
        self.on_stop = on_stop
        self.on_center = on_center
        self.on_target = on_target
        self.on_cmd = on_cmd
        self._httpd = ThreadingHTTPServer((host, port), self._handler())
        self._httpd.daemon_threads = True

    @property
    def port(self) -> int:
        return self._httpd.server_address[1]

    def start(self) -> None:
        threading.Thread(target=self._httpd.serve_forever, name="turret-http", daemon=True).start()

    def stop(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()

    def update_state(self, **fields: Any) -> None:
        with self._lock:
            self._state.update(fields)

    def update_frame(self, jpeg_bytes: bytes) -> None:
        with self._lock:
            self._frame = jpeg_bytes
            self._frame_version += 1

    def _handler(self):
        srv = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def _run_action(self, fn: Callable[[], Any]) -> None:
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

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]
                with srv._lock:
                    state = dict(srv._state)
                    frame = srv._frame
                    frame_version = srv._frame_version
                if path in ("/", "/index.html"):
                    self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif path == "/state":
                    state["frame_version"] = frame_version
                    state["has_frame"] = frame is not None
                    state["can_stop"] = srv.on_stop is not None
                    state["can_center"] = srv.on_center is not None
                    state["can_target"] = srv.on_target is not None
                    state["can_cmd"] = srv.on_cmd is not None
                    self._send(200, json.dumps(state).encode(), "application/json")
                elif path == "/frame.jpg":
                    if frame is None:
                        self._send(404, b"no camera frame yet\n", "text/plain")
                    else:
                        self._send(200, frame, "image/jpeg")
                else:
                    self._send(404, b"not found\n", "text/plain")

            def do_POST(self) -> None:
                path = self.path.split("?", 1)[0]
                if path == "/stop" and srv.on_stop is not None:
                    self._run_action(srv.on_stop)
                elif path == "/center" and srv.on_center is not None:
                    self._run_action(srv.on_center)
                elif path == "/target" and srv.on_target is not None:
                    try:
                        length = int(self.headers.get("Content-Length", "0"))
                        raw = self.rfile.read(min(max(length, 0), 8192))
                        parsed = parse_sim_target(raw)
                    except ValueError as exc:
                        self._send(400, json.dumps({"ok": False, "error": str(exc)}).encode(), "application/json")
                        return
                    self._run_action(lambda: srv.on_target(parsed))
                elif path == "/cmd" and srv.on_cmd is not None:
                    try:
                        length = int(self.headers.get("Content-Length", "0"))
                        raw = self.rfile.read(min(max(length, 0), 8192))
                        body = json.loads(raw.decode("utf-8"))
                        cmd_name = body.get("cmd") if isinstance(body, dict) else None
                        if not isinstance(cmd_name, str) or not cmd_name.strip():
                            raise ValueError("expected JSON {\"cmd\": \"...\"}")
                    except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
                        self._send(400, json.dumps({"ok": False, "error": str(exc)}).encode(), "application/json")
                        return
                    self._run_action(lambda: srv.on_cmd(cmd_name.strip().lower()))
                else:
                    self._send(404, b"not found\n", "text/plain")

        return H

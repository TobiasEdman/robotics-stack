"""Small web server for the theremin page. Python standard library only.

GET /         the page (radar view and sound, played by the browser)
GET /config   the mapping settings, so the page can draw the zones
GET /events   Server-Sent Events: one JSON voice message per scan
POST /hands   simulator only: move the virtual hands

Sound is made in the browser (Web Audio), so whoever opens the page hears it,
whether or not the rover has a speaker.
"""
from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Callable, List, Optional, Tuple

from .mapping import ThereminConfig

PAGE = Path(__file__).with_name("web") / "index.html"
MAX_HANDS = 4
MAX_BODY = 4096
HAND_LIMIT_M = 3.0

HandsCallback = Callable[[List[Tuple[float, float]]], None]


class ThereminServer:
    def __init__(
        self,
        cfg: ThereminConfig,
        host: str = "127.0.0.1",
        port: int = 8090,
        on_hands: Optional[HandsCallback] = None,
        extra_config: Optional[dict] = None,
        page: Path = PAGE,
    ) -> None:
        self.cfg = cfg  # any dataclass; sent to the page as /config
        self.on_hands = on_hands  # set only in the simulator
        self.extra_config = extra_config or {}
        self.page = page  # other LiDAR demos (for example ugv_pong) serve their own page
        self._cond = threading.Condition()
        self._seq = 0
        self._message = ""
        self._stopping = False
        self._httpd = ThreadingHTTPServer((host, port), self._handler_class())
        self._httpd.daemon_threads = True
        self._thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        return self._httpd.server_address[1]

    def publish(self, voice) -> None:
        """Send one message to every open page: a Voice, or anything with to_dict(), or a dict."""
        msg = voice.to_dict() if hasattr(voice, "to_dict") else dict(voice)
        msg["t"] = round(time.time(), 3)
        data = json.dumps(msg, separators=(",", ":"))
        with self._cond:
            self._seq += 1
            self._message = data
            self._cond.notify_all()

    def start(self) -> None:
        self._thread = threading.Thread(target=self._httpd.serve_forever, name="theremin-http", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        self._httpd.shutdown()
        self._httpd.server_close()

    def config_dict(self) -> dict:
        d = asdict(self.cfg)
        d["sim"] = self.on_hands is not None
        d.update(self.extra_config)
        return d

    def _wait_message(self, last_seq: int, timeout: float) -> Tuple[int, Optional[str]]:
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or self._stopping, timeout=timeout)
            if self._stopping or self._seq == last_seq:
                return last_seq, None
            return self._seq, self._message

    def _handler_class(self):
        server = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt, *args):  # quiet: one line per request is too noisy
                pass

            def _send(self, code: int, body: bytes, ctype: str) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    self._send(200, server.page.read_bytes(), "text/html; charset=utf-8")
                elif path == "/config":
                    self._send(200, json.dumps(server.config_dict()).encode(), "application/json")
                elif path == "/events":
                    self._events()
                else:
                    self._send(404, b"not found\n", "text/plain")

            def _events(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                self.close_connection = True
                seq = 0  # 0 = nothing published yet; wait for the first real message
                try:
                    while not server._stopping:
                        seq, msg = server._wait_message(seq, timeout=1.0)
                        if msg is None:
                            self.wfile.write(b": keepalive\n\n")
                        else:
                            self.wfile.write(b"data: " + msg.encode() + b"\n\n")
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def do_POST(self):
                if self.path != "/hands" or server.on_hands is None:
                    self._send(404, b"not found\n", "text/plain")
                    return
                try:
                    n = int(self.headers.get("Content-Length", "0"))
                    if n <= 0 or n > MAX_BODY:
                        raise ValueError("bad length")
                    hands = parse_hands(json.loads(self.rfile.read(n)))
                except (ValueError, TypeError, KeyError, IndexError):
                    self._send(400, b"bad request\n", "text/plain")
                    return
                server.on_hands(hands)
                self._send(204, b"", "text/plain")

        return Handler


def parse_hands(payload: dict) -> List[Tuple[float, float]]:
    """Validate ``{"hands": [[x, y], ...]}`` from the page."""
    raw = payload["hands"]
    if not isinstance(raw, list) or len(raw) > MAX_HANDS:
        raise ValueError("hands must be a short list")
    hands = []
    for item in raw:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError("each hand must be [x, y]")
        x, y = float(item[0]), float(item[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("hand position must be finite")
        hands.append((max(-HAND_LIMIT_M, min(HAND_LIMIT_M, x)), max(-HAND_LIMIT_M, min(HAND_LIMIT_M, y))))
    return hands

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
REQUEST_TIMEOUT_S = 10.0
MAX_CONNECTIONS = 16

HandsCallback = Callable[[List[Tuple[float, float]]], None]


class _BoundedHTTPServer(ThreadingHTTPServer):
    """ThreadingHTTPServer that caps concurrent open client connections."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, server_address, handler_class, max_connections: int = MAX_CONNECTIONS) -> None:
        self._conn_slots = threading.Semaphore(max_connections)
        super().__init__(server_address, handler_class)

    def process_request(self, request, client_address) -> None:
        if not self._conn_slots.acquire(blocking=False):
            body = b"too many clients\n"
            resp = (
                b"HTTP/1.1 503 Service Unavailable\r\n"
                b"Content-Type: text/plain\r\n"
                + f"Content-Length: {len(body)}\r\n".encode("ascii")
                + b"Connection: close\r\n\r\n"
                + body
            )
            try:
                request.settimeout(1.0)
                request.sendall(resp)
            except OSError:
                pass
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self._conn_slots.release()
            raise

    def process_request_thread(self, request, client_address) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._conn_slots.release()


class ThereminServer:
    def __init__(
        self,
        cfg: ThereminConfig,
        host: str = "127.0.0.1",
        port: int = 8090,
        on_hands: Optional[HandsCallback] = None,
        extra_config: Optional[dict] = None,
        page: Path = PAGE,
        max_connections: int = MAX_CONNECTIONS,
        request_timeout: float = REQUEST_TIMEOUT_S,
    ) -> None:
        if max_connections < 1:
            raise ValueError("max_connections must be at least 1")
        if request_timeout <= 0:
            raise ValueError("request_timeout must be positive")
        self.cfg = cfg  # any dataclass; sent to the page as /config
        self.on_hands = on_hands  # set only in the simulator
        self.extra_config = extra_config or {}
        self.page = page  # other LiDAR demos (for example ugv_pong) serve their own page
        self.host = host
        self.request_timeout = request_timeout
        self._allowed_hosts = None
        bound = host.strip().strip("[]").lower()
        if bound not in ("", "0.0.0.0", "::"):
            self._allowed_hosts = {"127.0.0.1", "localhost", "::1", bound}
        self._cond = threading.Condition()
        self._seq = 0
        self._message = ""
        self._stopping = False
        self._stopped = False
        self._httpd = _BoundedHTTPServer((host, port), self._handler_class(), max_connections=max_connections)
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
        if self._stopped:
            return
        self._stopped = True
        with self._cond:
            self._stopping = True
            self._cond.notify_all()
        if self._thread is not None:
            self._httpd.shutdown()
            self._thread.join(timeout=2.0)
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
            timeout = server.request_timeout

            def log_message(self, fmt, *args):  # quiet: one line per request is too noisy
                pass

            def _send(self, code: int, body: bytes, ctype: str, close: bool = False) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                if close:
                    self.close_connection = True
                    self.send_header("Connection", "close")
                self.end_headers()
                self.wfile.write(body)

            def _host_allowed(self) -> bool:
                if server._allowed_hosts is None:
                    return True
                raw = (self.headers.get("Host") or "").strip().lower()
                if not raw:
                    return False
                if raw.startswith("["):
                    end = raw.find("]")
                    if end == -1:
                        return False
                    hostname = raw[1:end]
                else:
                    hostname = raw.split(":", 1)[0]
                return hostname in server._allowed_hosts

            def do_GET(self):
                if not self._host_allowed():
                    self._send(403, b"forbidden\n", "text/plain", close=True)
                    return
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
                if not self._host_allowed():
                    self._send(403, b"forbidden\n", "text/plain", close=True)
                    return
                if self.path != "/hands" or server.on_hands is None:
                    self._send(404, b"not found\n", "text/plain", close=True)
                    return
                ctype = (self.headers.get("Content-Type") or "").split(";", 1)[0].strip().lower()
                if ctype != "application/json":
                    self._send(415, b"Content-Type must be application/json\n", "text/plain", close=True)
                    return
                try:
                    n = int(self.headers.get("Content-Length", "0"))
                    if n <= 0 or n > MAX_BODY:
                        raise ValueError("bad length")
                    hands = parse_hands(json.loads(self.rfile.read(n)))
                except (ValueError, TypeError, KeyError, IndexError, OverflowError, RecursionError):
                    self._send(400, b"bad request\n", "text/plain", close=True)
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

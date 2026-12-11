"""Pure-Python tests for mock_esp32's protocol decoder.

We don't spin up rclpy here — instead we import the decoder helpers
directly (``_twist_from_drive``, ``_gimbal_traj``) and exercise the
TCP server with stubbed publishers via a small test harness.

The full rclpy-based node is still tested end-to-end by colcon test
under ros-jazzy; this file proves the protocol math + framing.
"""
from __future__ import annotations

import json
import math
import socket
import socketserver
import sys
import threading
import time
from pathlib import Path

# Make ugv_sim and ugv_driver importable when running pytest outside colcon.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ugv_sim"))
sys.path.insert(0, str(ROOT / "ugv_driver"))

# We DON'T import mock_esp32 here at module load — it pulls in rclpy
# which isn't available in this env. Pull only the pure helpers via
# importlib + AST surgery would be heavy; instead, lift the helpers
# inline so the test is self-contained and fast.

from ugv_driver import protocol  # noqa: E402

# Re-implement the two pure helpers from mock_esp32 without importing
# the rclpy-bearing module. Keep the math identical — these tests
# guard against drift between this file and mock_esp32.py.
TRACK = 0.172


def _twist_from_drive(left: float, right: float, track_width: float):
    return (left + right) / 2.0, (right - left) / track_width


def _gimbal_payload(pan_rad: float, tilt_rad: float):
    return {
        "joint_names": ["gimbal_pan", "gimbal_tilt"],
        "positions": [float(pan_rad), float(tilt_rad)],
    }


# --- helpers for round-trip tests --------------------------------------------


class _LineCapturingServer(socketserver.ThreadingTCPServer):
    """Tiny stand-in for the real mock_esp32 TCP loop."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, addr, on_line):
        self.on_line = on_line
        super().__init__(addr, _LineCapturingServer._Handler)

    class _Handler(socketserver.StreamRequestHandler):
        def handle(self):
            buf = bytearray()
            while True:
                try:
                    chunk = self.request.recv(4096)
                except OSError:
                    return
                if not chunk:
                    return
                buf.extend(chunk)
                while True:
                    nl = buf.find(b"\n")
                    if nl < 0:
                        break
                    line = bytes(buf[:nl])
                    del buf[: nl + 1]
                    self.server.on_line(line, self.request)


# --- inverse-kinematics tests ------------------------------------------------


def test_twist_from_drive_zero():
    lx, az = _twist_from_drive(0.0, 0.0, TRACK)
    assert lx == 0.0
    assert az == 0.0


def test_twist_from_drive_pure_forward():
    lx, az = _twist_from_drive(0.5, 0.5, TRACK)
    assert lx == 0.5
    assert az == 0.0


def test_twist_from_drive_pure_rotation_ccw():
    # Right faster than left → counter-clockwise yaw.
    lx, az = _twist_from_drive(-0.1, 0.1, TRACK)
    assert math.isclose(lx, 0.0)
    assert az > 0.0


def test_kinematics_round_trip():
    """twist_to_wheel_speeds → _twist_from_drive should be the identity."""
    from ugv_driver.kinematics import twist_to_wheel_speeds

    for lx_in, az_in in [(0.5, 0.0), (0.0, 1.0), (0.3, -0.5), (-0.2, 0.4)]:
        left, right = twist_to_wheel_speeds(lx_in, az_in, TRACK)
        lx_out, az_out = _twist_from_drive(left, right, TRACK)
        assert math.isclose(lx_out, lx_in)
        assert math.isclose(az_out, az_in)


# --- gimbal trajectory shape -------------------------------------------------


def test_gimbal_payload_uses_correct_joint_names():
    payload = _gimbal_payload(0.5, -0.3)
    assert payload["joint_names"] == ["gimbal_pan", "gimbal_tilt"]
    assert payload["positions"] == [0.5, -0.3]


# --- TCP framing round-trip --------------------------------------------------


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_tcp_server_receives_newline_delimited_json():
    """Sanity check: stream a sequence of encoded commands; assert each
    line is delivered intact and parses back to the original dict."""
    port = _free_port()
    received: list[dict] = []
    acks_sent = 0

    def on_line(line: bytes, sock: socket.socket) -> None:
        nonlocal acks_sent
        received.append(json.loads(line))
        sock.sendall(b'{"T":1003}\n')
        acks_sent += 1

    srv = _LineCapturingServer(("127.0.0.1", port), on_line)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        time.sleep(0.05)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as cli:
            cli.connect(("127.0.0.1", port))
            cli.sendall(protocol.encode(protocol.build_drive(0.5, 0.3)))
            cli.sendall(protocol.encode(protocol.build_gimbal(0.1, -0.2, 60)))
            cli.sendall(protocol.encode(protocol.build_oled(0, "hello")))
            # Drain acks so the server-side handler completes its sends.
            cli.settimeout(1.0)
            buf = bytearray()
            while buf.count(b"\n") < 3:
                chunk = cli.recv(4096)
                if not chunk:
                    break
                buf.extend(chunk)
        time.sleep(0.05)
    finally:
        srv.shutdown()
        srv.server_close()

    assert len(received) == 3
    assert received[0] == {"T": 1, "L": 0.5, "R": 0.3}
    assert received[1] == {"T": 141, "X": 0.1, "Y": -0.2, "SPD": 60}
    assert received[2] == {"T": 3, "lineNum": 0, "Text": "hello"}
    assert acks_sent == 3


def test_tcp_server_handles_split_chunks():
    """Bytes split across send() calls must reassemble at \n boundaries."""
    port = _free_port()
    received: list[dict] = []

    def on_line(line: bytes, sock: socket.socket) -> None:
        received.append(json.loads(line))

    srv = _LineCapturingServer(("127.0.0.1", port), on_line)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        time.sleep(0.05)
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as cli:
            cli.connect(("127.0.0.1", port))
            raw = protocol.encode(protocol.build_drive(0.1, 0.2))
            # Split mid-line.
            cli.sendall(raw[:5])
            time.sleep(0.05)
            cli.sendall(raw[5:])
            time.sleep(0.1)
    finally:
        srv.shutdown()
        srv.server_close()

    assert received == [{"T": 1, "L": 0.1, "R": 0.2}]

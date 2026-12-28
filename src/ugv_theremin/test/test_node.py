"""Node tests for ThereminNode.

Need rclpy, so they run in the ros:jazzy CI job and are skipped where ROS
is not installed. Each test uses its own namespace and remaps /scan.
"""
from __future__ import annotations

import json
import math
import os
import sys
import urllib.error
import urllib.request
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from sensor_msgs.msg import LaserScan  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_theremin.node import ThereminNode  # noqa: E402


def _init(ns: str, *params: str) -> None:
    args = ["--ros-args", "-r", f"__ns:={ns}", "-r", f"/scan:={ns}/scan"]
    for p in params:
        args += ["-p", p]
    rclpy.init(args=args)


def test_integer_parameter_overrides_are_accepted():
    ns = f"/theremin_int_test_{os.getpid()}"
    _init(
        ns,
        "forward_offset_deg:=-90",
        "angle_sign:=-1",
        "near_m:=1",
        "far_m:=2",
        "port:=0",
    )
    node = None
    try:
        node = ThereminNode()
        assert node.cfg.forward_offset_deg == -90.0
        assert node.cfg.angle_sign == -1.0
        assert node.cfg.near_m == 1.0
        assert node.cfg.far_m == 2.0
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def test_on_scan_streams_voice_and_destroy_stops_server():
    ns = f"/theremin_scan_test_{os.getpid()}"
    _init(ns, "port:=0")
    node = None
    try:
        node = ThereminNode()
        port = node.server.port
        resp = urllib.request.urlopen(f"http://127.0.0.1:{port}/events", timeout=5)
        try:
            n = 360
            inc = 2.0 * math.pi / n
            angle_min = -math.pi
            ranges = [float("inf")] * n
            # Default forward_offset_deg=-90: rover right (-90 deg) is LiDAR 180/-180 deg.
            for rover_deg in (-90.0, -91.0, -92.0):
                lidar_deg = rover_deg - 90.0
                idx = round((math.radians(lidar_deg) - angle_min) / inc) % n
                ranges[idx] = 0.30
            msg = LaserScan(angle_min=angle_min, angle_increment=inc, ranges=ranges)
            node.on_scan(msg)
            line = b""
            while not line.startswith(b"data: "):
                line = resp.readline()
            data = json.loads(line[len(b"data: "):])
            assert data["freq_hz"] > 0
            assert data["pitch_hand"]["y"] < 0
        finally:
            resp.close()
        node.destroy_node()
        node = None
        with pytest.raises((OSError, urllib.error.URLError)):
            urllib.request.urlopen(f"http://127.0.0.1:{port}/config", timeout=2)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()

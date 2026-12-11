"""Node test: the driver turns the lamps off when it stops.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. The serial port is a path that does not exist; the
test swaps the driver's link for one that records what it is asked to
do. ugv_lights' test_shutdown.py checks the same through a real socket
and a Ctrl-C to both nodes.

The tests also run on the rover, where the real /ugv_driver may be up, so
the test node lives in its own namespace.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver.node import UgvDriverNode  # noqa: E402

NAMESPACE = f"/ugv_driver_shutdown_test_{os.getpid()}"
FAKE_PORT = "/nonexistent/ugv-driver-test-tty"


class RecordingLink:
    def __init__(self, link):
        self.link, self.calls = link, []

    def send(self, command):
        self.calls.append(("send", command))
        return True

    def stop(self, timeout=2.0):
        self.calls.append(("stop",))
        self.link.stop(timeout)


def test_destroy_node_turns_the_lamps_off_before_closing_the_link():
    rclpy.init(args=["--ros-args", "-r", f"__ns:={NAMESPACE}",
                     "-p", f"serial_port:={FAKE_PORT}",
                     "-p", "connect_timeout_sec:=0.0"])
    try:
        driver = UgvDriverNode()
        assert driver.get_parameter("serial_port").value == FAKE_PORT
        link = driver._link = RecordingLink(driver._link)
        driver.destroy_node()
        assert link.calls == [("send", {"T": 132, "IO4": 0, "IO5": 0}), ("stop",)]
    finally:
        rclpy.try_shutdown()

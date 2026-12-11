"""Node test for ``~/feedback/raw``: the raw T=1001 feedback.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. The serial port is a path that does not exist, opened
once; the test feeds the node's feedback handler directly and receives
what it publishes through a real subscription.

The tests also run on the rover, where the real /ugv_driver may be up, so
the test node lives in its own namespace and never shares a topic or a
name with it.
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver.node import UgvDriverNode  # noqa: E402

# The T=1001 message the rover sent on 2026-11-05.
ROVER = {"T": 1001, "L": 0.19, "R": 0, "ax": 98, "ay": -64, "az": 8440,
         "gx": -26, "gy": 12, "gz": 3, "mx": -118, "my": 1, "mz": 964,
         "odl": 26, "odr": 23, "v": 1086}

NAMESPACE = f"/ugv_driver_test_{os.getpid()}"
FAKE_PORT = "/nonexistent/ugv-driver-test-tty"


@pytest.fixture
def nodes():
    rclpy.init(args=["--ros-args", "-r", f"__ns:={NAMESPACE}",
                     "-p", f"serial_port:={FAKE_PORT}",
                     "-p", "connect_timeout_sec:=0.0"])
    # The driver opens its port while it is built, so check the override
    # first: if it were lost, the driver would open the rover's real port.
    probe = rclpy.create_node("serial_port_override_probe")
    port = probe.declare_parameter("serial_port", "unset").value
    namespace = probe.get_namespace()
    probe.destroy_node()
    if port != FAKE_PORT or namespace != NAMESPACE:
        rclpy.try_shutdown()
        pytest.fail(f"override not applied: serial_port={port!r}, namespace={namespace!r}")
    driver = UgvDriverNode()
    listener = rclpy.create_node("feedback_raw_listener")
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(listener)
    try:
        assert driver.get_parameter("serial_port").value == FAKE_PORT
        assert driver.get_namespace() == NAMESPACE
        yield driver, listener, executor
    finally:
        executor.shutdown()
        listener.destroy_node()
        driver.destroy_node()
        rclpy.try_shutdown()


def receive_raw(nodes, feedback):
    """Feed ``feedback`` until the listener receives a message, at most 10 s.

    The handler is called again on each turn because the first messages
    can go out before the subscription is matched.
    """
    driver, listener, executor = nodes
    got = []
    listener.create_subscription(
        DiagnosticArray, f"{NAMESPACE}/ugv_driver/feedback/raw", got.append, 10)
    deadline = time.monotonic() + 10.0
    while not got and time.monotonic() < deadline:
        driver._on_feedback(feedback)
        executor.spin_once(timeout_sec=0.1)
    return got


def test_rover_feedback_is_published_raw_in_order(nodes):
    got = receive_raw(nodes, ROVER)
    assert got, f"nothing arrived on {NAMESPACE}/ugv_driver/feedback/raw"
    array = got[0]
    assert array.header.frame_id == ""
    assert len(array.status) == 1
    status = array.status[0]
    assert status.level == DiagnosticStatus.OK
    assert status.name == "ugv_driver: esp32 T=1001"
    assert status.hardware_id == "esp32"
    assert "uncalibrated" in status.message
    assert [(kv.key, kv.value) for kv in status.values] == [
        (k, str(v)) for k, v in ROVER.items() if k != "T"]


def test_bad_fields_are_left_out_on_the_topic(nodes):
    got = receive_raw(nodes, {"T": 1001, "odl": 30, "ax": "x", "gz": float("nan")})
    assert got
    assert [(kv.key, kv.value) for kv in got[0].status[0].values] == [("odl", "30")]

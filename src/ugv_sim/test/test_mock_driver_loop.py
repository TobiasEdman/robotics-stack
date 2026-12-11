"""The driver reading the mock ESP32 over TCP, as in sim.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. No Gazebo: the test publishes the wheel joints and the
IMU that Gazebo would, and runs the mock and the real ugv_driver node on
a free port, with the mock's scales as the driver's calibration, as
ugv_bringup's sim launch does. Every topic the nodes use is under the
test's own prefix and the driver broadcasts no transform, so a running
sim is untouched. Bursts are off: the pure-Python tests drive the
driver's odometry through them, and here they would only add timing.
"""
from __future__ import annotations

import math
import os
import socket
import sys
import time
from dataclasses import fields
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")
# The driver's socket:// link (python3-serial, a ugv_driver depend): a
# missing one must fail here, not leave the driver in dry mode.
import serial  # noqa: E402,F401

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import BatteryState, Imu, JointState  # noqa: E402

# Make ugv_sim and ugv_driver importable when running pytest outside colcon.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ugv_sim"))
sys.path.insert(0, str(ROOT / "ugv_driver"))

from ugv_driver.calibration import DRIVER_PARAMETERS  # noqa: E402
from ugv_driver.node import UgvDriverNode  # noqa: E402
from ugv_sim import feedback  # noqa: E402
from ugv_sim.mock_esp32 import MockEsp32  # noqa: E402

PREFIX = f"/mock_driver_test_{os.getpid()}"
WHEELS = feedback.LEFT_WHEELS + feedback.RIGHT_WHEELS
SPEED = 0.1  # m/s
RATE_HZ = 100.0  # the joint states and IMU, about as Gazebo's arrive
ROS_TOPICS = {"/rosout", "/parameter_events"}


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture
def rig():
    port = free_port()
    config = feedback.Config()
    # The driver's calibration parameters have the mock's names, so one
    # override sets both: the mock sends with these scales, the driver
    # reads with them.
    calibration = [f"{f.name}:={getattr(config, f.name)!r}" for f in fields(config)
                   if f.name in DRIVER_PARAMETERS]
    calibration.append("odom_track_width:=0.172")
    args = ["--ros-args", "-r", f"__ns:={PREFIX}",
            "-p", f"listen_port:={port}",
            "-p", f"serial_port:=socket://127.0.0.1:{port}",
            "-p", "connect_timeout_sec:=10.0",
            "-p", f"joint_states_topic:={PREFIX}/joint_states",
            "-p", f"imu_topic:={PREFIX}/imu",
            "-p", f"cmd_vel_topic:={PREFIX}/diff_drive_controller/cmd_vel",
            "-p", f"gimbal_topic:={PREFIX}/gimbal_controller/joint_trajectory",
            "-r", f"/cmd_vel:={PREFIX}/cmd_vel",
            "-p", "bursts:=false",
            "-p", "publish_odom_tf:=false"]
    for override in calibration:
        args += ["-p", override]
    rclpy.init(args=args)
    mock = MockEsp32()
    driver = UgvDriverNode()
    world = rclpy.create_node("mock_driver_test_world")
    executor = SingleThreadedExecutor()
    for node in (mock, driver, world):
        executor.add_node(node)
    try:
        assert mock.port == port
        yield world, executor, (mock, driver)
    finally:
        executor.shutdown()
        world.destroy_node()
        driver.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown()


def test_the_nodes_use_only_the_tests_topics(rig):
    _, executor, nodes = rig
    for node in nodes:
        name, namespace = node.get_name(), node.get_namespace()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            topics = {t for t, _ in node.get_publisher_names_and_types_by_node(name, namespace)}
            topics |= {t for t, _ in node.get_subscriber_names_and_types_by_node(name, namespace)}
            outside = {t for t in topics if not t.startswith(PREFIX + "/")} - ROS_TOPICS
            if outside or len(topics) >= 6:
                break
            executor.spin_once(timeout_sec=0.05)
        assert not outside, f"{name} uses {outside}"
        assert len(topics) >= 6, topics


def test_the_driver_reads_the_mock_as_it_reads_the_rover(rig):
    world, executor, _ = rig
    joints = world.create_publisher(JointState, f"{PREFIX}/joint_states", 10)
    imu = world.create_publisher(Imu, f"{PREFIX}/imu", 10)
    got = {"odom": [], "imu": [], "battery": []}
    for name, kind in (("odom", Odometry), ("imu", Imu), ("battery", BatteryState)):
        world.create_subscription(kind, f"{PREFIX}/ugv_driver/{name}", got[name].append, 10)

    # Still for 3 s, for the driver's 2 s gyro bias window, then forward
    # at SPEED for 3 s, then still again.
    start = time.monotonic()
    travel, due = 0.0, start
    while (now := time.monotonic()) - start < 7.0:
        if now < due:
            executor.spin_once(timeout_sec=due - now)
            continue
        due += 1.0 / RATE_HZ
        elapsed = now - start
        travel = SPEED * min(max(elapsed - 3.0, 0.0), 3.0)
        moving = 3.0 < elapsed < 6.0
        state = JointState()
        state.name = list(WHEELS)
        state.position = [travel / feedback.WHEEL_RADIUS] * len(WHEELS)
        state.velocity = [SPEED / feedback.WHEEL_RADIUS if moving else 0.0] * len(WHEELS)
        joints.publish(state)
        reading = Imu()
        reading.linear_acceleration.z = feedback.G
        imu.publish(reading)

    assert got["odom"], "the driver published no odometry"
    last = got["odom"][-1].pose.pose.position
    # Whole counts: at most one count short on each side.
    assert last.x == pytest.approx(travel, abs=feedback.Config().encoder_m_per_count_left)
    assert abs(last.y) < 0.01
    assert got["imu"], "the driver published no Imu"
    # The startup bias estimate removes the gyro's bias; noise remains.
    rate = got["imu"][-1].angular_velocity
    assert math.hypot(rate.x, rate.y, rate.z) < 0.01
    assert got["imu"][-1].linear_acceleration.z == pytest.approx(feedback.G, rel=0.01)
    assert got["battery"][-1].voltage == pytest.approx(11.1, abs=0.05)

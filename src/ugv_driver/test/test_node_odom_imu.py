"""Node test for ~/imu, ~/odom and odom -> base_link.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. As in test_node_feedback, the serial port does not
exist and the test feeds the node's feedback handler directly. The node
lives in its own namespace and odom frame, so on the rover it never
shares a topic or a transform with the real /ugv_driver.
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Imu  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver.node import UgvDriverNode  # noqa: E402

NAMESPACE = f"/ugv_driver_odom_test_{os.getpid()}"
ODOM_FRAME = f"odom_test_{os.getpid()}"
FAKE_PORT = "/nonexistent/ugv-driver-test-tty"
ACCEL = 9.80665 / 8440
CALIBRATED = {
    "encoder_m_per_count_left": 0.01,
    "encoder_m_per_count_right": 0.0104,
    "odom_track_width": 0.3,
    "accel_m_s2_per_count": ACCEL,
    "gyro_rad_s_per_count": 0.001,
    "gyro_bias_window_sec": 0.0,
    "odom_frame_id": ODOM_FRAME,
}


def feedback(odl, gz):
    return {"T": 1001, "L": 0, "R": 0, "ax": 0, "ay": 0, "az": 8440,
            "gx": -26, "gy": 12, "gz": gz, "mx": 0, "my": 0, "mz": 0,
            "odl": odl, "odr": -500 + (odl - 1000), "v": 1086}


def start(parameters):
    args = ["--ros-args", "-r", f"__ns:={NAMESPACE}",
            "-p", f"serial_port:={FAKE_PORT}", "-p", "connect_timeout_sec:=0.0"]
    for name, value in parameters.items():
        args += ["-p", f"{name}:={value!r}" if isinstance(value, float) else
                 f"{name}:={value}"]
    rclpy.init(args=args)
    probe = rclpy.create_node("serial_port_override_probe")
    port = probe.declare_parameter("serial_port", "unset").value
    probe.destroy_node()
    if port != FAKE_PORT:
        rclpy.try_shutdown()
        pytest.fail(f"override not applied: serial_port={port!r}")
    driver = UgvDriverNode()
    listener = rclpy.create_node("odom_imu_listener")
    executor = SingleThreadedExecutor()
    executor.add_node(driver)
    executor.add_node(listener)
    return driver, listener, executor


def stop(driver, listener, executor):
    executor.shutdown()
    listener.destroy_node()
    driver.destroy_node()
    rclpy.try_shutdown()


@pytest.fixture
def calibrated():
    nodes = start(CALIBRATED)
    yield nodes
    stop(*nodes)


@pytest.fixture
def uncalibrated():
    nodes = start({})
    yield nodes
    stop(*nodes)


@pytest.fixture
def without_tf():
    nodes = start({**CALIBRATED, "publish_odom_tf": "false"})
    yield nodes
    stop(*nodes)


@pytest.fixture
def integer_calibration():
    # As a hand-edited file may hold them: whole numbers for doubles.
    nodes = start({**CALIBRATED, "odom_track_width": 1, "gyro_bias_window_sec": 0,
                   "publish_odom_tf": 1})
    yield nodes
    stop(*nodes)


def drive(nodes, wanted, seconds=10.0):
    """Feed still, then moving, feedback until ``wanted()`` or the timeout.

    Three still messages (gz at its bias of 3) let the node estimate the
    gyro bias; then the encoders advance two counts a message and gz
    reads 100 counts above the bias.
    """
    driver, _, executor = nodes
    deadline = time.monotonic() + seconds
    odl = 1000
    for _ in range(3):
        driver._on_feedback(feedback(odl, 3))
        executor.spin_once(timeout_sec=0.05)
    while not wanted() and time.monotonic() < deadline:
        odl += 2
        driver._on_feedback(feedback(odl, 103))
        executor.spin_once(timeout_sec=0.1)


def test_calibrated_driver_publishes_odometry_imu_and_tf(calibrated):
    _, listener, _ = calibrated
    odoms, imus, tfs = [], [], []
    listener.create_subscription(Odometry, f"{NAMESPACE}/ugv_driver/odom", odoms.append, 10)
    listener.create_subscription(Imu, f"{NAMESPACE}/ugv_driver/imu", imus.append, 10)
    listener.create_subscription(TFMessage, "/tf", tfs.append, 10)

    def moved():
        ours = [t for m in tfs for t in m.transforms if t.header.frame_id == ODOM_FRAME]
        return (any(o.pose.pose.position.x > 0.05 for o in odoms) and ours
                and any(abs(i.angular_velocity.z - 0.1) < 1e-9 for i in imus))

    drive(calibrated, moved)
    assert odoms, "no Odometry arrived"
    odom = odoms[-1]
    assert (odom.header.frame_id, odom.child_frame_id) == (ODOM_FRAME, "base_link")
    assert odom.pose.pose.position.x > 0.05 and odom.twist.twist.linear.x > 0
    assert abs(odom.pose.pose.orientation.z) < 0.1

    assert imus, "no Imu arrived"
    imu = imus[-1]
    assert imu.header.frame_id == "base_imu_link"
    assert imu.orientation_covariance[0] == -1.0
    assert imu.linear_acceleration.z == pytest.approx(9.80665)
    # The bias was estimated from the still messages: gz 103 - 3 counts.
    assert imu.angular_velocity.z == pytest.approx(0.1)
    assert imu.angular_velocity.x == pytest.approx(0.0)

    ours = [t for m in tfs for t in m.transforms if t.header.frame_id == ODOM_FRAME]
    assert ours, "no odom -> base_link transform arrived"
    assert ours[-1].child_frame_id == "base_link"
    assert ours[-1].transform.translation.x > 0


def test_publish_odom_tf_false_keeps_odometry_but_not_the_transform(without_tf):
    _, listener, _ = without_tf
    odoms, tfs = [], []
    listener.create_subscription(Odometry, f"{NAMESPACE}/ugv_driver/odom", odoms.append, 10)
    listener.create_subscription(TFMessage, "/tf", tfs.append, 10)
    drive(without_tf, lambda: any(o.pose.pose.position.x > 0.05 for o in odoms))
    assert odoms and odoms[-1].pose.pose.position.x > 0.05
    assert not [t for m in tfs for t in m.transforms if t.header.frame_id == ODOM_FRAME]


def test_whole_numbers_for_calibration_doubles_are_accepted(integer_calibration):
    driver, listener, _ = integer_calibration
    odoms = []
    listener.create_subscription(Odometry, f"{NAMESPACE}/ugv_driver/odom", odoms.append, 10)
    drive(integer_calibration, lambda: any(o.pose.pose.position.x > 0.05 for o in odoms))
    assert odoms, "no Odometry with odom_track_width: 1"


def test_uncalibrated_driver_publishes_neither(uncalibrated):
    driver, _, executor = uncalibrated
    drive(uncalibrated, lambda: False, seconds=1.0)
    assert driver.count_publishers(f"{NAMESPACE}/ugv_driver/odom") == 0
    assert driver.count_publishers(f"{NAMESPACE}/ugv_driver/imu") == 0

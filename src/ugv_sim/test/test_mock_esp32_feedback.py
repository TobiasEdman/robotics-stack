"""Node test for the mock ESP32's T=1001 feedback.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. The mock listens on a free port and every topic it
uses is under the test's own prefix, so it never meets a running sim.
The test publishes wheel positions and an IMU reading, connects as the
driver does, and reads what the mock sends.
"""
from __future__ import annotations

import json
import math
import os
import socket
import sys
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from sensor_msgs.msg import Imu, JointState  # noqa: E402

# Make ugv_sim and ugv_driver importable when running pytest outside colcon.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ugv_sim"))
sys.path.insert(0, str(ROOT / "ugv_driver"))

from ugv_sim import feedback  # noqa: E402
from ugv_sim.mock_esp32 import MockEsp32, _Client  # noqa: E402

PREFIX = f"/mock_esp32_test_{os.getpid()}"
WHEELS = feedback.LEFT_WHEELS + feedback.RIGHT_WHEELS
# ROS's own topics, which every node has.
ROS_TOPICS = {"/rosout", "/parameter_events"}


def own_topics(node, executor, expected):
    """The topics ``node`` publishes and subscribes, once ``expected`` are seen."""
    deadline = time.monotonic() + 5.0
    while True:
        name, namespace = node.get_name(), node.get_namespace()
        topics = {t for t, _ in node.get_publisher_names_and_types_by_node(name, namespace)}
        topics |= {t for t, _ in node.get_subscriber_names_and_types_by_node(name, namespace)}
        if expected <= len(topics) or time.monotonic() > deadline:
            return topics
        executor.spin_once(timeout_sec=0.05)


@pytest.fixture
def rig():
    rclpy.init(args=["--ros-args",
                     "-p", "listen_port:=0",
                     "-p", f"joint_states_topic:={PREFIX}/joint_states",
                     "-p", f"imu_topic:={PREFIX}/imu",
                     "-p", "accel_noise_counts:=0.0", "-p", "gyro_noise_counts:=0.0",
                     "-p", "voltage_noise:=0.0", "-p", "jitter_s:=0.0",
                     # Every sample would start a burst, were bursts:=false ignored.
                     "-p", "bursts:=false", "-p", "burst_probability:=1.0",
                     "-p", f"cmd_vel_topic:={PREFIX}/diff_drive_controller/cmd_vel",
                     "-p", f"gimbal_topic:={PREFIX}/gimbal_controller/joint_trajectory"])
    mock = MockEsp32()
    feeder = rclpy.create_node("mock_esp32_test_feeder")
    executor = SingleThreadedExecutor()
    executor.add_node(mock)
    executor.add_node(feeder)
    client = socket.create_connection(("127.0.0.1", mock.port), timeout=5.0)
    client.settimeout(0.01)
    try:
        yield mock, feeder, executor, client
    finally:
        client.close()
        executor.shutdown()
        feeder.destroy_node()
        mock.destroy_node()
        rclpy.try_shutdown()


def joint_state(left, right):
    """Each side's (position, velocity) on both of its driven joints."""
    msg = JointState()
    msg.name = ["gimbal_pan", *WHEELS]
    sides = [left] * len(feedback.LEFT_WHEELS) + [right] * len(feedback.RIGHT_WHEELS)
    msg.position = [0.3] + [position for position, _ in sides]
    msg.velocity = [0.0] + [velocity for _, velocity in sides]
    return msg


def level_imu():
    msg = Imu()
    msg.linear_acceleration.z = feedback.G
    return msg


def read(rig, seconds, publish=None):
    """The JSON lines the mock sends within ``seconds``, spinning meanwhile."""
    return [msg for _, msg in read_timed(rig, seconds, publish)]


def read_timed(rig, seconds, publish=None):
    """(arrival time, message) for each line sent within ``seconds``."""
    _, _, executor, client = rig
    buf, lines = b"", []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if publish:
            publish()
        executor.spin_once(timeout_sec=0.01)
        try:
            buf += client.recv(4096)
        except socket.timeout:
            continue
        now = time.monotonic()
        *done, buf = buf.split(b"\n")
        lines.extend((now, json.loads(line)) for line in done if line)
    return lines


def feeding(rig, left, right=None, inertial=None):
    """A publisher of the wheels, each side's (position, velocity), and the IMU."""
    _, feeder, _, _ = rig
    joints = feeder.create_publisher(JointState, f"{PREFIX}/joint_states", 10)
    imu = feeder.create_publisher(Imu, f"{PREFIX}/imu", 10)

    def publish():
        joints.publish(joint_state(left, right or left))
        imu.publish(inertial or level_imu())
    return publish


def test_nothing_is_sent_before_joint_states_and_imu_arrive(rig):
    assert [m for m in read(rig, 0.5) if m.get("T") == 1001] == []


def test_feedback_carries_the_wheels_and_the_imu_in_counts(rig):
    # On a 0.04 m wheel, 2.5 rad left is 0.1 m, 9 counts of 0.0101, and
    # 5.0 rad right 0.2 m, 20 counts of 0.0099: a swapped side shows.
    lines = read(rig, 3.0, feeding(rig, (2.5, 1.0), (5.0, 2.0)))
    got = [m for m in lines if m.get("T") == 1001]
    assert got, f"no T=1001 in {lines[:5]}"
    last = got[-1]
    assert (last["odl"], last["odr"]) == (9, 20)
    assert (last["L"], last["R"]) == (pytest.approx(0.04), pytest.approx(0.08))
    assert (last["ax"], last["ay"], last["az"]) == (0, 0, 8440)
    assert (last["gx"], last["gy"], last["gz"]) == (-26, 12, 3)
    assert last["v"] == 1110


def test_feedback_comes_at_about_20_hz(rig):
    publish = feeding(rig, (0.0, 0.0))
    read(rig, 1.0, publish)  # until the first message is through
    got = [m for m in read(rig, 2.0, publish) if m.get("T") == 1001]
    assert 30 <= len(got) <= 50


def test_bursts_false_sends_each_line_on_its_own(rig):
    # burst_probability is 1 in the rig: with bursts on, nearly every
    # line would arrive in a group, a few milliseconds after the last.
    publish = feeding(rig, (0.0, 0.0))
    read(rig, 1.0, publish)  # until the first message is through
    times = [t for t, m in read_timed(rig, 3.0, publish) if m.get("T") == 1001]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert len(gaps) > 40
    assert sum(g < 0.01 for g in gaps) <= 0.2 * len(gaps)


def test_the_mock_uses_only_the_tests_topics(rig):
    mock, _, executor, _ = rig
    topics = own_topics(mock, executor, expected=6)
    assert len(topics) >= 6, topics
    assert {t for t in topics if not t.startswith(PREFIX + "/")} <= ROS_TOPICS, topics


def test_commands_are_still_acknowledged(rig):
    _, _, _, client = rig
    client.sendall(b'{"T":1,"L":0.1,"R":0.1}\n')
    assert {"T": 1003} in read(rig, 1.0)


# --- robustness ----------------------------------------------------------------

@pytest.mark.parametrize("bad", ["joints", "imu"])
def test_a_non_finite_reading_is_dropped_and_the_feed_goes_on(rig, bad):
    # Gazebo's physics can blow up; a NaN must not stop the feedback for good.
    broken = level_imu()
    broken.angular_velocity.z = math.nan
    if bad == "joints":
        read(rig, 0.5, feeding(rig, (math.nan, 0.0)))
    else:
        read(rig, 0.5, feeding(rig, (2.5, 1.0), inertial=broken))
    got = [m for m in read(rig, 2.0, feeding(rig, (2.5, 1.0))) if m.get("T") == 1001]
    assert got, "the feed stopped after a non-finite reading"
    assert (got[-1]["odl"], got[-1]["odr"]) == (9, 10)


def test_a_client_that_stops_reading_is_dropped_not_waited_for():
    ours, theirs = socket.socketpair()
    ours.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
    theirs.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
    client = _Client(ours, timeout_s=0.2)
    done = threading.Event()

    def flood():
        for _ in range(100_000):  # far more than any socket buffer holds
            client.send(b"x" * 1024)
            if client.closed:
                break
        done.set()

    threading.Thread(target=flood, daemon=True).start()
    try:
        assert done.wait(5.0), "the send blocked on a client that does not read"
        assert client.closed
    finally:
        ours.close()
        theirs.close()


@pytest.mark.parametrize("override", [
    "seed:=.inf", "seed:=1.5", "rate_hz:=true", "rate_hz:=2.0", "wheel_radius:=0.0",
    # Waiting out a stalled client must not starve the driver past its gap limit.
    "send_timeout_sec:=0.1", "send_timeout_sec:=true",
])
def test_unusable_parameters_stop_the_mock(override):
    rclpy.init(args=["--ros-args", "-p", "listen_port:=0", "-p", override])
    try:
        with pytest.raises(ValueError):
            MockEsp32()
    finally:
        rclpy.try_shutdown()

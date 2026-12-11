"""Node test for ``ugv_calibrate record``.

Needs rclpy, so it runs in the ros:jazzy CI job and is skipped where ROS
is not installed. Like test_node_feedback, it lives in its own namespace,
so on the rover it never listens to the real /ugv_driver.
"""
from __future__ import annotations

import io
import json
import os
import sys
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402

# Make the package importable when running pytest outside colcon.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ugv_driver import calibrate, calibration  # noqa: E402
from ugv_driver.recorder import FeedbackRecorder, record  # noqa: E402

NAMESPACE = f"/ugv_calibrate_test_{os.getpid()}"
TOPIC = f"{NAMESPACE}/ugv_driver/feedback/raw"
ROS_ARGS = ["--ros-args", "-r", f"__ns:={NAMESPACE}"]


def raw_message(stamp, **values):
    msg = DiagnosticArray()
    nanoseconds = round(stamp * 1e9)
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(nanoseconds, 10 ** 9)
    msg.status = [DiagnosticStatus(
        name="ugv_driver: esp32 T=1001", hardware_id="esp32",
        values=[KeyValue(key=k, value=v) for k, v in values.items()])]
    return msg


def test_recorder_writes_each_message_as_a_line():
    rclpy.init(args=ROS_ARGS)
    out = io.StringIO()
    recorder = FeedbackRecorder(out, TOPIC)
    talker = rclpy.create_node("feedback_raw_talker")
    executor = SingleThreadedExecutor()
    executor.add_node(recorder)
    executor.add_node(talker)
    try:
        assert recorder.get_namespace() == NAMESPACE
        publisher = talker.create_publisher(DiagnosticArray, TOPIC, 10)
        # Publish until two lines arrive: the first messages can go out
        # before the subscription is matched.
        deadline = time.monotonic() + 10.0
        sent = 0
        while recorder.count < 2 and time.monotonic() < deadline:
            publisher.publish(raw_message(12.5 + 0.05 * sent,
                                          L="0.19", odl=str(26 + sent), mz="964"))
            sent += 1
            executor.spin_once(timeout_sec=0.1)
        assert recorder.count >= 2, "nothing arrived within 10 s"
    finally:
        executor.shutdown()
        talker.destroy_node()
        recorder.destroy_node()
        rclpy.try_shutdown()
    lines = out.getvalue().splitlines()
    first = json.loads(lines[0])
    assert first["fields"]["L"] == 0.19 and first["fields"]["mz"] == 964
    assert type(first["fields"]["odl"]) is int
    samples = calibration.load_recording(lines)
    # The message's own stamps, not the recorder's clock (about 1.7e9 s).
    sent_stamps = [12.5 + 0.05 * k for k in range(sent)]
    for s in samples:
        assert min(abs(s.t - stamp) for stamp in sent_stamps) < 1e-6, s.t


def test_record_ends_after_its_duration():
    out = io.StringIO()
    started = time.monotonic()
    assert record(out, TOPIC, 0.5, ROS_ARGS) == 0
    assert time.monotonic() - started < 5.0
    assert out.getvalue() == ""


def test_cli_record_removes_the_file_when_nothing_arrived(tmp_path, capsys):
    path = tmp_path / "empty.jsonl"
    assert calibrate.main(["record", str(path), "--topic", TOPIC,
                           "--duration", "0.5", *ROS_ARGS]) == 1
    assert "no message arrived" in capsys.readouterr().err
    assert not path.exists()

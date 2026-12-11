"""Record the driver's ~/feedback/raw as calibration lines.

The ROS half of ``ugv_calibrate record``, imported only when recording so
that the solvers run without ROS. It only listens: it publishes nothing
and cannot move the rover.
"""
from __future__ import annotations

import time
from typing import Optional, TextIO

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from ugv_driver.calibration import record_line


class FeedbackRecorder(Node):
    """Writes each status of each message on ``topic`` as one line to ``out``.

    The stamp is the message's, set by the driver when the ESP32's line
    arrived, not the time it reached the recorder.
    """

    def __init__(self, out: TextIO, topic: str) -> None:
        super().__init__("ugv_calibrate_recorder")
        self._out = out
        self.count = 0
        self.create_subscription(DiagnosticArray, topic, self._on_raw, 100)

    def _on_raw(self, msg: DiagnosticArray) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        for status in msg.status:
            values = ((kv.key, kv.value) for kv in status.values)
            self._out.write(record_line(stamp, values) + "\n")
            self.count += 1


def record(out: TextIO, topic: str, duration: Optional[float], ros_args: list[str]) -> int:
    """Record until Ctrl-C or ``duration`` seconds; return the lines written."""
    rclpy.init(args=ros_args or None)
    node = FeedbackRecorder(out, topic)
    deadline = None if duration is None else time.monotonic() + duration
    try:
        while rclpy.ok() and (deadline is None or time.monotonic() < deadline):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C is how a recording without --duration ends.
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return node.count

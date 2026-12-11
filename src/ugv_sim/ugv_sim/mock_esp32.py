"""Mock ESP32 — TCP-side counterpart of `ugv_driver`'s JSON-over-UART.

Listens on a TCP port (default 9000); ugv_driver_node connects via
``serial_port:=socket://localhost:9000`` so the same JSON pipeline
that runs on hardware drives the simulated rover.

Per-command behaviour:

* T=1   (drive):  publishes ``geometry_msgs/TwistStamped`` on a configurable
                  output topic (default ``/diff_drive_controller/cmd_vel``).
                  Reverses ugv_driver's wheel-speed conversion so the
                  ros2_control DiffDriveController sees the same Twist
                  the user originally published. TwistStamped (not Twist)
                  is required: ros2_controllers >= 4.0 (Jazzy) removed
                  the ``use_stamped_vel`` opt-out.
* T=141 (gimbal): publishes ``trajectory_msgs/JointTrajectory`` on the
                  gimbal_controller command topic (default
                  ``/gimbal_controller/joint_trajectory``).
* T=132 (lights): logged only (no sim representation in v0.1).
* T=3   (oled):   logged only.
* T=-3  (oled reset): logged only.

For each accepted command the server writes a ``{"T":1003}`` ack back
on the same socket — matches the only response form ugv_driver
currently logs.

Feedback: like the rover's ESP32, the mock streams T=1001 to every
connected client at about 20 Hz, made by ``ugv_sim.feedback`` from the
driven wheel joints on ``joint_states_topic`` and the IMU on
``imu_topic``, with the scales, noise and timing of its parameters (one
per ``feedback.Config`` field). It is paced by the wall clock, as the
ESP32 is, not by sim time, and sends nothing until both topics have
arrived. ``bursts:=false`` sends at a steady rate: with sim time, the
lines of a burst reach ``ugv_calibrate record`` with equal stamps.

Decoupling note: this module imports ``ugv_driver.protocol`` for the
T-number constants and line encoding only. No serial / hardware imports.
"""
from __future__ import annotations

import json
import math
import socket
import socketserver
import threading
import time
from dataclasses import fields
from typing import Optional

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from ugv_driver import protocol
from ugv_driver.odometry import MAX_GAP_S
from ugv_sim import feedback

ACK = b'{"T":1003}\n'


def _twist_from_drive(left: float, right: float, track_width: float) -> TwistStamped:
    """Inverse of ugv_driver.kinematics.twist_to_wheel_speeds.

    Header (stamp + frame_id) is left zero — caller fills it in so the
    stamp matches the publish moment, not the math.
    """
    msg = TwistStamped()
    msg.twist.linear.x = (left + right) / 2.0
    msg.twist.angular.z = (right - left) / track_width
    return msg


def _gimbal_traj(pan_rad: float, tilt_rad: float, time_from_start_sec: float) -> JointTrajectory:
    traj = JointTrajectory()
    traj.joint_names = ["gimbal_pan", "gimbal_tilt"]
    point = JointTrajectoryPoint()
    point.positions = [float(pan_rad), float(tilt_rad)]
    sec = int(time_from_start_sec)
    point.time_from_start.sec = sec
    point.time_from_start.nanosec = int((time_from_start_sec - sec) * 1e9)
    traj.points.append(point)
    return traj


class _Client:
    """A connected socket; the lock keeps acks and feedback lines whole.

    A send that cannot finish within ``timeout_s`` means the client has
    stopped reading: it is shut down and marked closed, so it cannot hold
    up the feed to the others, which the rover's UART never would.
    """

    def __init__(self, sock: socket.socket, timeout_s: float, logger=None) -> None:
        self.sock = sock
        self.closed = False
        self._timeout = timeout_s
        self._logger = logger
        self._lock = threading.Lock()
        sock.settimeout(timeout_s)

    def send(self, data: bytes) -> bool:
        """Send ``data``; False when the client is, or is now, closed."""
        with self._lock:
            if self.closed:
                return False
            try:
                self.sock.sendall(data)
                return True
            except OSError as exc:  # TimeoutError too: the client stopped reading
                if isinstance(exc, TimeoutError) and self._logger is not None:
                    self._logger.warning(
                        f"a client read nothing for {self._timeout:g} s; dropping it")
                self.closed = True
                try:
                    self.sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                return False


class _Server(socketserver.ThreadingTCPServer):
    # Class attributes, so they apply before the port is bound: a restarted
    # sim can bind 9000 again at once.
    allow_reuse_address = True
    daemon_threads = True


class MockEsp32(Node):
    """rclpy node hosting the TCP server + ROS publishers."""

    def __init__(self) -> None:
        super().__init__("mock_esp32")

        self.declare_parameter("listen_host", "127.0.0.1")
        self.declare_parameter("listen_port", 9000)
        self.declare_parameter("track_width", 0.172)
        self.declare_parameter("cmd_vel_topic", "/diff_drive_controller/cmd_vel")
        self.declare_parameter("gimbal_topic", "/gimbal_controller/joint_trajectory")
        self.declare_parameter("gimbal_move_time_sec", 0.5)
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("imu_topic", "/imu")
        self.declare_parameter("wheel_radius", feedback.WHEEL_RADIUS,
                               ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter("left_wheel_joints", list(feedback.LEFT_WHEELS))
        self.declare_parameter("right_wheel_joints", list(feedback.RIGHT_WHEELS))
        # A client that reads never fills its send buffer, so this only
        # ever drops one that has stopped; short, so the others' feed stays
        # under the driver's gap limit meanwhile.
        self.declare_parameter("send_timeout_sec", 0.02,
                               ParameterDescriptor(dynamic_typing=True))
        self._config = self._feedback_config()

        self._track = float(self.get_parameter("track_width").value)
        self._gimbal_move_time = float(self.get_parameter("gimbal_move_time_sec").value)
        self._radius = self.get_parameter("wheel_radius").value
        if (isinstance(self._radius, bool) or not isinstance(self._radius, (int, float))
                or not (math.isfinite(self._radius) and self._radius > 0)):
            raise ValueError(f"wheel_radius must be positive, not {self._radius!r}")
        self._radius = float(self._radius)
        self._left_joints = list(self.get_parameter("left_wheel_joints").value)
        self._right_joints = list(self.get_parameter("right_wheel_joints").value)
        self._send_timeout = self.get_parameter("send_timeout_sec").value
        if (isinstance(self._send_timeout, bool)
                or not isinstance(self._send_timeout, (int, float))
                or not (math.isfinite(self._send_timeout) and self._send_timeout > 0)):
            raise ValueError(f"send_timeout_sec must be positive, not {self._send_timeout!r}")
        self._send_timeout = float(self._send_timeout)
        if self._send_timeout + self._config.max_send_gap_s >= MAX_GAP_S:
            raise ValueError(
                f"send_timeout_sec {self._send_timeout:g} with sends up to "
                f"{self._config.max_send_gap_s:.3f} s apart could starve the driver past its "
                f"{MAX_GAP_S} s gap limit while a stalled client is waited out")

        self._twist_pub = self.create_publisher(
            TwistStamped, self.get_parameter("cmd_vel_topic").value, 10
        )
        self._gimbal_pub = self.create_publisher(
            JointTrajectory, self.get_parameter("gimbal_topic").value, 10
        )

        # The latest wheel and IMU state, each replaced whole by its callback.
        self._wheels: Optional[tuple[tuple[float, float], tuple[float, float]]] = None
        self._inertial: Optional[tuple[tuple, tuple]] = None
        self.create_subscription(
            JointState, self.get_parameter("joint_states_topic").value,
            self._on_joint_states, 10)
        self.create_subscription(
            Imu, self.get_parameter("imu_topic").value, self._on_imu, 10)

        self._connections: set[_Client] = set()
        self._connections_lock = threading.Lock()
        host = self.get_parameter("listen_host").value
        port = int(self.get_parameter("listen_port").value)
        self._server = self._make_server(host, port)
        self._server_thread = threading.Thread(
            target=self._server.serve_forever, daemon=True
        )
        self._server_thread.start()
        self.get_logger().info(f"mock_esp32 listening on {host}:{self.port}")

        self._stop = threading.Event()
        self._feed_thread = threading.Thread(target=self._feed, daemon=True)
        self._feed_thread.start()

    @property
    def port(self) -> int:
        """The port listened on; the one the OS chose for ``listen_port:=0``."""
        return self._server.server_address[1]

    def _feedback_config(self) -> feedback.Config:
        # Any type is accepted, so `-p gyro_bias_z:=3` works for 3.0.
        anything = ParameterDescriptor(dynamic_typing=True)
        values = {}
        for f in fields(feedback.Config):
            value = self.declare_parameter(f.name, f.default, anything).value
            kind = type(f.default)
            if kind is bool:
                if not isinstance(value, bool):
                    raise ValueError(f"{f.name} must be true or false, not {value!r}")
            elif (isinstance(value, bool) or not isinstance(value, (int, float))
                  or (kind is int and not (math.isfinite(value) and value == int(value)))):
                raise ValueError(f"{f.name} must be a {kind.__name__}, not {value!r}")
            values[f.name] = kind(value)
        return feedback.Config(**values)

    def _make_server(self, host: str, port: int) -> "socketserver.TCPServer":
        node = self  # capture for handler

        class Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                node.get_logger().info(f"client connected: {self.client_address}")
                client = _Client(self.request, node._send_timeout, node.get_logger())
                with node._connections_lock:
                    node._connections.add(client)
                buf = bytearray()
                try:
                    while not client.closed:
                        try:
                            chunk = self.request.recv(4096)
                        except TimeoutError:  # the send timeout; no command yet
                            continue
                        except OSError:
                            break
                        if not chunk:
                            break
                        buf.extend(chunk)
                        while True:
                            nl = buf.find(b"\n")
                            if nl < 0:
                                break
                            line = bytes(buf[:nl])
                            del buf[: nl + 1]
                            node._handle_line(line, client)
                finally:
                    with node._connections_lock:
                        node._connections.discard(client)
                node.get_logger().info(f"client disconnected: {self.client_address}")

        return _Server((host, port), Handler)

    def _handle_line(self, line: bytes, client: _Client) -> None:
        try:
            msg = json.loads(line)
        except json.JSONDecodeError:
            self.get_logger().warning(f"invalid JSON: {line!r}")
            return

        t = msg.get("T")
        if t == protocol.T_DRIVE:
            self._on_drive(msg)
        elif t == protocol.T_GIMBAL:
            self._on_gimbal(msg)
        elif t == protocol.T_LIGHT:
            self.get_logger().debug(f"light: {msg}")
        elif t in (protocol.T_OLED_WRITE, protocol.T_OLED_RESET):
            self.get_logger().debug(f"oled: {msg}")
        else:
            self.get_logger().info(f"unhandled T={t!r}: {msg}")

        client.send(ACK)

    def _on_drive(self, msg: dict) -> None:
        try:
            left = float(msg["L"])
            right = float(msg["R"])
        except (KeyError, TypeError, ValueError):
            self.get_logger().warning(f"malformed T=1: {msg}")
            return
        twist = _twist_from_drive(left, right, self._track)
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = "base_link"
        self._twist_pub.publish(twist)

    def _on_gimbal(self, msg: dict) -> None:
        try:
            pan = float(msg["X"])
            tilt = float(msg["Y"])
        except (KeyError, TypeError, ValueError):
            self.get_logger().warning(f"malformed T=141: {msg}")
            return
        traj = _gimbal_traj(pan, tilt, self._gimbal_move_time)
        self._gimbal_pub.publish(traj)

    # --- feedback ---------------------------------------------------------

    def _on_joint_states(self, msg: JointState) -> None:
        sides = [feedback.side_travel(msg.name, msg.position, msg.velocity,
                                      joints, self._radius)
                 for joints in (self._left_joints, self._right_joints)]
        if None in sides:
            return  # a JointState without the wheels, such as the gimbal's alone
        if not all(math.isfinite(v) for side in sides for v in side):
            self.get_logger().warning(
                f"dropping a non-finite wheel state: {sides}", throttle_duration_sec=5.0)
            return
        self._wheels = (sides[0], sides[1])

    def _on_imu(self, msg: Imu) -> None:
        a, w = msg.linear_acceleration, msg.angular_velocity
        inertial = ((a.x, a.y, a.z), (w.x, w.y, w.z))
        if not all(math.isfinite(v) for vector in inertial for v in vector):
            self.get_logger().warning(
                f"dropping a non-finite IMU reading: {inertial}", throttle_duration_sec=5.0)
            return
        self._inertial = inertial

    def _feed(self) -> None:
        """Sample and send T=1001 on the pacer's schedule until stopped."""
        model = feedback.Feedback(self._config)
        pacer = feedback.Pacer(self._config)
        start = time.monotonic()
        kept: list[bytes] = []
        started = False
        while True:
            t, send = pacer.next()
            if self._stop.wait(max(0.0, start + t - time.monotonic())):
                return
            wheels, inertial = self._wheels, self._inertial
            if wheels is not None and inertial is not None:
                (left, left_speed), (right, right_speed) = wheels
                try:
                    kept.append(protocol.encode(
                        model.message(left, right, left_speed, right_speed, *inertial)))
                except Exception as exc:  # noqa: BLE001 — the feed must outlive a bad sample
                    self.get_logger().error(
                        f"skipping a sample: {exc!r}", throttle_duration_sec=5.0)
                if kept and not started:
                    started = True
                    c = self._config
                    self.get_logger().info(
                        f"sending T=1001 at {c.rate_hz:g} Hz, "
                        f"bursts {'on' if c.bursts else 'off'}, seed {c.seed}")
            if send and kept:
                data = b"".join(kept)
                kept.clear()
                with self._connections_lock:
                    clients = list(self._connections)
                for client in clients:
                    client.send(data)

    def destroy_node(self) -> bool:
        self._stop.set()
        self._feed_thread.join(timeout=2.0)
        if self._feed_thread.is_alive():
            self.get_logger().warning("the feedback thread did not stop within 2 s")
        self._server.shutdown()
        self._server.server_close()
        return super().destroy_node()


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = MockEsp32()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

"""ROS2 driver node for the Waveshare UGV Rover ESP32 lower computer.

Subscribes:
    /cmd_vel         geometry_msgs/Twist           -> T=1 drive
    ~/gimbal/cmd     sensor_msgs/JointState        -> T=141 gimbal
                     (joint names: gimbal_pan, gimbal_tilt)
    ~/lights         geometry_msgs/Vector3         -> T=132 light
                     (x = base PWM, y = head PWM)
    ~/oled           std_msgs/String               -> T=3 OLED line 0

Publishes:
    ~/battery        sensor_msgs/BatteryState      <- T=1001 feedback (v)
    ~/feedback/raw   diagnostic_msgs/DiagnosticArray
                                                   <- T=1001 feedback, raw
    ~/imu            sensor_msgs/Imu               <- ax..gz, once calibrated
    ~/odom           nav_msgs/Odometry             <- odl, odr, once calibrated
    /tf              odom -> base_link             (publish_odom_tf)

The ESP32 streams T=1001 base feedback at about 20 Hz. Each message
with a valid voltage is published on ~/battery, and the node warns at
most every 10 s while the voltage is below ``battery_low_voltage``
(default 10.5 V, 3.5 V per cell of the 3S pack). ``v`` is taken to be
in hundredths of a volt (inferred from plausibility, not measured).

For calibration, every T=1001 message's numeric fields (``L``, ``R``,
``ax``..``mz``, ``odl``, ``odr``, ``v`` on the rover) are also published
unchanged on ~/feedback/raw: one DiagnosticStatus whose key/value pairs
hold the values as the ESP32 sent them.

Imu and Odometry need the scales that ``ugv_calibrate`` measures on the
floor; ``ugv_calibrate params`` writes them as a parameter file. Until
an output's scales are set it stays off, and the node says so once.
~/odom integrates ``odl``/``odr`` with ``encoder_m_per_count_left``/
``_right`` and the effective ``odom_track_width`` (``odometry.py``), in
``odom_frame_id`` with child ``base_frame_id``, and with
``publish_odom_tf`` also broadcasts that transform. ~/imu scales the
accelerometer by ``accel_m_s2_per_count`` and the gyro by
``gyro_rad_s_per_count`` in the sensor's own axes, frame
``imu_frame_id``, with no orientation. The gyro bias is estimated over
the first ``gyro_bias_window_sec`` while the encoders show the rover
standing, or else taken from ``gyro_bias_x``/``_y``/``_z``
(``imu.py``); Imu starts once it is known. Both time their intervals
with a monotonic clock, so a system clock set by NTP does not disturb
them; the messages carry ROS time. Covariances are left zero, which
means "unknown" for Imu but would read as exact to an EKF fusing
~/odom: set them before one does.

Connection: ``LinkSupervisor`` opens ``serial_port`` on a background
thread. A failed open is retried with backoff (0.1 s doubling to 2 s)
for up to ``connect_timeout_sec`` (default 30; 0 = one attempt), so an
ESP32, UART or sim mock that comes up after the driver is still found.
After a read or write failure the link is reopened under the same
bound. Commands arriving while no link is open are dropped (dry mode),
never queued.

Deadman: a timer at ``cmd_timeout_sec`` sends ``T=1 L=0 R=0`` whenever
the most recent /cmd_vel is older than the timeout.

On shutdown the driver turns both lamps off (``T=132`` 0/0) before it
closes the link, so the lamps do not stay lit after a Ctrl-C, whoever
lit them.

The firmware unit interpretation of T=1 ``{L, R}`` (true m/s vs.
PWM-scaled) is unverified until hardware bringup. ``kinematics.py``
returns m/s; this node passes them through.
"""
from __future__ import annotations

import math
import signal
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.logging import LoggingSeverity
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, Imu, JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from ugv_driver import protocol
from ugv_driver.imu import GyroBias, scale_imu
from ugv_driver.kinematics import saturate, twist_to_wheel_speeds
from ugv_driver.link_supervisor import ConnectPolicy, LinkSupervisor
from ugv_driver.odometry import WheelOdometry, yaw_quaternion
from ugv_driver.serial_link import SerialLink

GIMBAL_JOINTS = ("gimbal_pan", "gimbal_tilt")
ACCEL_FIELDS = ("ax", "ay", "az")
GYRO_FIELDS = ("gx", "gy", "gz")
ENCODER_FIELDS = ("odl", "odr")


class UgvDriverNode(Node):
    """rclpy node mediating ROS2 topics and the ESP32 JSON-over-UART link."""

    def __init__(self) -> None:
        super().__init__("ugv_driver")

        # --- parameters ---------------------------------------------------
        self.declare_parameter("serial_port", "/dev/serial0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("track_width", 0.172)
        self.declare_parameter("wheel_radius", 0.040)
        self.declare_parameter("max_linear_speed", 1.3)
        self.declare_parameter("cmd_timeout_sec", 0.5)
        self.declare_parameter("connect_timeout_sec", 30.0)
        self.declare_parameter("battery_low_voltage", 10.5)
        # Calibration (ugv_calibrate params); 0 leaves that output off.
        # Any type is accepted, so a hand-edited `1` for 1.0 does not stop
        # the node; _float() converts, and turns the output off if it can't.
        numbers = ParameterDescriptor(dynamic_typing=True)
        for name, default in (("encoder_m_per_count_left", 0.0),
                              ("encoder_m_per_count_right", 0.0),
                              ("odom_track_width", 0.0),
                              ("accel_m_s2_per_count", 0.0),
                              ("gyro_rad_s_per_count", 0.0),
                              ("gyro_bias_x", 0.0), ("gyro_bias_y", 0.0), ("gyro_bias_z", 0.0),
                              ("gyro_bias_window_sec", 2.0)):
            self.declare_parameter(name, default, numbers)
        self.declare_parameter("publish_odom_tf", True, numbers)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("imu_frame_id", "base_imu_link")

        port = self.get_parameter("serial_port").value
        baud = self.get_parameter("baud_rate").value
        self._track = float(self.get_parameter("track_width").value)
        self._max_speed = float(self.get_parameter("max_linear_speed").value)
        self._cmd_timeout = float(self.get_parameter("cmd_timeout_sec").value)
        self._low_voltage = float(self.get_parameter("battery_low_voltage").value)
        policy = ConnectPolicy(
            timeout_sec=float(self.get_parameter("connect_timeout_sec").value)
        )

        # --- publishers ---------------------------------------------------
        self._battery_pub = self.create_publisher(BatteryState, "~/battery", 10)
        self._raw_pub = self.create_publisher(DiagnosticArray, "~/feedback/raw", 10)
        self._setup_odometry()
        self._setup_imu()

        # --- serial link (opened and reopened on the supervisor thread) ----
        self._link = LinkSupervisor(
            opener=lambda: SerialLink.open(port, baud),
            policy=policy,
            logger=self.get_logger(),
            target=f"{port} @ {baud}",
            on_message=self._on_feedback,
        )

        # --- subscriptions ------------------------------------------------
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(
            JointState, "~/gimbal/cmd", self._on_gimbal_cmd, 10
        )
        self.create_subscription(Vector3, "~/lights", self._on_lights, 10)
        self.create_subscription(String, "~/oled", self._on_oled, 10)

        # --- deadman ------------------------------------------------------
        self._last_cmd_time = self.get_clock().now()
        self.create_timer(self._cmd_timeout / 2.0, self._deadman_tick)

        self._link.start()

    # --- callbacks --------------------------------------------------------

    def _on_cmd_vel(self, msg: Twist) -> None:
        left, right = twist_to_wheel_speeds(msg.linear.x, msg.angular.z, self._track)
        left, right = saturate(left, right, self._max_speed)
        self._send(protocol.build_drive(left, right))
        self._last_cmd_time = self.get_clock().now()

    def _on_gimbal_cmd(self, msg: JointState) -> None:
        index = {name: i for i, name in enumerate(msg.name)}
        try:
            pan = msg.position[index[GIMBAL_JOINTS[0]]]
            tilt = msg.position[index[GIMBAL_JOINTS[1]]]
        except (KeyError, IndexError):
            self.get_logger().warn(
                f"gimbal/cmd missing joints {GIMBAL_JOINTS}; got names={list(msg.name)}"
            )
            return
        # velocity is optional; default to a moderate servo speed.
        speed = 60
        if msg.velocity:
            try:
                speed = int(abs(msg.velocity[index[GIMBAL_JOINTS[0]]]) * 60)
            except (KeyError, IndexError):
                pass
        self._send(protocol.build_gimbal(pan, tilt, speed))

    def _on_lights(self, msg: Vector3) -> None:
        self._send(protocol.build_light(int(msg.x), int(msg.y)))

    def _on_oled(self, msg: String) -> None:
        self._send(protocol.build_oled(0, msg.data))

    # --- deadman ----------------------------------------------------------

    def _deadman_tick(self) -> None:
        elapsed = (self.get_clock().now() - self._last_cmd_time).nanoseconds / 1e9
        if elapsed > self._cmd_timeout:
            self._send(protocol.build_drive(0.0, 0.0))

    # --- feedback ---------------------------------------------------------

    def _on_feedback(self, msg: dict) -> None:
        if self.get_logger().is_enabled_for(LoggingSeverity.DEBUG):
            self.get_logger().debug(f"esp32 -> {msg}")
        fields = protocol.parse_feedback(msg)
        if fields:
            self._publish_raw(fields)
            now = self.get_clock().now()
            if self._odometry is not None:
                self._publish_odometry(fields, now)
            if self._gyro_bias is not None:
                self._publish_imu(fields, now)
        voltage = protocol.parse_voltage(msg)
        if voltage is None:
            return
        battery = BatteryState()
        battery.header.stamp = self.get_clock().now().to_msg()
        battery.header.frame_id = "base_link"
        battery.voltage = voltage
        for name in ("temperature", "current", "charge", "capacity",
                     "design_capacity", "percentage"):
            setattr(battery, name, math.nan)
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        battery.present = True
        self._battery_pub.publish(battery)
        if voltage < self._low_voltage:
            self.get_logger().warn(
                f"battery low: {voltage:.2f} V "
                f"(below {self._low_voltage:.2f} V); charge or stop the rover",
                throttle_duration_sec=10.0,
            )

    def _publish_raw(self, fields: dict) -> None:
        status = DiagnosticStatus()
        status.level = DiagnosticStatus.OK
        status.name = "ugv_driver: esp32 T=1001"
        status.hardware_id = "esp32"
        status.message = "raw values as sent; units uncalibrated"
        status.values = [KeyValue(key=key, value=str(value)) for key, value in fields.items()]
        # No frame_id: the raw IMU values are in the sensor's own axes.
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._raw_pub.publish(array)

    # --- calibrated outputs --------------------------------------------

    def _float(self, name: str) -> float:
        """A calibration parameter as a float; NaN if it is not a number."""
        value = self.get_parameter(name).value
        try:
            if isinstance(value, bool):
                raise TypeError
            return float(value)
        except (TypeError, ValueError):
            self.get_logger().error(f"{name} is not a number: {value!r}")
            return math.nan

    def _setup_odometry(self) -> None:
        self._odometry = None
        scales = [self._float(n) for n in (
            "encoder_m_per_count_left", "encoder_m_per_count_right", "odom_track_width")]
        if not all(math.isfinite(v) and v != 0 for v in scales):
            self.get_logger().info(
                "odometry off: set encoder_m_per_count_left/_right and odom_track_width "
                "(see ugv_calibrate params)")
            return
        try:
            self._odometry = WheelOdometry(*scales, max_speed=self._max_speed)
        except ValueError as exc:
            self.get_logger().error(f"odometry off: {exc}")
            return
        self._odom_frame = str(self.get_parameter("odom_frame_id").value)
        self._base_frame = str(self.get_parameter("base_frame_id").value)
        self._odom_pub = self.create_publisher(Odometry, "~/odom", 10)
        publish_tf = self.get_parameter("publish_odom_tf").value
        if publish_tf not in (True, False, 0, 1):
            self.get_logger().error(
                f"publish_odom_tf is not true/false: {publish_tf!r}; publishing the transform")
            publish_tf = True
        self._tf = TransformBroadcaster(self) if publish_tf else None

    def _setup_imu(self) -> None:
        self._gyro_bias = None
        self._accel_scale = self._float("accel_m_s2_per_count")
        self._gyro_scale = self._float("gyro_rad_s_per_count")
        if not all(math.isfinite(v) and v > 0 for v in (self._accel_scale, self._gyro_scale)):
            self.get_logger().info(
                "imu off: set accel_m_s2_per_count and gyro_rad_s_per_count "
                "(see ugv_calibrate params)")
            return
        fallback = [self._float(f"gyro_bias_{axis}") for axis in "xyz"]
        window = self._float("gyro_bias_window_sec")
        if not all(math.isfinite(v) for v in fallback + [window]):
            self.get_logger().error("imu off: a gyro bias parameter is not a number")
            return
        self._gyro_bias = GyroBias(window, fallback)
        self._imu_frame = str(self.get_parameter("imu_frame_id").value)
        self._imu_pub = self.create_publisher(Imu, "~/imu", 10)

    def _publish_odometry(self, fields: dict, now) -> None:
        if not all(k in fields for k in ENCODER_FIELDS):
            return
        step = self._odometry.update(time.monotonic(), fields["odl"], fields["odr"])
        if step is None:
            return
        if step.skipped:
            why = ("after a silence, the counts start afresh" if step.reason == "gap"
                   else "a step faster than the rover can drive: a counter reset?")
            self.get_logger().warn(
                f"odometry skipped odl={fields['odl']}, odr={fields['odr']}: {why}",
                throttle_duration_sec=10.0)
            return
        odom = self._odometry
        x, y, z, w = yaw_quaternion(odom.yaw)
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._base_frame
        msg.pose.pose.position.x = odom.x
        msg.pose.pose.position.y = odom.y
        orientation = msg.pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = x, y, z, w
        msg.twist.twist.linear.x = step.v
        msg.twist.twist.angular.z = step.omega
        self._odom_pub.publish(msg)
        if self._tf is not None:
            transform = TransformStamped()
            transform.header = msg.header
            transform.child_frame_id = self._base_frame
            transform.transform.translation.x = odom.x
            transform.transform.translation.y = odom.y
            transform.transform.rotation = msg.pose.pose.orientation
            self._tf.sendTransform(transform)

    def _publish_imu(self, fields: dict, now) -> None:
        if not all(k in fields for k in ACCEL_FIELDS + GYRO_FIELDS):
            return
        gyro = [fields[k] for k in GYRO_FIELDS]
        encoders = ([fields[k] for k in ENCODER_FIELDS]
                    if all(k in fields for k in ENCODER_FIELDS) else None)
        decided = self._gyro_bias.update(time.monotonic(), gyro, encoders)
        if decided == "estimated":
            self.get_logger().info(f"gyro bias estimated: {self._gyro_bias.bias}")
        elif decided is not None:
            self.get_logger().warn(
                f"gyro bias not estimated ({decided}): using the calibrated "
                f"gyro_bias_x/_y/_z {self._gyro_bias.bias}")
        if not self._gyro_bias.ready:
            return
        accel, rate = scale_imu([fields[k] for k in ACCEL_FIELDS], gyro, self._gyro_bias.bias,
                                self._accel_scale, self._gyro_scale)
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._imu_frame
        msg.orientation_covariance[0] = -1.0  # no orientation estimate
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = rate
        self._imu_pub.publish(msg)

    # --- helpers ----------------------------------------------------------

    def _send(self, command: dict) -> None:
        self._link.send(command)

    def destroy_node(self) -> bool:
        # The lamps go dark with the driver, whoever lit them: on Ctrl-C the
        # driver can stop before another node's "off" reaches it.
        self._send(protocol.build_light(0, 0))
        self._link.stop()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UgvDriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # On SIGINT rclpy's own signal handler has already shut the
        # context down, so the shutdown below must tolerate that.
        pass
    finally:
        # A terminal's Ctrl-C and ros2 launch each send SIGINT: the second
        # must not cut the cleanup before the lamps are off.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

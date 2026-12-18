"""ROS 2 node: follow a wall using /scan, driving /cmd_vel.

SAFETY (AGENTS.md hardware rule): this moves the wheels. Run it in Gazebo first,
and on the rover only with the person who has it watching.

* Starts DISARMED: it publishes nothing until armed, so keyboard teleop still works.
      ros2 param set /wall_follower armed true     # go
      ros2 param set /wall_follower armed false    # stop (sends zero velocity at once)
* While armed it stops (zero velocity) if scans are older than ``scan_timeout_s``.
* Speed and turn rate are capped by ``max_speed`` and ``max_turn``; it never reverses.
* Ctrl-C sends zero velocity before exiting. ugv_driver's own deadman timeout is the
  last line of defence.
"""
from __future__ import annotations

import time

from .wallfollow import Command, WallFollowConfig, step, stop


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    class WallFollower(Node):
        def __init__(self) -> None:
            super().__init__("wall_follower")
            d = WallFollowConfig()
            p = self.declare_parameter
            p("armed", False)
            p("scan_topic", "/scan")
            p("cmd_vel_topic", "/cmd_vel")
            p("scan_timeout_s", 0.5)
            for name in ("forward_offset_deg", "angle_sign", "target_m", "max_speed", "max_turn", "kp",
                         "front_stop_m", "front_slow_m", "lost_wall_m"):
                p(name, float(getattr(d, name)))
            p("side", d.side)
            self.cfg = self._read_cfg()
            self.armed = bool(self.get_parameter("armed").value)
            self.timeout = float(self.get_parameter("scan_timeout_s").value)
            self.last_scan_t = 0.0
            self.last_cmd = stop("disarmed")
            self.pub = self.create_publisher(Twist, str(self.get_parameter("cmd_vel_topic").value), 10)
            self.state_pub = self.create_publisher(String, "~/state", 10)
            self.create_subscription(LaserScan, str(self.get_parameter("scan_topic").value), self.on_scan,
                                     qos_profile_sensor_data)
            self.create_timer(0.1, self.watchdog)
            self.add_on_set_parameters_callback(self.on_params)
            self.get_logger().warn(
                f"wall follower ready, {'ARMED' if self.armed else 'disarmed'}; following the {self.cfg.side} wall "
                f"at {self.cfg.target_m} m, max {self.cfg.max_speed} m/s. "
                "Arm: ros2 param set /wall_follower armed true")

        def _read_cfg(self, overrides=None) -> WallFollowConfig:
            g = lambda n: (overrides or {}).get(n, self.get_parameter(n).value)  # noqa: E731
            return WallFollowConfig(
                forward_offset_deg=float(g("forward_offset_deg")), angle_sign=float(g("angle_sign")),
                side=str(g("side")), target_m=float(g("target_m")), max_speed=float(g("max_speed")),
                max_turn=float(g("max_turn")), kp=float(g("kp")), front_stop_m=float(g("front_stop_m")),
                front_slow_m=float(g("front_slow_m")), lost_wall_m=float(g("lost_wall_m")))

        def on_params(self, params):
            changes = {pp.name: pp.value for pp in params}
            try:
                cfg = self._read_cfg(changes)
            except (ValueError, TypeError) as e:
                return SetParametersResult(successful=False, reason=str(e))
            self.cfg = cfg
            if "scan_timeout_s" in changes:
                self.timeout = float(changes["scan_timeout_s"])
            if "armed" in changes:
                self.armed = bool(changes["armed"])
                if not self.armed:
                    self.send(stop("disarmed"))
                self.get_logger().warn("ARMED: driving" if self.armed else "disarmed: stopped")
            return SetParametersResult(successful=True)

        def send(self, cmd: Command) -> None:
            t = Twist()
            t.linear.x = float(cmd.linear)
            t.angular.z = float(cmd.angular)
            self.pub.publish(t)
            self.last_cmd = cmd
            s = String()
            wall = "-" if cmd.wall_m is None else f"{cmd.wall_m:.2f}"
            front = "-" if cmd.front_m is None else f"{cmd.front_m:.2f}"
            s.data = f'{{"armed": {str(self.armed).lower()}, "mode": "{cmd.mode}", "v": {cmd.linear:.3f}, ' \
                     f'"w": {cmd.angular:.3f}, "wall": "{wall}", "front": "{front}"}}'
            self.state_pub.publish(s)

        def on_scan(self, msg: LaserScan) -> None:
            self.last_scan_t = time.monotonic()
            if not self.armed:
                return
            self.send(step(msg.angle_min, msg.angle_increment, msg.ranges, self.cfg))

        def watchdog(self) -> None:
            if self.armed and time.monotonic() - self.last_scan_t > self.timeout:
                self.send(stop("blind"))

    try:  # keep the ROS context alive on Ctrl-C, so the final stop can still be sent
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    node = WallFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(3):
                node.send(stop("shutdown"))
        except Exception as e:  # noqa: BLE001  (context already gone: ugv_driver's deadman stops the wheels)
            print(f"could not send final stop: {e}")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

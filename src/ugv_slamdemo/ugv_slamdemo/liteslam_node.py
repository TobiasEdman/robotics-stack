"""ROS 2 node: lightweight SLAM from /scan alone, with the live map page on port 8092.

Subscribes to /scan, /cmd_vel (only as a hint of how the rover is moving) and
/wall_follower/state. The page's Stop button is stop-only: it sends zero velocity on
/cmd_vel and disarms /wall_follower (armed=False), and never starts motion.
Use it when slam_toolbox or calibrated odometry is not available.
"""
from __future__ import annotations

import json
import math
import threading
import time


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    from .liteslam import LiteSlam, LiteSlamConfig, scan_to_points
    from .mapview import MapViewServer, disarm_wall_follower

    class LiteSlamNode(Node):
        def __init__(self) -> None:
            super().__init__("lite_slam")
            self.declare_parameter("host", "0.0.0.0")
            self.declare_parameter("port", 8092)
            self.declare_parameter("forward_offset_deg", -90.0)
            self.declare_parameter("angle_sign", 1.0)
            self.declare_parameter("rate_hz", 5.0)
            g = lambda n: self.get_parameter(n).value  # noqa: E731
            self._lock = threading.Lock()
            self._stop_hold = False
            self._stop_hold_until = 0.0
            self._follower_armed = False
            self.slam = LiteSlam(LiteSlamConfig(forward_offset_deg=float(g("forward_offset_deg")),
                                                angle_sign=float(g("angle_sign"))))
            self.period = 1.0 / float(g("rate_hz"))
            self.stop_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.param_client = self.create_client(SetParameters, "/wall_follower/set_parameters")
            self.server = MapViewServer(str(g("host")), int(g("port")), title="Wall following + SLAM",
                                        on_stop=self.on_stop, on_reset=self.on_reset)
            self.server.start()
            self.cmd = (0.0, 0.0)
            self.cmd_t = 0.0
            self.last_t = None
            self.last_map_push = 0.0
            self.trail = []
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
            self.create_subscription(String, "/wall_follower/state", self.on_state, 10)
            self.create_timer(0.1, self._on_stop_hold_timer)
            self.get_logger().info(f"lite SLAM running; map page on port {self.server.port}")

        def _on_stop_hold_timer(self) -> None:
            with self._lock:
                active = self._stop_hold
                if active and not self._follower_armed and time.monotonic() >= self._stop_hold_until:
                    self._stop_hold = False
                    active = False
            if active:
                self.stop_pub.publish(Twist())

        def on_stop(self) -> tuple[bool, str]:
            with self._lock:
                self._stop_hold = True
                self._stop_hold_until = time.monotonic() + 2.0
            req = SetParameters.Request(parameters=[Parameter(
                name="armed",
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=False),
            )])
            ok, msg = disarm_wall_follower(
                lambda: self.stop_pub.publish(Twist()),
                self.param_client.wait_for_service,
                lambda: self.param_client.call_async(req),
            )
            if ok:
                with self._lock:
                    self._stop_hold = False
                self.get_logger().warn("STOP confirmed from web interface: wall_follower disarmed and zero /cmd_vel sent")
            else:
                self.get_logger().error(f"Web STOP failed: {msg}")
            return ok, msg

        def on_reset(self) -> None:
            with self._lock:
                self.slam.reset()
                self.trail = []
                self.last_t = None
                self.last_map_push = 0.0
            self.server.clear_map()
            self.get_logger().info("RESET requested from web interface: cleared SLAM map and trail")

        def on_cmd(self, t: Twist) -> None:
            self.cmd = (t.linear.x, t.angular.z)
            self.cmd_t = time.monotonic()

        def on_state(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            with self._lock:
                self._follower_armed = bool(data.get("armed", False))
                if not self._follower_armed:
                    self._stop_hold = False
            self.server.update_state(follower=data)

        def on_scan(self, s: LaserScan) -> None:
            now = time.monotonic()
            with self._lock:
                if self.last_t is not None and now - self.last_t < self.period:
                    return
                dt = 0.0 if self.last_t is None else min(1.0, now - self.last_t)
                self.last_t = now
                pts = scan_to_points(s.angle_min, s.angle_increment, s.ranges, self.slam.cfg)
                v, w = self.cmd if now - self.cmd_t < 0.5 else (0.0, 0.0)  # stale commands are not motion
                x, y, yaw = self.slam.update(pts, (v * dt, 0.0, w * dt))
                if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.05:
                    self.trail.append([round(x, 3), round(y, 3)])
                    self.trail = self.trail[-3000:]
                c, sn = math.cos(yaw), math.sin(yaw)
                world = [[round(x + c * px - sn * py, 3), round(y + sn * px + c * py, 3)] for px, py in pts[::2]]
                quality = "good" if self.slam.last_score > 0.5 else ("weak" if self.slam.last_score > 0.25 else "lost?")
                trail_copy = list(self.trail)
                crop = None
                if now - self.last_map_push > 1.0:
                    crop = self.slam.cropped()
                    self.last_map_push = now
            self.server.update_state(pose=[round(x, 3), round(y, 3), round(yaw, 3)], trail=trail_copy,
                                     points=world, status=f"live · scan match {quality}")
            if crop:
                w, h, ox, oy, data = crop
                self.server.update_map(w, h, self.slam.cfg.resolution, ox, oy, data)

    rclpy.init(args=args)
    node = LiteSlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.server.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

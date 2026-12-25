"""ROS 2 node: LiDAR Pong with the rover's real LiDAR.

Read-only: it subscribes to the scan topic and serves the game page. It sends
nothing to the ESP32, so the wheels, turret and LEDs never move.

    ros2 launch ugv_bringup lidar.launch.py          # in one terminal
    ros2 run ugv_pong pong                           # in another
    # then open http://127.0.0.1:8091/ (or pass -p host:=<rover-ip>)
"""
from __future__ import annotations

from pathlib import Path

from ugv_theremin.mapping import Scan
from ugv_theremin.server import ThereminServer

from .detect import PongConfig, detect

PAGE = Path(__file__).with_name("web") / "index.html"

try:
    import rclpy
    from rclpy.node import Node as _RosNode
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
except ImportError:  # allow importing the package without ROS
    rclpy = None
    _RosNode = object
    qos_profile_sensor_data = 10
    LaserScan = object


class PongNode(_RosNode):
    def __init__(self) -> None:
        super().__init__("pong")
        d = PongConfig()
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8091)
        self.declare_parameter("forward_offset_deg", d.forward_offset_deg)
        self.declare_parameter("angle_sign", d.angle_sign)
        self.declare_parameter("near_m", d.near_m)
        self.declare_parameter("far_m", d.far_m)
        self.declare_parameter("court_half_m", d.court_half_m)
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.cfg = PongConfig(
            forward_offset_deg=float(g("forward_offset_deg")),
            angle_sign=float(g("angle_sign")),
            near_m=float(g("near_m")),
            far_m=float(g("far_m")),
            court_half_m=float(g("court_half_m")),
        )
        self.server = ThereminServer(self.cfg, str(g("host")), int(g("port")), page=PAGE)
        self.server.start()
        self.create_subscription(LaserScan, str(g("scan_topic")), self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"pong page on port {self.server.port}, listening to {g('scan_topic')}")

    def on_scan(self, msg: LaserScan) -> None:
        scan = Scan(angle_min=msg.angle_min, angle_increment=msg.angle_increment, ranges=msg.ranges)
        self.server.publish(detect(scan, self.cfg))


def main(args=None) -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run the ROS 2 node")
    rclpy.init(args=args)
    node = PongNode()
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

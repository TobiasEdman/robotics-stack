"""ROS 2 node: play the theremin from the rover's real LiDAR.

Read-only: it subscribes to the scan topic and serves the page. It sends nothing
to the ESP32, so the wheels, turret and LEDs never move.

    ros2 launch ugv_bringup lidar.launch.py          # in one terminal
    ros2 run ugv_theremin theremin                   # in another
    # then open http://127.0.0.1:8090/ (or pass -p host:=<rover-ip>)
"""
from __future__ import annotations

from .mapping import ThereminConfig, play, Scan
from .server import ThereminServer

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


class ThereminNode(_RosNode):
    def __init__(self) -> None:
        super().__init__("theremin")
        defaults = ThereminConfig()
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8090)
        self.declare_parameter("forward_offset_deg", defaults.forward_offset_deg)
        self.declare_parameter("angle_sign", defaults.angle_sign)
        self.declare_parameter("near_m", defaults.near_m)
        self.declare_parameter("far_m", defaults.far_m)
        self.declare_parameter("scale", defaults.scale)
        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.cfg = ThereminConfig(
            forward_offset_deg=float(g("forward_offset_deg")),
            angle_sign=float(g("angle_sign")),
            near_m=float(g("near_m")),
            far_m=float(g("far_m")),
            scale=str(g("scale")),
        )
        self.server = ThereminServer(self.cfg, str(g("host")), int(g("port")))
        self.server.start()
        self.create_subscription(LaserScan, str(g("scan_topic")), self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f"theremin page on port {self.server.port}, listening to {g('scan_topic')}")

    def on_scan(self, msg: LaserScan) -> None:
        scan = Scan(angle_min=msg.angle_min, angle_increment=msg.angle_increment, ranges=msg.ranges)
        self.server.publish(play(scan, self.cfg))


def main(args=None) -> None:
    if rclpy is None:
        raise RuntimeError("rclpy is required to run the ROS 2 node")
    rclpy.init(args=args)
    node = ThereminNode()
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

"""ROS 2 node: show the SLAM map, the rover and its scan in a browser.

Subscribes to /map (from slam_toolbox), /scan and /wall_follower/state, and looks up
the map -> base_link transform. Open http://<rover>:8092/ to watch the map grow.
The Stop button is stop-only (zero /cmd_vel + disarm /wall_follower; never starts motion).
"""
from __future__ import annotations

import json
import math
import threading
import time


def main(args=None) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    from .mapview import MapViewServer, disarm_wall_follower

    class MapView(Node):
        def __init__(self) -> None:
            super().__init__("map_view")
            self.declare_parameter("host", "0.0.0.0")
            self.declare_parameter("port", 8092)
            self.declare_parameter("map_frame", "map")
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("forward_offset_deg", -90.0)
            self.declare_parameter("angle_sign", 1.0)
            g = lambda n: self.get_parameter(n).value  # noqa: E731
            self._lock = threading.Lock()
            self._stop_hold = False
            self._stop_hold_until = 0.0
            self._follower_armed = False
            self.map_frame, self.base_frame = str(g("map_frame")), str(g("base_frame"))
            self.offset, self.sign = float(g("forward_offset_deg")), float(g("angle_sign"))
            self.stop_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.param_client = self.create_client(SetParameters, "/wall_follower/set_parameters")
            self.server = MapViewServer(
                str(g("host")),
                int(g("port")),
                title="Wall following + SLAM",
                on_stop=self.on_stop,
                on_reset=self.on_reset,
                reset_label="Clear trail",
                reset_title="Clear trail and cached view (slam_toolbox keeps its map)",
            )
            self.server.start()
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.pose = None
            self.trail = []
            self.points = []
            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.create_subscription(String, "/wall_follower/state", self.on_state, 10)
            self.create_timer(0.2, self.on_timer)
            self.create_timer(0.1, self._on_stop_hold_timer)
            self.get_logger().info(f"map page on port {self.server.port}")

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
                self.trail = []
                self.points = []
            self.server.clear_map()
            self.get_logger().info("CLEAR TRAIL requested from web interface: cleared trail and cached map view")

        def on_map(self, m: OccupancyGrid) -> None:
            o = m.info.origin.position
            self.server.update_map(m.info.width, m.info.height, m.info.resolution, o.x, o.y, list(m.data))

        def on_scan(self, s: LaserScan) -> None:
            if self.pose is None:
                return
            x0, y0, yaw = self.pose
            pts = []
            for i in range(0, len(s.ranges), 2):
                r = s.ranges[i]
                if not math.isfinite(r) or r < 0.12 or r > 8.0:
                    continue
                a = yaw + math.radians(self.sign * (math.degrees(s.angle_min + i * s.angle_increment) - self.offset))
                pts.append([round(x0 + r * math.cos(a), 3), round(y0 + r * math.sin(a), 3)])
            with self._lock:
                self.points = pts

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

        def on_timer(self) -> None:
            # Best available frame: the SLAM map, else wheel odometry, else just the LiDAR view
            # (so the page still shows something when wall following runs without SLAM).
            t, status = None, "live"
            for frame, label in ((self.map_frame, "live"), ("odom", "no SLAM map: odometry only")):
                try:
                    t = self.tf.lookup_transform(frame, self.base_frame, Time())
                    status = label
                    break
                except TransformException:
                    continue
            if t is None:
                self.pose = (0.0, 0.0, math.pi / 2)  # rover at the centre, facing up the page
                self.server.update_state(pose=list(self.pose), trail=[], points=self.points,
                                         status="no map or odometry: LiDAR view only")
                return
            tr, q = t.transform.translation, t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.pose = (tr.x, tr.y, yaw)
            with self._lock:
                if not self.trail or math.hypot(tr.x - self.trail[-1][0], tr.y - self.trail[-1][1]) > 0.05:
                    self.trail.append([round(tr.x, 3), round(tr.y, 3)])
                    self.trail = self.trail[-3000:]
                trail_copy = list(self.trail)
                points_copy = list(self.points)
            self.server.update_state(pose=[round(tr.x, 3), round(tr.y, 3), round(yaw, 3)], trail=trail_copy,
                                     points=points_copy, status=status)

    rclpy.init(args=args)
    node = MapView()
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

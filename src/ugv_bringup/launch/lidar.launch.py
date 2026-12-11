"""D500 LiDAR on the rover: ldlidar_stl_ros2 driving it as an LDROBOT LD19.

    ros2 launch ugv_bringup lidar.launch.py [lidar_port:=/dev/ttyACM0]

hardware.launch.py includes this with lidar:=true, passing its own
lidar_port. Publishes sensor_msgs/LaserScan on /scan in base_lidar_link,
ugv_description's LiDAR frame, which robot_state_publisher joins to
base_link. The driver is not on RoboStack; it is built from source,
pinned in ugv.repos.

The settings are ldlidar_stl_ros2's own defaults for the LD19 (its
launch/ld19.launch.py): product LD19 at 230400 baud, counter-clockwise
scan, no angle crop. The scan direction
against our frame is unverified until the rover runs it.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Seen on 2026-11-05: the LiDAR is /dev/ttyACM0, a QinHeng 1a86:55d3 USB
# serial adapter (cdc_acm); the stable name is the
# /dev/serial/by-id/usb-1a86_USB_Single_Serial_* link.
DEFAULT_PORT = "/dev/ttyACM0"

LIDAR_PARAMETERS = {
    "product_name": "LDLiDAR_LD19",
    "topic_name": "scan",
    "frame_id": "base_lidar_link",
    "port_baudrate": 230400,
    "laser_scan_dir": True,
    "enable_angle_crop_func": False,
    "angle_crop_min": 135.0,
    "angle_crop_max": 225.0,
}


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "lidar_port",
            default_value=DEFAULT_PORT,
            description="Serial device of the D500 LiDAR (230400 baud).",
        ),
        Node(
            package="ldlidar_stl_ros2",
            executable="ldlidar_stl_ros2_node",
            name="ldlidar",
            output="screen",
            parameters=[LIDAR_PARAMETERS, {"port_name": LaunchConfiguration("lidar_port")}],
        ),
    ])

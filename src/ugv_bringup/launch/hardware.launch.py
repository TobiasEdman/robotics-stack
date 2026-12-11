"""Hardware bringup — ugv_driver_node bound to the Jetson UART /dev/ttyTHS1.

Use this on the Jetson with the rover wired up (wheels off the ground
for the first runs):
    ros2 launch ugv_bringup hardware.launch.py

Override the serial port when the rover's ESP32 sits on another node:
    ros2 launch ugv_bringup hardware.launch.py serial_port:=/dev/ttyTHS0

The driver's calibration (ugv_calibrate params) comes from
calibration_file, by default ugv_bringup's config/calibration.yaml, which
holds none yet; with it, the driver publishes Imu and Odometry:
    ros2 launch ugv_bringup hardware.launch.py calibration_file:=$HOME/calibration.yaml

robot_state_publisher always runs with ugv_description's URDF, so the
fixed sensor frames join base_link. The D500 LiDAR and the OAK-D Lite
start only when asked, until they have run on the rover:
    ros2 launch ugv_bringup hardware.launch.py lidar:=true camera:=true

ugv_lights' lights_node owns the lamps and shows signals on them, among
them moving and low battery by itself; its code signal flashes rover_id
for other rovers:
    ros2 launch ugv_bringup hardware.launch.py rover_id:=2
Without it, the driver's ~/lights takes raw levels as before:
    ros2 launch ugv_bringup hardware.launch.py lights:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# The ESP32 lower computer is on the 40-pin header UART (pins 8/10).
# NVIDIA staff on the Jetson forums: that UART is ttyTHS1 on JetPack 6
# (ttyTHS0 on JetPack 5), and the numbering is dynamic. Waveshare's ROS
# driver also uses ttyTHS1 on a Jetson. Waveshare's host app app.py and
# its wiki use ttyTHS0 on the Orin Nano, so the rover may differ:
# scripts/rover/inventory.sh lists the ttyTHS nodes that exist and which
# one app.py holds.
DEFAULT_SERIAL_PORT = "/dev/ttyTHS1"
# As lidar.launch.py's default (a test keeps them equal); the LiDAR was
# /dev/ttyACM0 on 2026-11-05.
DEFAULT_LIDAR_PORT = "/dev/ttyACM0"


def generate_launch_description():
    pkg_bringup = FindPackageShare("ugv_bringup")
    params_file = PathJoinSubstitution([pkg_bringup, "config", "ugv_params.yaml"])
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("ugv_description"), "urdf", "ugv_rover.urdf.xacro"])

    serial_port = LaunchConfiguration("serial_port")

    driver = Node(
        package="ugv_driver",
        executable="ugv_driver_node",
        name="ugv_driver",
        output="screen",
        parameters=[
            params_file,
            LaunchConfiguration("calibration_file"),
            {"serial_port": serial_port},
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_file]), value_type=str)}],
    )

    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_bringup, "launch", "lidar.launch.py"])),
        launch_arguments={"lidar_port": LaunchConfiguration("lidar_port")}.items(),
        condition=IfCondition(LaunchConfiguration("lidar")),
    )

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_bringup, "launch", "camera.launch.py"])),
        condition=IfCondition(LaunchConfiguration("camera")),
    )

    lights = Node(
        package="ugv_lights",
        executable="lights_node",
        name="ugv_lights",
        output="screen",
        parameters=[{"rover_id": ParameterValue(LaunchConfiguration("rover_id"), value_type=int)}],
        condition=IfCondition(LaunchConfiguration("lights")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "serial_port",
            default_value=DEFAULT_SERIAL_PORT,
            description=(
                "UART device the ESP32 lower computer sits on. Jetson header "
                "UART on JetPack 6; Waveshare's app.py uses /dev/ttyTHS0."
            ),
        ),
        DeclareLaunchArgument(
            "calibration_file",
            default_value=PathJoinSubstitution([pkg_bringup, "config", "calibration.yaml"]),
            description="ugv_driver parameter file from `ugv_calibrate params`.",
        ),
        DeclareLaunchArgument(
            "lidar", default_value="false",
            description="Start the D500 LiDAR (lidar.launch.py).",
        ),
        DeclareLaunchArgument(
            "lidar_port", default_value=DEFAULT_LIDAR_PORT,
            description="Serial device of the D500 LiDAR.",
        ),
        DeclareLaunchArgument(
            "camera", default_value="false",
            description="Start the OAK-D Lite (camera.launch.py).",
        ),
        DeclareLaunchArgument(
            "lights", default_value="true",
            description="Start ugv_lights, which owns the lamps (false: raw ~/lights only).",
        ),
        DeclareLaunchArgument(
            "rover_id", default_value="0",
            description="The number ugv_lights' code signal flashes for other rovers.",
        ),
        driver,
        robot_state_publisher,
        lidar,
        camera,
        lights,
    ])

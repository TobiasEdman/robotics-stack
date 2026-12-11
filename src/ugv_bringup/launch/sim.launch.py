"""Sim bringup — Gazebo + mock ESP32 + ugv_driver_node bound to TCP.

Composes ugv_sim/sim.launch.py (which starts Gazebo, spawns the
robot, runs the bridge, and runs mock_esp32) with ugv_driver_node
configured to talk to socket://localhost:<port> instead of
/dev/serial0.

Same /cmd_vel pipeline — kinematics, saturation, deadman, gimbal
JointState handling — runs whether you launch this or hardware.launch.py.

The mock ESP32 sends T=1001 feedback made from Gazebo, and the driver
loads calibration_file, by default ugv_bringup's config/sim_calibration.yaml:
the mock's own scales. So the driver publishes ~/imu, ~/odom and
odom -> base_link as on a calibrated rover. To check ugv_calibrate in sim,
launch with bursts:=false, so the recorded stamps advance (the mock's
docstring says why), and compare what it derives with that file.

Usage:
    ros2 launch ugv_bringup sim.launch.py
    ros2 topic pub /cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}}'
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_bringup = FindPackageShare("ugv_bringup")
    pkg_ugv_sim = FindPackageShare("ugv_sim")
    params_file = PathJoinSubstitution([pkg_bringup, "config", "ugv_params.yaml"])

    listen_port = LaunchConfiguration("listen_port")
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    spawn_x = LaunchConfiguration("x")
    spawn_y = LaunchConfiguration("y")
    spawn_yaw = LaunchConfiguration("yaw")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ugv_sim, "launch", "sim.launch.py"])
        ),
        launch_arguments={
            "world": world,
            "listen_port": listen_port,
            "headless": headless,
            "x": spawn_x,
            "y": spawn_y,
            "yaw": spawn_yaw,
            "bursts": LaunchConfiguration("bursts"),
        }.items(),
    )

    serial_url = PythonExpression(["'socket://127.0.0.1:' + '", listen_port, "'"])

    driver = Node(
        package="ugv_driver",
        executable="ugv_driver_node",
        name="ugv_driver",
        output="screen",
        parameters=[
            params_file,
            LaunchConfiguration("calibration_file"),
            {
                "serial_port": serial_url,
                "use_sim_time": True,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="empty.sdf",
            description="SDF world file in ugv_sim/worlds/.",
        ),
        DeclareLaunchArgument(
            "listen_port",
            default_value="9000",
            description="TCP port shared by mock_esp32 (server) and "
            "ugv_driver_node (client).",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo server-only when true (CI / Docker / macOS). "
            "Forwarded all the way down to ros_gz_sim.",
        ),
        DeclareLaunchArgument(
            "x", default_value="0.0",
            description="Spawn x [m] in the world's frame. "
            "(empty.sdf: the default 0,0 is open ground.)",
        ),
        DeclareLaunchArgument(
            "y", default_value="0.0",
            description="Spawn y [m] in the world's frame.",
        ),
        DeclareLaunchArgument(
            "yaw", default_value="0.0",
            description="Spawn yaw [rad].",
        ),
        DeclareLaunchArgument(
            "calibration_file",
            default_value=PathJoinSubstitution([pkg_bringup, "config", "sim_calibration.yaml"]),
            description="ugv_driver parameter file; by default the mock ESP32's scales.",
        ),
        DeclareLaunchArgument(
            "bursts", default_value="true",
            description="Send the mock ESP32's feedback in UART-style bursts; "
            "false to record for ugv_calibrate.",
        ),
        sim,
        driver,
    ])

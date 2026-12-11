"""Top-level Gazebo Harmonic simulation launch.

Composes:
  1. gz_sim.launch.py   — start Gazebo with the empty world
  2. spawn_robot.launch.py  — robot_state_publisher + spawn + controllers
  3. ros_gz_bridge   — wire /clock, /imu, /scan (config/bridge.yaml)
  4. mock_esp32      — TCP server on localhost:9000; sends T=1001
     feedback from /joint_states and /imu, in bursts unless bursts:=false

After this is up, ugv_driver_node (started separately by
ugv_bringup/sim.launch.py) connects to socket://localhost:9000 and
the same /cmd_vel pipeline used on hardware drives the simulated
rover.

Follows the top-level structure of clearpath_simulator's
simulation.launch.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_ugv_sim = FindPackageShare("ugv_sim")

    world = LaunchConfiguration("world")
    listen_port = LaunchConfiguration("listen_port")
    headless = LaunchConfiguration("headless")
    spawn_x = LaunchConfiguration("x")
    spawn_y = LaunchConfiguration("y")
    spawn_yaw = LaunchConfiguration("yaw")
    bursts = LaunchConfiguration("bursts")

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ugv_sim, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"world": world, "headless": headless}.items(),
    )

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ugv_sim, "launch", "spawn_robot.launch.py"])
        ),
        launch_arguments={"x": spawn_x, "y": spawn_y, "yaw": spawn_yaw}.items(),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{
            "config_file": PathJoinSubstitution(
                [pkg_ugv_sim, "config", "bridge.yaml"]
            ),
        }],
        output="screen",
    )

    mock_esp32 = Node(
        package="ugv_sim",
        executable="mock_esp32",
        parameters=[{
            "listen_host": "127.0.0.1",
            "listen_port": listen_port,
            "track_width": 0.172,
            "bursts": bursts,
        }],
        output="screen",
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
            description="TCP port mock_esp32 listens on.",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo server-only when true. Forwarded to gz_sim.launch.py.",
        ),
        DeclareLaunchArgument(
            "x", default_value="0.0",
            description="Spawn x [m] in the world's frame.",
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
            "bursts", default_value="true",
            description="Send mock_esp32's feedback in UART-style bursts; "
            "false for a steady 20 Hz.",
        ),
        gz_sim,
        spawn,
        bridge,
        mock_esp32,
    ])

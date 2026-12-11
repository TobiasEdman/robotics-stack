"""Spawn the UGV Rover model into a running Gazebo Harmonic and start
robot_state_publisher + the ros2_control controllers.

Follows the structure of clearpath_simulator's
clearpath_gz/launch/robot_spawn.launch.py, parametrised on our xacro
and our diff_drive_controller.yaml.

Sequence:
1. Read ugv_description's sim xacro (URDF + Gazebo + ros2_control tags).
2. Run robot_state_publisher with the resulting robot_description.
3. Spawn the model in Gazebo via ros_gz_sim/create -topic robot_description.
4. Spawn the controller_manager (gz_ros2_control loads it via the
   <plugin> tag inside the URDF, so we only need to spawn the
   controllers themselves with `ros2 control load_controller --set-state`
   equivalents — handled here by spawner Nodes).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_description = FindPackageShare("ugv_description")

    robot_name = LaunchConfiguration("robot_name")
    spawn_x = LaunchConfiguration("x")
    spawn_y = LaunchConfiguration("y")
    spawn_z = LaunchConfiguration("z")
    spawn_yaw = LaunchConfiguration("yaw")

    xacro_path = PathJoinSubstitution(
        [pkg_description, "urdf", "ugv_rover.sim.urdf.xacro"]
    )

    robot_description = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_path]),
            value_type=str,
        )
    }

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description, {"use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", robot_name,
            "-topic", "robot_description",
            "-x", spawn_x, "-y", spawn_y, "-z", spawn_z,
            "-Y", spawn_yaw,
        ],
        output="screen",
    )

    # Controller spawners — gz_ros2_control loads the controller_manager
    # via the <plugin> tag in ugv_rover.gazebo.xacro; these spawners
    # just bring the individual controllers from "unconfigured" to
    # "active". Order matters: joint_state_broadcaster first, others
    # after.
    # Software-rendered CI can briefly stall the Gazebo control loop while
    # worlds load. Give controller-manager calls enough time to cross that
    # startup window instead of relying on the spawner's 5 s defaults.
    spawner_timeouts = [
        "--controller-manager-timeout", "30",
        "--switch-timeout", "30",
        "--service-call-timeout", "30",
    ]

    spawn_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", *spawner_timeouts],
        output="screen",
    )

    spawn_diff_drive = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", *spawner_timeouts],
        output="screen",
    )

    spawn_gimbal = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gimbal_controller", *spawner_timeouts],
        output="screen",
    )

    # Sequence the spawners: joint_state_broadcaster must be active
    # before the command controllers come up.
    after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=spawn_jsb, on_exit=[spawn_diff_drive, spawn_gimbal])
    )

    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="ugv_rover"),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.10"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        robot_state_publisher,
        spawn,
        spawn_jsb,
        after_jsb,
    ])

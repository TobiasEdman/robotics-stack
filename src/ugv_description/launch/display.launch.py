"""RViz display launch — visualises the URDF without Gazebo.

Runs:
  - robot_state_publisher  (consumes /robot_description from xacro)
  - joint_state_publisher_gui  (sliders for the gimbal joints)
  - rviz2  (loads ugv_rover.rviz)

Usage:
    ros2 launch ugv_description display.launch.py

Hardware-free; lets you eyeball the URDF before any Gazebo work.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("ugv_description")
    xacro_path = PathJoinSubstitution([pkg, "urdf", "ugv_rover.urdf.xacro"])
    rviz_config = PathJoinSubstitution([pkg, "rviz", "ugv_rover.rviz"])

    use_gui = LaunchConfiguration("use_gui")

    robot_description = {
        "robot_description": ParameterValue(
            Command([FindExecutable(name="xacro"), " ", xacro_path]),
            value_type=str,
        )
    }

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_gui",
            default_value="true",
            description="Run joint_state_publisher_gui (sliders) when true.",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[robot_description],
            output="screen",
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            condition=None,  # always start; toggle via use_gui not yet wired
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            output="screen",
        ),
    ])

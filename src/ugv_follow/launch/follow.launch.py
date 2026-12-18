"""Person-following demo: wheels + pan-tilt turret + offline voice override.

Start the LiDAR first (it publishes /scan); do NOT start hardware.launch.py, ugv_turret or
app.py, because ugv_follow owns /dev/ttyTHS1:

    ros2 launch ugv_bringup lidar.launch.py
    ros2 launch ugv_follow follow.launch.py                  # starts DISARMED
    ros2 param set /person_follower armed true               # GO (human watching!)
    # say: "follow me", "stop", "forward", "left", "right", "faster", "slower", "disarm"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("follow_speed", default_value="0.60", description="speed cap while following (m/s, max 0.80)"),
        DeclareLaunchArgument("follow_dist_m", default_value="1.20"),
        DeclareLaunchArgument("wheels_enabled", default_value="true", description="false = turret-only (no wheel commands)"),
        DeclareLaunchArgument("web_drive", default_value="false", description="enable web motion/arm buttons (Stop buttons always enabled)"),
        DeclareLaunchArgument("detector", default_value="auto", description="auto, yolox, yunet, face, hog"),
        DeclareLaunchArgument("voice", default_value="true", description="start the Vosk voice node"),
        DeclareLaunchArgument("speak", default_value="true", description="speak one-word acknowledgements"),
        DeclareLaunchArgument("port", default_value="8093"),
        Node(
            package="ugv_follow",
            executable="person_follower",
            name="person_follower",
            output="screen",
            parameters=[{
                "armed": False,
                "follow_speed": LaunchConfiguration("follow_speed"),
                "follow_dist_m": LaunchConfiguration("follow_dist_m"),
                "wheels_enabled": LaunchConfiguration("wheels_enabled"),
                "web_drive": LaunchConfiguration("web_drive"),
                "voice_expected": LaunchConfiguration("voice"),
                "detector": LaunchConfiguration("detector"),
                "port": LaunchConfiguration("port"),
            }],
        ),
        Node(
            package="ugv_follow",
            executable="voice_node",
            name="voice_node",
            output="screen",
            parameters=[{"speak": LaunchConfiguration("speak")}],
            condition=IfCondition(LaunchConfiguration("voice")),
        ),
    ])

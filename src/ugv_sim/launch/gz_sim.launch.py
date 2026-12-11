"""Start Gazebo Harmonic with the empty world.

Follows the structure of clearpath_simulator's
clearpath_gz/launch/gz_sim.launch.py: delegates to ros_gz_sim's
gz_sim.launch.py with our world path. Kept
small so sim.launch.py can compose this + spawn + bridge cleanly.

Args:
    world: SDF world file under worlds/. Default: empty.sdf
    headless: when 'true', start Gazebo with -s (server only).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_ugv_sim = FindPackageShare("ugv_sim")
    pkg_ros_gz_sim = FindPackageShare("ros_gz_sim")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")

    world_path = PathJoinSubstitution([pkg_ugv_sim, "worlds", world])

    # ros_gz_sim's gz_sim.launch.py inspects the FIRST token of gz_args:
    # if it parses as an SDF file path, headless mode is "-s" prepended.
    # We branch via IfCondition / UnlessCondition rather than try to
    # smuggle a substitution into a list joined string — both forms
    # below pass `gz_args` to the upstream launch unchanged in shape.

    gz_sim_headed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz_sim, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": [world_path, " -r"],
            "gz_version": "8",
        }.items(),
        condition=UnlessCondition(headless),
    )

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_ros_gz_sim, "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={
            "gz_args": [world_path, " -r -s --headless-rendering"],
            "gz_version": "8",
        }.items(),
        condition=IfCondition(headless),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="empty.sdf",
            description="SDF world file in ugv_sim/worlds/.",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo server-only with EGL headless rendering "
            "when true. Required for CI smoke tests and the macOS Docker "
            "recipe (see docs/sim/docker-setup.md).",
        ),
        gz_sim_headed,
        gz_sim_headless,
    ])

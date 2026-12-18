"""Wall following + SLAM demo.

Start the robot side first (in Gazebo: ugv_sim's launch; on the rover:
ugv_bringup hardware.launch.py and lidar.launch.py). Then:

    ros2 launch ugv_slamdemo demo.launch.py                 # rover
    ros2 launch ugv_slamdemo demo.launch.py use_sim_time:=true   # Gazebo

This starts slam_toolbox, the map page (port 8092) and the wall follower, which
stays DISARMED until: ros2 param set /wall_follower armed true
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("ugv_slamdemo")
    sim_time = LaunchConfiguration("use_sim_time")
    common = {"use_sim_time": sim_time}
    # slam_toolbox's own launch file: on Jazzy the node is a lifecycle node, and this file
    # configures and activates it (autostart), so /map is actually published. If
    # slam_toolbox is not installed, the rest of the demo still starts.
    slam_on = LaunchConfiguration("slam")
    backend = LaunchConfiguration("slam_backend")
    use_toolbox = IfCondition(PythonExpression(["'", slam_on, "' == 'true' and '", backend, "' == 'toolbox'"]))
    use_lite = IfCondition(PythonExpression(["'", slam_on, "' == 'true' and '", backend, "' == 'lite'"]))
    mapview_on = IfCondition(PythonExpression(["'", LaunchConfiguration("mapview"), "' == 'true' and not ('",
                                               slam_on, "' == 'true' and '", backend, "' == 'lite')"]))
    has_toolbox = True
    try:
        slam_launch = os.path.join(get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")
        slam = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={
                "slam_params_file": os.path.join(share, "config", "slam_toolbox.yaml"),
                "use_sim_time": sim_time,
                "autostart": "true",
            }.items(),
            condition=use_toolbox,
        )
    except PackageNotFoundError:
        has_toolbox = False
        slam = LogInfo(msg="slam_toolbox is not installed: using the lightweight SLAM (lite_slam)",
                       condition=IfCondition(slam_on))
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("slam", default_value="true", description="run SLAM at all"),
        DeclareLaunchArgument("slam_backend", default_value="toolbox" if has_toolbox else "lite",
                              description="toolbox (slam_toolbox, needs odometry) or lite (scan matching only)"),
        DeclareLaunchArgument("wallfollow", default_value="true", description="start the (disarmed) wall follower"),
        DeclareLaunchArgument("mapview", default_value="true", description="start the map web page on port 8092"),
        DeclareLaunchArgument("side", default_value="right", description="wall to follow: right or left"),
        slam,
        Node(
            package="ugv_slamdemo", executable="lite_slam", name="lite_slam", output="screen",
            parameters=[common], condition=use_lite,  # serves the map page; Stop button publishes zero /cmd_vel and disarms wall_follower
        ),
        Node(
            package="ugv_slamdemo", executable="map_view", name="map_view", output="screen",
            parameters=[common], condition=mapview_on,  # Stop button publishes zero /cmd_vel and disarms wall_follower
        ),
        Node(
            package="ugv_slamdemo", executable="wall_follower", name="wall_follower", output="screen",
            parameters=[common, {"side": LaunchConfiguration("side"), "armed": False}],
            condition=IfCondition(LaunchConfiguration("wallfollow")),
        ),
    ])

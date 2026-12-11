"""OAK-D Lite on the rover's pan-tilt: depthai_ros_driver's camera launch.

    ros2 launch ugv_bringup camera.launch.py

hardware.launch.py includes this with camera:=true. It runs
depthai_ros_driver's own camera.launch.py (2.12.2, the binary package
ros-jazzy-depthai-ros-driver) for the OAK-D-LITE model, with the
camera's frames under ugv_description's 3d_camera_link, and our
config/oak_d_lite.yaml instead of the driver's parameters, which run a
MobileNet detector on the camera by default.

The namespace keeps depthai's own robot_state_publisher, which publishes
the camera's URDF, off the rover's /robot_description: its topics are
/camera/oak/... and its description /camera/robot_description.
3d_camera_link hangs off the pan-tilt, whose joints have no states yet, so
until the driver publishes the gimbal's, TF does not reach base_link from
the camera.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

CAMERA_ARGUMENTS = {
    "name": "oak",
    "namespace": "camera",
    "camera_model": "OAK-D-LITE",
    "parent_frame": "3d_camera_link",
}


def generate_launch_description():
    depthai = PathJoinSubstitution(
        [FindPackageShare("depthai_ros_driver"), "launch", "camera.launch.py"])
    params_file = PathJoinSubstitution(
        [FindPackageShare("ugv_bringup"), "config", "oak_d_lite.yaml"])
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(depthai),
            launch_arguments={**CAMERA_ARGUMENTS, "params_file": params_file}.items(),
        ),
    ])

"""Launch the pan-tilt turret person tracker (starts DISARMED; zero wheel motion).

Talks directly to the ESP32 on /dev/ttyTHS1 using T=133 (absolute angle in degrees)
and T=132 (LED PWM) — do NOT run ugv_bringup hardware.launch.py (ugv_driver) or
Waveshare's app.py at the same time (Linux serial ports are not locked by default,
and ugv_driver's gimbal topic uses T=141 joystick mode).

    ros2 launch ugv_turret turret.launch.py
    # open http://<rover>:8093/
    ros2 param set /turret_tracker armed true   # GO (human watching! Tilts up to home_tilt_deg=40°)
    ros2 param set /turret_tracker armed false  # STOP (disarms, parks at (0°, 0°), LED off)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8093", description="Web UI port"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyTHS1", description="ESP32 UART device"),
        DeclareLaunchArgument("baud_rate", default_value="115200", description="ESP32 UART baud rate"),
        DeclareLaunchArgument("gimbal_acc", default_value="10", description="T=133 servo acceleration (1..100)"),
        DeclareLaunchArgument(
            "send_module_init",
            default_value="false",
            description="Send persistent T=900 module=2 flash write on first arm (not needed for T=133)",
        ),
        DeclareLaunchArgument("camera_device", default_value="/dev/video0", description="V4L2 camera device"),
        DeclareLaunchArgument("detector", default_value="auto", description="auto, yunet, mobilenet, face, or hog"),
        DeclareLaunchArgument("pan_min_deg", default_value="-90.0"),
        DeclareLaunchArgument("pan_max_deg", default_value="90.0"),
        DeclareLaunchArgument("tilt_min_deg", default_value="-20.0"),
        DeclareLaunchArgument("tilt_max_deg", default_value="45.0", description="Max upward tilt (deg); opt-in >45 after checking cable slack"),
        DeclareLaunchArgument("home_tilt_deg", default_value="40.0", description="Default upward idle/search tilt (deg)"),
        DeclareLaunchArgument("max_frame_age_sec", default_value="0.5", description="Max camera frame age before treating feed as stalled"),
        Node(
            package="ugv_turret",
            executable="turret_tracker",
            name="turret_tracker",
            output="screen",
            parameters=[{
                "armed": False,
                "port": LaunchConfiguration("port"),
                "serial_port": LaunchConfiguration("serial_port"),
                "baud_rate": LaunchConfiguration("baud_rate"),
                "gimbal_acc": LaunchConfiguration("gimbal_acc"),
                "send_module_init": LaunchConfiguration("send_module_init"),
                "camera_device": LaunchConfiguration("camera_device"),
                "detector": LaunchConfiguration("detector"),
                "pan_min_deg": LaunchConfiguration("pan_min_deg"),
                "pan_max_deg": LaunchConfiguration("pan_max_deg"),
                "tilt_min_deg": LaunchConfiguration("tilt_min_deg"),
                "tilt_max_deg": LaunchConfiguration("tilt_max_deg"),
                "home_tilt_deg": LaunchConfiguration("home_tilt_deg"),
                "max_frame_age_sec": LaunchConfiguration("max_frame_age_sec"),
            }],
        ),
    ])

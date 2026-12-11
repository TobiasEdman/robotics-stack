^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_bringup
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-11)
------------------
* Initial public release.
* ``hardware.launch.py`` runs ``ugv_driver`` on the Jetson header UART (``serial_port``, default ``/dev/ttyTHS1``) with its calibration from ``calibration_file``, ``robot_state_publisher`` with ``ugv_description``'s URDF, and ``ugv_lights``' ``lights_node`` (``lights:=false`` leaves it out; ``rover_id`` sets the number its code signal flashes). The sensors start with ``lidar:=true`` and ``camera:=true``.
* ``sim.launch.py`` runs ``ugv_sim``'s Gazebo Harmonic simulation with ``ugv_driver`` connected to the mock ESP32 over TCP, loading ``config/sim_calibration.yaml``, the mock's own scales, so the driver publishes Imu, odometry and ``odom -> base_link`` as on a calibrated rover. ``world``, ``x``/``y``/``yaw``, ``headless`` and ``bursts`` are passed through.
* ``lidar.launch.py`` runs the D500 LiDAR through ``ldlidar_stl_ros2`` (pinned in ``ugv.repos``) as an LDROBOT LD19 at 230400 baud, publishing ``/scan`` in ``base_lidar_link``.
* ``camera.launch.py`` runs the OAK-D Lite through ``depthai_ros_driver`` under ``3d_camera_link`` in the ``camera`` namespace, with RGBD and IMU and without the driver's default on-camera detector.

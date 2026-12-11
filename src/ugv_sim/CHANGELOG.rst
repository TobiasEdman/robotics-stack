^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_sim
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.3.0 (2026-12-11)
------------------
* Initial public release.
* ``sim.launch.py`` starts Gazebo Harmonic with a world from ``worlds/`` (default ``empty.sdf``), spawns the rover with its ros2_control drive and pan-tilt controllers, and bridges ``/clock``, ``/imu``, ``/scan`` and ``/ground_truth/odom`` to ROS.
* ``mock_esp32`` stands in for the rover's ESP32 over TCP: it turns the driver's T=1 and T=141 commands into controller commands, and streams T=1001 feedback at about 20 Hz made from the driven wheel joints and the simulated IMU, with whole encoder counts, gyro bias and noise, timing jitter and UART-style bursts (``bursts:=false`` sends at a steady rate). Every scale, noise and timing setting is a parameter.
* ``diff_drive_controller`` leaves ``odom -> base_link`` to ``ugv_driver``, as on the rover; ``/diff_drive_controller/odom`` remains.

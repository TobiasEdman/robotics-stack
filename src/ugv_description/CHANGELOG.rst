^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.0 (2026-12-11)
------------------
* Initial public release.
* URDF/xacro description of the Waveshare UGV Rover PT: a six-wheel skid-steer chassis (four driven wheels, two idlers), the 360° pan-tilt with its camera frames, and the LiDAR and IMU frames, with link names following Waveshare's ``ugv_ws`` convention. Geometry is primitives only.
* Link masses sum to the kit's 2755.5 g from Waveshare's product page; each mass is sourced or marked as an estimate.
* ``ugv_rover.sim.urdf.xacro`` adds ros2_control, the simulated IMU and LiDAR, and gz-sim's ``OdometryPublisher``, which publishes the rover's true pose on ``/ground_truth/odom``.
* ``display.launch.py`` shows the model in RViz without Gazebo.

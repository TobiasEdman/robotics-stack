^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.1 (2026-12-11)
------------------
* Initial public release.
* ``ugv_driver_node`` talks to the rover's ESP32 lower computer in JSON over UART (115200 baud), or over a ``socket://`` URL in simulation: ``/cmd_vel`` becomes T=1 wheel speeds, ``~/gimbal/cmd`` T=141 pan-tilt, ``~/lights`` T=132 lamp PWM and ``~/oled`` T=3 text.
* The serial link opens on a background thread and reopens with backoff after a failure, within ``connect_timeout_sec``. Commands sent while no link is open are dropped, never queued; invalid feedback lines are discarded.
* The pack voltage is published on ``~/battery`` with a low-voltage warning, and every T=1001 feedback message's numeric fields unchanged on ``~/feedback/raw``.
* Once calibrated, the driver publishes ``sensor_msgs/Imu`` on ``~/imu`` and wheel odometry on ``~/odom``, and broadcasts ``odom -> base_link`` (``publish_odom_tf``). The gyro bias is estimated while the encoders show the rover standing.
* ``ugv_calibrate`` records ``~/feedback/raw`` and derives the feedback's scales from a straight drive over a measured distance, a turn in place by a measured angle and a slow full turn (magnetometer); ``params`` writes the results as a driver parameter file.
* On shutdown the driver turns both lamps off before it closes the link.

^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_pong
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-28)
------------------
* Initial release of the read-only LiDAR Pong demo (Apache-2.0).
* Subscribes to ``/scan``, detects person-sized clusters on each side of the rover, and serves the browser game on ``127.0.0.1:8091`` by default via ``ugv_theremin.server.ThereminServer``, with a ROS-free laptop simulator.

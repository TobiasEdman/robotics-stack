^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_theremin
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-28)
------------------
* Initial release of the read-only LiDAR theremin demo (Apache-2.0).
* Subscribes to ``/scan`` and serves a browser-based Web Audio theremin on ``127.0.0.1:8090`` by default, with a bounded HTTP server (request timeout and connection cap) and a ROS-free laptop simulator.
* Accepts integer and float parameter overrides via dynamic typing, handles ``ExternalShutdownException`` cleanly on SIGTERM, and documents SSH port-forwarding and the simulation ``forward_offset_deg:=0.0`` override.

^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_pong
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-28)
------------------
* Initial release of the read-only LiDAR Pong demo (Apache-2.0).
* Subscribes to ``/scan``, detects person-sized clusters on each side of the rover (ignoring stray single returns and wide walls), and serves the browser game on ``127.0.0.1:8091`` by default via ``ugv_theremin.server.ThereminServer``.
* Accepts integer and float parameter overrides via dynamic typing, handles ``ExternalShutdownException`` cleanly on SIGTERM, clears the post-match reset timer in ``newGame()``, sub-steps ball physics against tunneling, and documents SSH port-forwarding and the simulation ``forward_offset_deg:=0.0`` override.

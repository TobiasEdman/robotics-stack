^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ugv_lights
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-11)
------------------
* Initial public release.
* ``lights_node`` owns the rover's two lamps, ``base`` and ``head``, and shows named signals on them: other nodes ask for a signal on ``~/signal`` or with ``ugv_lights.client.LightsClient`` and end it on ``~/clear``. Each lamp shows the active signal with the highest priority; ``~/active`` says which.
* ``config/signals.yaml`` defines the signals with their lamps, patterns (``steady``, ``blink``, ``flash``, ``pulse``, ``sequence`` or ``code``), brightness, priority and hold time. The table and the parameters are checked at start-up.
* The node signals ``moving`` from ``/cmd_vel`` and ``low_battery`` from ``/ugv_driver/battery`` by itself, and turns the lamps off on SIGINT or SIGTERM.
* ``lightcode`` is a pulse-width coded, self-timed light code with a CRC-4, flashed by one rover and read from another's camera; ``Slicer`` and ``Decoder`` read a lamp's brightness over time. It is tested against a simulated camera.

# ugv_pong: LiDAR Pong

Two players stand beside the rover, one on each side, 0.3 to 2.5 m away. Walking
forward or back moves your paddle up or down. Step out of the zone and the computer
takes over your side; with nobody there the computer plays both sides.

The game runs in the browser that opens the page, with sound. **Read-only:** the node
only listens to `/scan`; it sends nothing to the ESP32, so nothing on the rover moves.
It reuses the scan handling, simulator and web server from `ugv_theremin`.

## Play without the rover (any laptop, no ROS, Python 3.9+, no packages)

```bash
cd src/ugv_pong
PYTHONPATH=../ugv_theremin python3 -m ugv_pong.sim      # then open http://127.0.0.1:8091/
```

Press **New game** (this also turns the sound on). Drag the players in the small radar
view, or use W/S for the left player and the arrow keys for the right one.

## Play on the rover

```bash
colcon build --packages-select ugv_theremin ugv_pong && source install/setup.bash
ros2 launch ugv_bringup lidar.launch.py           # terminal 1
ros2 run ugv_pong pong                            # terminal 2
# open http://127.0.0.1:8091/ (or pass --ros-args -p host:=<rover-ip>)
```

Parameters (`--ros-args -p name:=value`): `scan_topic` (`/scan`), `host` (`127.0.0.1`),
`port` (`8091`), `forward_offset_deg` (`-90`), `angle_sign` (`1`), `near_m` (`0.30`),
`far_m` (`2.50`), `court_half_m` (`1.0`: how far forward or back moves the paddle to
the end). Same first-run check as the theremin: a person on the rover's left must
show up in the green zone.

## Tests

```bash
cd src/ugv_pong && python3 -m pytest test
```

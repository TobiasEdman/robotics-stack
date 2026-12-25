# ugv_theremin: LiDAR theremin

Play notes by moving your hands around the rover. The right side of the rover is the
pitch antenna (closer is higher); the left side is the volume loop (closer is quieter).
Notes snap to a minor pentatonic scale by default, so it always sounds fine.

Sound is played by the browser that opens the page, so it works whether or not the
rover has a speaker. **Read-only:** the node only listens to `/scan`; it sends nothing
to the ESP32, so the wheels, turret and LEDs never move.

## Play without the rover (any laptop, no ROS, Python 3.9+, no packages)

```bash
cd src/ugv_theremin
python3 -m ugv_theremin.sim          # then open http://127.0.0.1:8090/
```

Press **Start sound**, then drag the two hands.

## Play on the rover

```bash
colcon build --packages-select ugv_theremin && source install/setup.bash
ros2 launch ugv_bringup lidar.launch.py           # terminal 1
ros2 run ugv_theremin theremin                    # terminal 2
# open http://127.0.0.1:8090/ (or pass --ros-args -p host:=<rover-ip>)
```

Parameters (`--ros-args -p name:=value`): `scan_topic` (`/scan`), `host` (`127.0.0.1`),
`port` (`8090`), `forward_offset_deg` (`-90`, the LiDAR angle that points forward, from
the rover README), `angle_sign` (`1`; use `-1` if left and right come out swapped),
`near_m` (`0.10`, closer returns are ignored because the rear mast reads 2.7-6.5 cm),
`far_m` (`0.60`), `scale` (`minor_pentatonic`, `major_pentatonic`, `major`,
`chromatic` or `none`).

**First run on the rover:** check that a hand held to the rover's right shows up in the
blue zone on the page. If it shows up elsewhere, adjust `forward_offset_deg` or
`angle_sign`.

## Tests

```bash
cd src/ugv_theremin && python3 -m pytest test
```

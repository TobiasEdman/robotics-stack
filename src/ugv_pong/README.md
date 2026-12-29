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
# On your laptop (recommended — keeps the server bound to loopback):
ssh -L 8091:127.0.0.1:8091 <user>@<rover>
# then open http://127.0.0.1:8091/
```

To bind directly to a network interface instead of SSH forwarding, pass
`--ros-args -p host:=<rover-ip>`. **Note:** that serves the game page and `/events`
(live scan points within 3 m and detected players) **without a login** to everyone
on that network. The server caps concurrent connections at **16** (`503` above
that), so anyone on the network can fill them when `host` is set. The server
also checks the HTTP `Host` header, so open the page with the same address you
passed as `host` (`127.0.0.1`, `localhost`, and `::1` are always accepted);
passing `host:=0.0.0.0` turns this check off, leaving DNS rebinding open.

Parameters (`--ros-args -p name:=value`): `scan_topic` (`/scan`), `host` (`127.0.0.1`),
`port` (`8091`), `forward_offset_deg` (`-90`, measured by the authors of these demos
on their Waveshare UGV Rover PT; not yet confirmed by this repository's maintainers),
`angle_sign` (`1`; use `-1` if left and right come out swapped), `near_m` (`0.30`),
`far_m` (`2.50`), `court_half_m` (`1.0`: how far forward or back moves the paddle to
the end). Same first-run check as the theremin: a person on the rover's left must
show up in the green zone.

**Simulation:** this repository's URDF (`ugv_description`) mounts the LiDAR at yaw `0`,
so in Gazebo simulation pass `--ros-args -p forward_offset_deg:=0.0`.

**Side-sector clutter:** wide clusters (wider than `0.80 m`, such as walls) are ignored,
but narrow furniture or table legs within `0.3–2.5 m` in a side sector can still be
treated as a player. A flat wall only partly inside the zone (about `2.0–2.3 m`
straight ahead) can leave a piece shorter than `0.80 m` in a side sector and still
count as a player. A player standing within `0.35 m` of a wide wall or another
person merges into that cluster; if the combined width exceeds `0.80 m`, the player
is dropped with it.

## Tests

```bash
cd src/ugv_pong && python3 -m pytest test
```

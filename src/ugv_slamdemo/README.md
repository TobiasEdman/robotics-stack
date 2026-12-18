# ugv_slamdemo: wall following + SLAM

**This moves the wheels.** AGENTS.md hardware rule: Gazebo first; on the rover only with
the person who has it watching, wheels off the ground for the first run.

Contents: a wall follower (`wall_follower`, starts DISARMED), two SLAM options, a live map
web page (port 8092), one launch file, and a laptop simulation of the whole thing.

**SLAM options** (`slam_backend:=...`):
- `lite` (default when slam_toolbox is not installed, as on the rover today): our own
  lightweight SLAM, `lite_slam`. Matches each scan against the map so far, so it needs
  **no odometry and no extra packages**. Uses `/cmd_vel` as a motion hint, serves the
  map page itself, and publishes zero `/cmd_vel` (plus disarms `/wall_follower`) only
  when the web **Stop** button is pressed (stop-only; never starts motion). No loop
  closure: in simulation it stayed within about 15 cm over 10 minutes.
- `toolbox`: slam_toolbox (needs `/odom` and `odom -> base_link`), with `map_view` for
  the page (its Stop button is likewise stop-only, and its **Clear trail** button clears
  the trail and cached view without resetting `slam_toolbox`).

## 1. Laptop (no ROS, no rover)

```bash
cd src/ugv_slamdemo && python3 -m ugv_slamdemo.sim_demo     # open http://127.0.0.1:8092/
```

## 2. Before the first run (Gazebo or rover)

```bash
ros2 pkg list | grep slam_toolbox            # must be there
ros2 topic echo /odom --once                 # wheel odometry (rover: calibrated)
ros2 run tf2_ros tf2_echo base_link <frame_id of /scan>   # LiDAR mounting transform
ros2 topic echo /scan --once | head          # the LiDAR
```

**Rover odometry (Gemini's review of #12):** with the default `calibration.yaml` the
rover's `ugv_driver` has odometry off, so there is no `/odom` or `odom -> base_link` and
slam_toolbox cannot map. Pass a calibrated `calibration_file:=...` to
`hardware.launch.py`, or use `slam_backend:=lite` (the default when slam_toolbox is
missing), which needs no odometry.

**Breakaway speed:** 0.08 m/s did not move the rover from standstill; calibration runs
used 0.20 m/s. Start wheels-off at the default 0.12, then on the floor raise it with
`ros2 param set /wall_follower max_speed 0.2` if the wheels do not turn.

## 3. Run

```bash
source ~/rover-env.sh
colcon build --packages-select ugv_slamdemo && source install/setup.bash
# robot side first: Gazebo (ugv_sim) or, on the rover, ugv_bringup hardware.launch.py + lidar.launch.py
ros2 launch ugv_slamdemo demo.launch.py                    # add use_sim_time:=true in Gazebo
# open http://<rover or sim host>:8092/  ; the map appears once slam_toolbox has a few scans
ros2 param set /wall_follower armed true                   # GO
ros2 param set /wall_follower armed false                  # STOP (zero velocity at once)
```

Disarmed, the follower publishes nothing, so keyboard teleop works for mapping by hand
(`ros2 run teleop_twist_keyboard teleop_twist_keyboard` if installed).

## Safety and limits

- Starts disarmed; arming is one explicit command, disarming sends zero velocity.
- The map page provides **Stop** (stop-only: sends zero `/cmd_vel`, verifies `/wall_follower`
  disarmed, and displays a red `STOP FAILED` warning on HTTP 503 while holding zero
  `/cmd_vel` at 10 Hz if disarming fails) and **Reset** / **Clear trail**. Both HTTP
  `POST` endpoints (`POST /stop`, `POST /reset`) are unauthenticated, intended for a
  local demo LAN only.
- Max 0.12 m/s and 0.8 rad/s, never reverses; slows from 0.8 m and turns on the spot
  at 0.35 m from anything in front; backs off anything within 0.25 m in any direction.
- Stops if scans are older than 0.5 s; Ctrl-C sends zero velocity; ugv_driver's
  deadman timeout is the last line of defence. Keep a hand near the power switch.

Tunable with `--ros-args -p name:=value` or `ros2 param set`: `side` (right/left),
`target_m` (0.45), `max_speed` (0.12), `max_turn` (0.8), `kp` (2.0), `front_stop_m`
(0.35), `front_slow_m` (0.8), `forward_offset_deg` (-90), `angle_sign` (1).

## Tests

```bash
cd src/ugv_slamdemo && python3 -m pytest test      # includes 15 simulated minutes on an office floor
```

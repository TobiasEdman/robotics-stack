# Sim on macOS via OrbStack + Foxglove (developer setup)

> **Why this exists.** Native ROS2 Jazzy + Gazebo Harmonic on Apple Silicon is broken in 2026 — Robostack ships the conda packages but `gz-sim` itself crashes on M-series due to upstream Metal-thread and protobuf bugs ([gz-sim#2877](https://github.com/gazebosim/gz-sim/issues/2877), [gz-sim#2952](https://github.com/gazebosim/gz-sim/issues/2952)). ~30% chance of a usable native workflow. This doc is the recommended escape hatch: **OrbStack + Docker + Foxglove Studio on the host**. Zero macOS-specific bugs, but read [Performance reality](#performance-reality-on-apple-silicon) before assuming it will be fast.

This is a developer convenience. The authoritative sim check still happens in CI ([`.github/workflows/ci.yml`](../../.github/workflows/ci.yml) sim-smoke job).

---

## One-time install

```bash
brew install --cask orbstack foxglove-studio
```

OrbStack replaces Docker Desktop with a native Swift container runtime — ~2 s cold start vs 30–60 s, ~5–10× faster bind-mount I/O, sub-0.1% idle CPU. ([orbstack.dev](https://orbstack.dev/)).

GPU passthrough is **not** supported in OrbStack as of April 2026 ([orbstack#1818](https://github.com/orbstack/orbstack/issues/1818)) — that's why we run Gazebo headless and use Foxglove for visualisation.

## Pull the image

```bash
docker pull osrf/ros:jazzy-simulation
```

`osrf/ros:jazzy-simulation` ships Gazebo Harmonic via the `ros_gz` vendor packages ([Docker Hub](https://hub.docker.com/r/osrf/ros/tags), [osrf/docker_images](https://github.com/osrf/docker_images)). **The current manifest is `linux/amd64`-only** — no arm64 variant — so on Apple Silicon OrbStack runs it under Rosetta. Do not pass `--platform linux/arm64`: no image matches it.

## Run

From the repo root:

```bash
docker run -it --rm \
  --name ugv-sim \
  -v "$PWD":/ws \
  -w /ws \
  -p 8765:8765 \
  -e ROS_DOMAIN_ID=42 \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  osrf/ros:jazzy-simulation \
  bash -lc '
    set -e
    apt-get update -qq
    apt-get install -y -qq ros-jazzy-foxglove-bridge
    source /opt/ros/jazzy/setup.bash
    rosdep update
    rosdep install --from-paths src --ignore-src -y \
      --skip-keys "ldlidar_stl_ros2 depthai_ros_driver"
    colcon build --symlink-install
    source install/setup.bash
    ros2 launch foxglove_bridge foxglove_bridge_launch.xml &
    ros2 launch ugv_bringup sim.launch.py headless:=true
  '
```

The build runs in the foreground and stops the script on any error; only
the Foxglove bridge is put in the background, once the workspace is
built. `--skip-keys` matches CI's sim job: the LiDAR and camera drivers
are not needed in simulation (`ldlidar_stl_ros2` has no rosdep key and is
built from `ugv.repos`; `depthai_ros_driver` is large).

| Flag | Why |
|---|---|
| `-v "$PWD":/ws` | Bind-mount the repo so edits on macOS are picked up by `colcon build` inside the container. |
| `-p 8765:8765` | Foxglove WebSocket bridge — host's Foxglove Studio connects here. |
| `LIBGL_ALWAYS_SOFTWARE=1` | Force CPU rendering inside the container — without GPU passthrough this is the only working path. |
| `headless:=true` | Tells `ugv_bringup/sim.launch.py` to add `-s --headless-rendering` to `gz sim`. Avoids the OGRE2-on-llvmpipe black-frame bug ([gz-sim#1116](https://github.com/gazebosim/gz-sim/issues/1116)). |

### Choosing a world and spawn pose

`sim.launch.py` loads a world from `src/ugv_sim/worlds/` (default
`empty.sdf`) and spawns the rover at `x`, `y`, `yaw` in that world's
frame. To use another world, add its SDF to that directory, rebuild, and
replace the last line of the script:

```bash
ros2 launch ugv_bringup sim.launch.py \
  headless:=true \
  world:=my_world.sdf x:=1.0 y:=2.0
```

Foxglove's 3D panel shows the rover; `/cmd_vel` drives it, and `/tf` +
`/joint_states` keep the robot frame in sync. The simulated LD19-class
LiDAR publishes `/scan` through `ros_gz_bridge`; subscribe to that topic
from Foxglove's **Map** panel to inspect the surrounding geometry.

## Performance reality on Apple Silicon

Measured on an M-series Mac, OrbStack + Rosetta + LIBGL_ALWAYS_SOFTWARE, with a world of about 900 static wall segments (the bundled `empty.sdf` is lighter):

- **Real-time factor: ~16%** — i.e. 1 sim-second takes ~6 wall-seconds.
- **First container start: ~5 minutes** (apt-install + rosdep + colcon build).
- **Visualisation:** Foxglove only renders what is on a ROS topic. The world's geometry lives inside Gazebo, while the simulated LiDAR exposes it as 720-sample `sensor_msgs/LaserScan` messages on `/scan`. Add a **Map** panel subscribed to `/scan`; without it, the 3D panel still shows the rover on an empty grid.

Drivable for `cmd_vel`-loop verification, basic LiDAR inspection, and short trips. Not suitable for real-time perception or control tuning, or anything that needs RTF ≥ 1. CI on Ubuntu (native amd64) is the authoritative check — use this Docker setup for fast local iteration only.

## Connect Foxglove

1. Open **Foxglove Studio** on macOS.
2. **Open Connection** → `ws://localhost:8765` → **Foxglove WebSocket**.
3. Add panels: **3D**, **Map** (subscribe to `/scan`), **Topic Graph**, and **Plot** (subscribe to `/cmd_vel`, `/joint_states`).

Foxglove replaces RViz here — it runs natively on macOS and connects to the containerised ROS2 graph over a single WebSocket. ([Foxglove install ROS2 on macOS via Docker](https://foxglove.dev/blog/installing-ros2-on-macos-with-docker)).

## Drive the rover

In a second terminal, attach to the running container:

```bash
docker exec -it ugv-sim bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 topic pub /cmd_vel geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.0}}'
```

The robot should move forward in Gazebo (visible in Foxglove's 3D panel via `/joint_states` + `/tf` from `robot_state_publisher`, and `odom → base_link` from `ugv_driver`).

## The driver's feedback in sim

`mock_esp32` streams the rover's T=1001 feedback at about 20 Hz, made from the driven wheel joints and the simulated IMU (`src/ugv_sim/ugv_sim/feedback.py`). The driver loads `src/ugv_bringup/config/sim_calibration.yaml`, which holds the mock's scales, so it publishes the same topics as on a calibrated rover: `/ugv_driver/odom` with `odom → base_link`, `/ugv_driver/imu`, `/ugv_driver/battery` and `/ugv_driver/feedback/raw`. `/diff_drive_controller/odom` is the controller's wheel odometry; the controller does not broadcast the transform.

The feedback is rover-like by default: whole encoder counts, gyro bias and noise, timing jitter, and bursts of lines after a read stall. To record for `ugv_calibrate`, launch with `bursts:=false`: with sim time, the lines of a burst get equal stamps, and the solver refuses the recording. A sim calibration should recover the values in `sim_calibration.yaml`. The mock sends no magnetometer (`mx`..`mz`), and the effective track width under Gazebo's skid has not been measured.

## Iteration loop

1. Edit code on macOS in your usual editor.
2. In the running container shell: `colcon build --packages-select <package>` and re-run the launch.
3. OrbStack's bind-mount picks up the edits without rebuilding the image.

For rebuilds without restart, you can also hot-reload single Python nodes by killing them in the container and starting them fresh — colcon symlink-install means edits take effect without rebuild.

## Tradeoffs vs native Linux

- **No Gazebo GUI.** `gz sim --gui` over XQuartz works but is 5 fps. Use Foxglove for everything except gz-sim-specific debugging (entity tree, plugin inspection); fall back to XQuartz only when you really need it.
- **No GPU.** Camera/depth sensor sims will be CPU-bound. For diff-drive + IMU + cmd_vel verification this is irrelevant; for perception work, run the perception stack against bag files instead.
- **First container start is slow.** `apt install` + `rosdep install` + `colcon build` together take ~5 minutes. Cache strategies (pre-built derivative image) are an option once the dev workflow stabilises.

## When this isn't enough

The real verification is in CI ([`.github/workflows/ci.yml`](../../.github/workflows/ci.yml) sim-smoke job) — that runs on Ubuntu 24.04 with proper OS-level Mesa/llvmpipe. Use the Docker setup for fast local iteration; use CI for the authoritative pass/fail signal.

## Sources

- [OrbStack architecture](https://docs.orbstack.dev/architecture)
- [osrf/docker_images](https://github.com/osrf/docker_images)
- [osrf/ros tags on Docker Hub](https://hub.docker.com/r/osrf/ros/tags)
- [Foxglove install ROS2 on macOS via Docker](https://foxglove.dev/blog/installing-ros2-on-macos-with-docker)
- [foxglove/ros-foxglove-bridge](https://github.com/foxglove/ros-foxglove-bridge)
- [gz-sim#2877 — Metal-thread crash on Apple Silicon](https://github.com/gazebosim/gz-sim/issues/2877)
- [gz-sim#2952 — protobuf segfault on M1/M2/M4](https://github.com/gazebosim/gz-sim/issues/2952)
- [gz-sim#1116 — OGRE2 + llvmpipe black-frame bug](https://github.com/gazebosim/gz-sim/issues/1116)
- [orbstack#1818 — GPU passthrough roadmap](https://github.com/orbstack/orbstack/issues/1818)

# ROS 2 workspace for the Waveshare UGV Rover PT

ROS 2 Jazzy packages for the Waveshare UGV Rover PT, a six-wheel skid-steer
rover with a 360° pan-tilt and a Jetson Orin Nano. The workspace has a driver
for the rover's ESP32 lower computer, a robot description, a Gazebo Harmonic
simulation, launch files, named lamp signals, and a read-only inventory
script for the rover's Jetson.

**Status:** developed and tested in simulation and CI. Use on the physical
rover is not yet validated.

This project is not affiliated with or endorsed by Waveshare. It talks to the
rover only through Waveshare's published
[JSON command set](https://www.waveshare.com/wiki/08_Sub-controller_JSON_Command_Set)
and contains no Waveshare code.

## Packages

| Package | What it does |
|---|---|
| `ugv_driver` | Driver for the rover's ESP32 over its JSON-over-UART protocol: drive, pan-tilt, lamps, odometry, IMU, calibration |
| `ugv_description` | URDF/xacro model: six wheels (four driven), the pan-tilt mast and its sensors |
| `ugv_sim` | Gazebo Harmonic simulation, with a mock ESP32 that the real driver connects to |
| `ugv_bringup` | Launch files for the hardware, the simulation, the LiDAR and the camera |
| `ugv_lights` | The rover's two lamps as named signals that other nodes ask for |
| `ugv_theremin` | Read-only LiDAR theremin demo: plays browser Web Audio notes from hand positions around the rover |
| `ugv_pong` | Read-only LiDAR Pong demo: two players beside the rover control the paddles in the browser |
| `uav_description` | Scaffold for a future UAV description; nothing in it works yet |

`scripts/rover/inventory.sh` reports a rover's software, hardware and network
without changing anything. It withholds the credential values it
recognises; read the report before sharing it.

## Build and test

On Ubuntu 24.04 with ROS 2 Jazzy, much as CI does (on a fresh machine,
run `sudo rosdep init` once first):

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p src/third_party
vcs import --input ugv.repos src/third_party
rosdep update
rosdep install --from-paths src --ignore-src -y --skip-keys "depthai_ros_driver"
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

`ugv.repos` pins the LiDAR driver, which is built from source. On other
platforms, [RoboStack](https://robostack.github.io/) works through
`environment.yml` (`mamba env create -f environment.yml`). On Apple Silicon,
follow [docs/sim/docker-setup.md](docs/sim/docker-setup.md).

## Simulation

```bash
source install/setup.bash
ros2 launch ugv_bringup sim.launch.py
```

`headless:=true` runs without the Gazebo window.
[docs/sim/docker-setup.md](docs/sim/docker-setup.md) shows how to view and
drive the rover through Foxglove.

## Licence

Apache License 2.0; see [LICENSE](LICENSE) and [NOTICE](NOTICE).
Copyright 2026 RISE Research Institutes of Sweden AB.

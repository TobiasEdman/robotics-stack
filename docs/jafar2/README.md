# jafar2 — Waveshare UGV Rover (Jetson Orin Nano)

Shared repository for developing and testing robotics code on the **Waveshare 4WD UGV Rover** powered by an **NVIDIA Jetson Orin Nano**.

> **Workflow:** This repository follows the T2 process card in [AGENTS.md](./AGENTS.md) (PRs only, no direct pushes to `main`, cross-provider read-only review `V` + partner approval `H` on the exact commit SHA; new motion code passes in simulation first).

---

## Packages in This Repository (`src/`)

- **`src/ugv_theremin`** — Read-only LiDAR theremin web instrument (port `8090`, plus laptop simulator).
- **`src/ugv_pong`** — Read-only LiDAR Pong game (port `8091`, plus laptop simulator).
- **`src/ugv_slamdemo`** — Wall-following controller (starts **disarmed**), lightweight scan-matching SLAM (`lite_slam`, no odometry or `slam_toolbox` required), `slam_toolbox` viewer (`map_view`), and live map web UI with verified **Stop** and **Reset** / **Clear trail** controls (port `8092`, plus laptop simulator).
- **`src/ugv_turret`** — Stationary pan-tilt turret person tracker (starts **disarmed**, zero wheel motion), LED lock indicator, live annotated camera web UI with **STOP** / **Center** controls (port `8093`, plus interactive laptop simulator; see [docs/turret.md](./docs/turret.md)).

---

## Simulators & Pre-Deploy Testing

Per [AGENTS.md](./AGENTS.md), **new motion code must pass in simulation before running on the physical rover**. This repository provides a unified simulator and test entry point ([scripts/sim.sh](./scripts/sim.sh)) supporting two levels of simulation:

### 1. Fast Laptop Simulators & Automated Test Gate (No ROS, No Rover)

Works out of the box on macOS and Linux using Python's standard library (plus `pytest` or `uv`):

```bash
# Run the full pre-deploy simulation & unit test suite across all packages
# (includes 15-minute simulated office-floor wall-following & lite_slam tests)
./scripts/sim.sh test

# Interactive browser simulators (no hardware needed)
./scripts/sim.sh slam         # Wall following + Lite-SLAM map page -> http://127.0.0.1:8092/
./scripts/sim.sh turret       # Pan-tilt turret person tracker      -> http://127.0.0.1:8093/
./scripts/sim.sh theremin     # LiDAR Theremin simulator            -> http://127.0.0.1:8090/
./scripts/sim.sh pong         # LiDAR Pong simulator                -> http://127.0.0.1:8091/
```

Use `./scripts/sim.sh test` as the standard pre-deploy check before syncing code to the Jetson or opening a PR.

### 2. Full Hardware-in-the-Loop Digital Twin (`ugv-rover-twin`)

For end-to-end verification of the **actual ESP32 firmware, UART protocol (`/dev/ttyTHS1`), D500 LiDAR (`/dev/ttyACM0`), pan-tilt servos, camera (`/dev/video0`), and ROS 2 stack** without risking hardware or draining the rover battery, `scripts/sim.sh` integrates [joakimeriksson/ugv-rover-twin](https://github.com/joakimeriksson/ugv-rover-twin) (pairing [sbc-emu](https://github.com/joakimeriksson/sbc-emu) for the Jetson Orin Nano 4 GB with [esp32sim](https://github.com/mikroverk/esp32sim) for the Waveshare ESP32 base controller and a 3D physics world):

```bash
# 1. Clone ugv-rover-twin, sbc-emu, and esp32sim as sibling directories and build them (needs Rust/cargo)
./scripts/sim.sh twin-setup

# 2. Verify all required emulators, ROM, and firmware images are present
./scripts/sim.sh twin --check

# 3. Launch the 3D physics viewer + emulated ESP32 (http://127.0.0.1:8000/, WASD + UART on 127.0.0.1:5500)
./scripts/sim.sh twin

# 4. Boot the emulated Jetson Orin Nano alongside the ESP32
./scripts/sim.sh twin --orin

# 5. Boot Waveshare's full Jetson ROS 2 image (SSH on 127.0.0.1:2222, web UI on :5050 / :5100)
WAVESHARE_IMAGE=~/Downloads/UGV_Rover_jetson_ros2.img ./scripts/sim.sh twin --ros
```

**External prerequisites for the digital twin** (not vendored in this repo due to size/licensing; configurable via `TWIN_DIR`, `SBC_EMU`, `ESP32SIM`, `ESP32_ROM`, `WAVESHARE_IMAGE`):

| Requirement | Needed for | Notes |
|---|---|---|
| Rust toolchain (`cargo`) | `twin-setup` | Builds `esp32sim` and `sbc-emu` release binaries |
| `esp32_rev300_rom.elf` | `twin` | Espressif ROM ELF (default `~/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf`) |
| Waveshare ESP32 firmware | `twin` | Factory `UGV_RoverFACTORY-*.zip` unpacked via `scripts/factory-flash.py`, or built from source with PlatformIO |
| `UGV_Rover_jetson_ros2.img` + `e2fsprogs` | `twin --ros` | Optional; only required when booting the full Jetson OS + ROS 2 stack |

*(Note: OAK-D Lite depth camera is not emulated by `ugv-rover-twin`; ESP32 motors/encoders/IMU/battery, D500 LiDAR with rear-mast shadow, pan-tilt servos, LEDs, and `/dev/video0` webcam are emulated.)*

---

## Hardware & Sensor Setup

| Component | Details | Device / Interface |
|---|---|---|
| **Chassis** | Waveshare 4WD UGV Rover with pan-tilt turret & dual Wi-Fi antennas | ESP32 base controller |
| **Compute** | 4 GB Jetson Orin Nano module (`3.5 GiB` `MemTotal` measured on rover); `/proc/device-tree/model` reports *"NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super"*; 256 GB NVMe, 10W default `nvpmodel` | Hostname `ubuntu` |
| **OS / JetPack** | Ubuntu 22.04.4 LTS (`aarch64`), Linux `5.15.136-tegra`, L4T **R36.3.0** (JetPack 6.x) | **Do not upgrade** to JetPack 6.2.2 / R36.5 (pinned per rover inventory `#38` to avoid breaking L4T/driver/ROS stack compatibility) |
| **ESP32 Motor / IMU / Battery Link** | Base motor control, odometry, IMU & battery telemetry | `/dev/ttyTHS1` (Jetson UART; `hardware.launch.py` default) |
| **2D LiDAR** | D500 / LD19-compatible (`1a86:55d3` QinHeng USB Serial) | `/dev/ttyACM0` (forward = LiDAR `-y` / `-90°`; rear mast returns ~2.7–6.5 cm) |
| **RGB-D Camera** | OAK-D Lite (`03e7:2485` Intel Movidius MyriadX) | USB *(note: no OAK udev rule in `/etc/udev/rules.d` yet)* |
| **Pan-Tilt Camera** | Xitech USB Camera (`0abd:8050`) | `/dev/video0`, `/dev/video1` |
| **USB Audio** | JMTek USB PnP Audio Device (`0c76:1229`) | USB audio |

---

## Connecting to the Rover

- **USB-C Gadget Ethernet (`l4tbr0`):**
  - Rover IP: `192.168.55.1`
  - Host laptop IP: `192.168.55.100`
  - *macOS note:* When plugging in USB-C, click **Allow** on the *"Allow accessory to connect?"* prompt before the network interface appears.
- **Wi-Fi (`wlan0`):** `192.168.50.5/24`
- **SSH:**
  ```bash
  ssh jetson@192.168.55.1
  ```
  *(Ask the team for the `jetson` login password — never commit credentials to this repository.)*
- **Background services on boot:**
  - `jupyter-lab` listening on port `8888`
  - `jtop.service`, `docker.service`
  - Waveshare's legacy `ugv_jetson/app.py` autostart is intentionally disabled in `crontab` so it does not lock `/dev/ttyTHS1`.

---

## Software Already Installed on the Rover

### 1. Active ROS 2 Jazzy Robotics Stack

Activate the environment on the rover with:

```bash
source ~/rover-env.sh
```

This sources `~/ros-jazzy-env-0047/activate.sh` (packed ROS 2 Jazzy runtime) and `~/robotics-stack-ws-6f8e9a4/install/setup.bash`.

Packages in `~/robotics-stack-ws-6f8e9a4/src`:

- **`ugv_driver`** — ESP32 serial protocol (`serial_link`, `protocol`, `link_supervisor`), kinematics, odometry, IMU, driver node (drive, pan-tilt gimbal, LED lights, OLED, telemetry), and calibration/recording CLI (`ugv_calibrate`).
- **`ugv_bringup`** — Launch files and configs:
  - `hardware.launch.py` (ESP32 base driver on `/dev/ttyTHS1`)
  - `lidar.launch.py` (2D LiDAR on `/dev/ttyACM0`)
  - `camera.launch.py` (OAK-D Lite config `oak_d_lite.yaml`)
  - `sim.launch.py` (simulation bringup)
  - Configs: `ugv_params.yaml`, `calibration.yaml`, `sim_calibration.yaml`, `oak_d_lite.yaml`
- **`ugv_antnav`** — Bio-inspired ant navigation nodes (`path_integrator_node`, `outbound_walker_node`, `homing_node`, `driving_node`, estimators) plus closed-loop and simulator tests.
- **`ugv_description`** (and `uav_description`) — URDF/Xacro robot models (`ugv_rover.urdf.xacro`, Gazebo xacro) and RViz configuration.
- **`ugv_sim`** — Gazebo simulation (`gz_sim.launch.py`, `sim.launch.py`, `spawn_robot.launch.py`), mock ESP32 (`mock_esp32_node`), and RISE Floor 6 worlds (`empty.sdf`, `floor6_central.sdf`, `floor6_east_wing.sdf`, `floor6_south_wing.sdf`, `floor6_west_wing.sdf`).
- **`third_party/ldlidar_stl_ros2`** — LDLiDAR ROS 2 driver (`v3.0.3`).

### 2. Utility & Diagnostic Scripts (in `/home/jetson`)

- **`~/rover_view.py`** — Lightweight browser dashboard on `http://192.168.55.1:8080` serving:
  - `/` (combined camera + LiDAR view)
  - `/cam.mjpg` (USB camera MJPEG)
  - `/oak_rgb.mjpg` & `/oak_depth.mjpg` (OAK-D Lite RGB & 0–4 m colorized depth)
  - `/scan.svg` (top-down `/scan`, rover forward up)
  - `/stats` (frame & scan rates JSON)
- **`~/calib-20261123/guard.py` & `run.sh`** — LiDAR-guarded safe driving & calibration helpers (verifies battery > 10.5 V, checks forward LiDAR corridor before moving, stops on obstacle or stale scan, publishes zero velocity on exit).
- **`~/inventory.sh`** — Read-only hardware/OS/sensor inventory script.

### 3. Legacy Waveshare Installs (Not Autostarted)

- **`~/ugv_jetson`** — Original Waveshare Python/Flask controller (`app.py`, `base_ctrl.py`, `cv_ctrl.py`). Disabled in `crontab` to avoid serial port conflicts.
- **`~/ugv_ws`** & Docker container `ugv_jetson_ros_humble` — Older ROS 2 Humble workspace (container currently stopped).

---

## `ugv_driver` ROS 2 Interface (Drive, Pan-Tilt, Lights, OLED, Telemetry)

`ugv_driver_node` mediates ROS 2 topics and the ESP32 JSON-over-UART link (`/dev/ttyTHS1`, ~20 Hz `T=1001` feedback):

### Subscribed Topics (Commands)

| Topic | Type | ESP32 Protocol | Details |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `T=1` (`L`, `R`) | Differential drive wheel commands (with deadman timeout) |
| `/ugv_driver/gimbal/cmd` (`~/gimbal/cmd`) | `sensor_msgs/msg/JointState` | `T=141` (`X`, `Y`, `SPD`) | **Pan-tilt gimbal control.** Requires joint names `gimbal_pan` and `gimbal_tilt` in `name` with matching `position` values (optional `velocity` scaled by `60` for `SPD`, otherwise a moderate default speed). **Known issue (units):** `protocol.py` labels/passes `X`/`Y` as radians (`pan_rad`, `tilt_rad`), whereas Waveshare's ESP32 firmware typically expects degrees (roughly pan `-180..180`, tilt `-30..90`). Confirm against vendor docs / `~/ugv_jetson/base_ctrl.py` and resolve before turret control (see PR #3). |
| `/ugv_driver/lights` (`~/lights`) | `geometry_msgs/msg/Vector3` | `T=132` (`IO4`, `IO5`) | LED PWM (0–255): `x` = base lights (`IO4`), `y` = head lights (`IO5`) |
| `/ugv_driver/oled` (`~/oled`) | `std_msgs/msg/String` | `T=3` (`lineNum=0`, `Text`) | Write text to onboard OLED line 0 (`T=-3` resets OLED in `protocol.py`) |

### Published Topics (Telemetry)

| Topic | Type | Details |
|---|---|---|
| `/ugv_driver/battery` (`~/battery`) | `sensor_msgs/msg/BatteryState` | Pack voltage from `T=1001` (`v / 100.0` V); warns below `10.5 V` |
| `/ugv_driver/feedback/raw` (`~/feedback/raw`) | `diagnostic_msgs/msg/DiagnosticArray` | Raw numeric fields from `T=1001` (`L`, `R`, `ax..mz`, `odl`, `odr`, `v`) |
| `/ugv_driver/imu` (`~/imu`) | `sensor_msgs/msg/Imu` | Scaled IMU (`ax..gz`), active once calibrated |
| `/ugv_driver/odom` (`~/odom`) & `/tf` | `nav_msgs/msg/Odometry` | Wheel odometry (`odl`, `odr`) + `odom -> base_link` TF, active once calibrated |

### Example: Pan-Tilt Gimbal Command

> **Safety:** This command moves physical turret hardware — see [Operational & Safety Notes](#operational--safety-notes) first and keep the pan-tilt unit clear.

```bash
ros2 topic pub --once /ugv_driver/gimbal/cmd sensor_msgs/msg/JointState \
  "{name: ['gimbal_pan', 'gimbal_tilt'], position: [0.0, 0.0]}"
```

---

## Quick Start on the Rover

```bash
# 1. Connect via USB-C and SSH in
ssh jetson@192.168.55.1

# 2. Load the ROS 2 Jazzy environment & workspace
source ~/rover-env.sh

# 3. Launch sensors (read-only sensing — sufficient for rover_view.py)
ros2 launch ugv_bringup lidar.launch.py
ros2 launch ugv_bringup camera.launch.py

# 4. Optional: start live camera + LiDAR browser view at http://192.168.55.1:8080
#    (Does NOT require hardware.launch.py)
python ~/rover_view.py --host 192.168.55.1 --port 8080

# 5. Only when ready for wheel/turret actuation (see Operational & Safety Notes below!):
ros2 launch ugv_bringup hardware.launch.py
```

---

## Operational & Safety Notes

1. **Test in simulation first:** Run `./scripts/sim.sh test` (all package unit & floor-simulation tests) and interactive simulators (`./scripts/sim.sh slam`, `theremin`, `pong`), and use the `ugv-rover-twin` digital twin (`./scripts/sim.sh twin`) or `ugv_sim` (Gazebo) before running motion code on physical hardware.
2. **Physical motion safety:**
   - Unplug the USB-C tether before driving on the floor (or lift the wheels off the table when testing tethered).
   - Keep a hand near the physical power switch and verify battery voltage is **> 10.5 V**.
   - Use LiDAR obstacle guarding (`guard.py` or equivalent) for forward runs; note that the camera mast creates a rear LiDAR blind spot.
3. **System clock:** The Jetson has no RTC battery; without NTP/internet, the clock boots to `1970` (keep this in mind when checking log timestamps).
4. **No secrets in git:** Never commit passwords, SSH keys, or Wi-Fi credentials.

# ugv_turret: pan-tilt person tracker

Implements Milestones 2–6 of [docs/plan-first-step.md](../../docs/plan-first-step.md).
Protocol details and firmware findings (`T=133` absolute degrees vs. `T=141` joystick trap, `T=132` LED, `T=900` module select) are documented in [docs/turret.md](../../docs/turret.md).

**This moves the pan-tilt turret and head LED (never the wheels).** Per `AGENTS.md`: pass simulation tests first, and run on hardware only while the person with the rover watches.

## 1. Laptop simulator (no ROS, no OpenCV, no rover)

```bash
./scripts/sim.sh turret                                     # open http://127.0.0.1:8093/
# or directly:
cd src/ugv_turret && python3 -m ugv_turret.sim
```

Drag the orange virtual person on the top-down radar or use **Auto-walk** / **Hide person** to test proportional tracking, hard angle limits, LED lock brightening, auto-centering after 3 s without a target, and the red **STOP** button.

## 2. Run on the rover

Make sure **neither** `~/rover_view.py` (`/dev/video0`) **nor** `ugv_driver` (`ugv_bringup hardware.launch.py`) or Waveshare's `app.py` (`/dev/ttyTHS1`) is running — Linux serial ports are not locked by default, so verify `fuser /dev/ttyTHS1` returns nothing. `ugv_turret` opens `/dev/ttyTHS1` with `exclusive=True` (and stays disarmed with a `fuser` hint if open fails) and writes `T=133` (absolute angle) and `T=132` (LED) directly, so the wheels remain completely uncommanded. `send_module_init` defaults to `false` (`T=900` calls `saveMainTypeModuleTpye()` and permanently rewrites ESP32 `boot.mission` flash across reboots for every program — opt-in only). On OpenCV 5.0 (`readNetFromCaffe` removed), `detector:=auto` uses YuNet (`~/ugv_jetson/models/face_detection_yunet_2023mar.onnx`, MIT licence from [OpenCV Zoo](https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx), if downloaded) or Haar **face** detection (with HOG full-body far-range fallback), so without YuNet it tracks faces + far-range people. Default idle search tilt is `home_tilt_deg:=40.0` (`tilt ∈ [-20°, +45°]`; pass `tilt_max_deg:=75.0` opt-in after verifying cable slack) — **arming immediately tilts the turret up to `40°`**.

```bash
source ~/rover-env.sh && cd ~/jafar2
rm -rf build/ugv_turret install/ugv_turret && colcon build --packages-select ugv_turret && source install/setup.bash

# First hardware check (tiny +-5 deg envelope, starts DISARMED — nothing moves):
ros2 launch ugv_turret turret.launch.py pan_min_deg:=-5.0 pan_max_deg:=5.0 tilt_min_deg:=-5.0 tilt_max_deg:=5.0
# Open http://<rover IP>:8093/ to verify live camera face/person detection while disarmed!
# Only with human watching the rover, confirm a small step moves ~2 deg and verify head LED (IO5):
ros2 param set /turret_tracker armed true                   # GO
ros2 param set /turret_tracker armed false                  # STOP (disarms + returns to centre + LED off)

# Once the +-5 deg check passes, run with the default conservative envelope (pan +-90, tilt -20..45):
ros2 launch ugv_turret turret.launch.py
```

## Safety & limits

- **Zero wheel motion:** never sends `T=1` (drive) or publishes `/cmd_vel`, and runs without `hardware.launch.py`.
- **Wire protocol pinned to `T=133`:** `esp32_protocol.py` builds `T=133` (`CMD_GIMBAL_CTRL_SIMPLE`, absolute degrees) and `T=132` (`IO4`/`IO5` LED PWM), never `T=141` (joystick).
- **Starts disarmed:** writes nothing to `/dev/ttyTHS1` until armed.
- **Conservative default envelope:** `pan ∈ [-90°, +90°]`, `tilt ∈ [-20°, +45°]` (protecting camera cable slack and mast clearance), `home_tilt_deg = 40°` (clamped inside active tilt limits; arming tilts up to `home_tilt_deg`), max slew `60°/s`, with 1 Hz periodic re-send and `0.5 s` stale-camera guard (`camera stalled` searches and returns home instead of integrating a frozen frame).
- **Center vs. Stop (motion commands):** web **Center** moves to `(0°, home_tilt_deg)` (`40°` default) while armed. Web **STOP** button, `armed:=false`, or Ctrl-C disarms tracking, parks horizontally at `(0°, 0°)` via `T=133`, turns head LED to `0`, and flushes before exit. If UART write fails on **STOP**, `POST /stop` returns HTTP `503` and shows a red `STOP FAILED` banner.
- **Local LAN endpoints:** `0.0.0.0:8093` exposes unauthenticated `POST /stop` and `POST /center` (`/center` moves the turret to `(0°, home_tilt_deg)` when armed); intended for a private demo LAN only.

## Tests

```bash
cd src/ugv_turret && python3 -m pytest test -v
```

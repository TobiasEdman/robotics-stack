# Turret & LED Interface (`docs/turret.md`)

Read-only code audit (Milestone 2 of [plan-first-step.md](./plan-first-step.md)) comparing the active ROS 2 driver (`~/robotics-stack-ws-6f8e9a4/src/ugv_driver/ugv_driver/{protocol.py,node.py}`), the legacy Waveshare Python stack (`~/ugv_jetson/{base_ctrl.py,cv_ctrl.py,config.yaml,app.py}`), Waveshare's ESP32 firmware (`waveshareteam/ugv_base_ros` @ `2e7df97`, verified in `ugv-rover-twin`), and live `T=1001` ESP32 telemetry on `/dev/ttyTHS1`.

## ESP32 JSON Commands (UART `/dev/ttyTHS1`, 115200 baud)

| Purpose | Command | JSON payload | Units & limits | Notes |
|---|---|---|---|---|
| **Gimbal absolute angle** | **`T=133`** | `{"T":133,"X":pan,"Y":tilt,"SPD":spd,"ACC":acc}` | `X` pan **degrees** `[-180, 180]`, `Y` tilt **degrees** `[-30, 90]`, `SPD >= 1`, `ACC >= 1` | **`CMD_GIMBAL_CTRL_SIMPLE` — USE THIS.** Used by `cv_ctrl.py` and `ugv_turret`. Verified in `ugv-rover-twin`: `T=133 X=30 Y=10` → `(29.98°, 9.93°)`. |
| **Gimbal joystick (DO NOT USE for angles)** | **`T=141`** | `{"T":141,"X":-1\|0\|1\|2,"Y":-1\|0\|1\|2,"SPD":spd}` | **Integer joystick directions**, NOT angles (`1` → full `+180°` / `+90°`, `-1` → `-180°` / `-30°`, `0` → hold, `2,2` → middle) | `CMD_GIMBAL_USER_CTRL`. **Trap in rover's `ugv_driver`:** `protocol.py:build_gimbal()` sends `T=141`, so sending `X=1.4` truncates to `int(1)` and slams pan to `+180°`! |
| **LED lights** | **`T=132`** | `{"T":132,"IO4":base,"IO5":head}` | `0..255` PWM (`IO4` = base LEDs, `IO5` = head/turret LED) | Verify `IO5` maps to the head LED on the first hardware run. |
| **Module select** | **`T=900`** | `{"T":900,"main":2,"module":2}` | `main=2` (UGV Rover), `module=2` (pan-tilt) | **Calls `saveMainTypeModuleTpye()` and rewrites ESP32 flash (`boot.mission`) permanently across reboots for every program.** Not needed for `T=133` (verified on hardware); opt-in only (`send_module_init:=false` default). |
| **Emergency stop** | `T=0` | `{"T":0}` | — | `base_ctrl.gimbal_emergency_stop()` |

## Key Findings & Traps

1. **Critical trap in `ugv_driver/protocol.py` (`T=141` vs. `T=133`):**
   - `ugv_driver` subscribes to `/ugv_driver/gimbal/cmd` (`sensor_msgs/JointState`) and sends `{"T": 141, "X": pan, "Y": tilt, "SPD": speed}` (and its docstring also mislabels `X`/`Y` as radians).
   - In Waveshare's ESP32 firmware (`json_cmd.h` / `gimbal_module.h`), **`T=141` is `CMD_GIMBAL_USER_CTRL`**, an integer joystick command (`1` = slew to full positive end-stop `+180°` pan / `+90°` tilt; `-1` = full negative end-stop; `0` = hold; any other int leaves the previous goal unchanged).
   - Verified in `ugv-rover-twin` (Claude Code's review of PR #16): sending `T=141 X=1.4 Y=0.3` drove the turret straight to `(+179.96°, 0°)` instead of `1.4°`.
   - **Resolution in `ugv_turret`:** `ugv_turret` does **not** use `/ugv_driver/gimbal/cmd`. Instead, `ugv_turret/esp32_protocol.py` builds **`T=133`** (`CMD_GIMBAL_CTRL_SIMPLE`, absolute degrees) and **`T=132`** (LED PWM) and writes them directly to `/dev/ttyTHS1` with `serial.Serial(..., exclusive=True)` (`TIOCEXCL`). Linux serial ports are **not** locked by default, so do not run `ugv_driver` (`hardware.launch.py`) or Waveshare's `app.py` at the same time (verify `fuser /dev/ttyTHS1` is empty before arming; if opening `/dev/ttyTHS1` fails, the node logs a `fuser` hint and stays disarmed). Wheel drive (`T=1`) is completely absent.

2. **Image-to-gimbal sign convention (`cv_ctrl.py:392-393`):**
   - `pan_angle += (gx - fx) * iterate`: target to the **right** of image centre (`gx > fx`) increases `pan_angle` (`+pan`).
   - `tilt_angle += (fy - gy) * iterate`: target **above** image centre (`gy < fy`) increases `tilt_angle` (`+tilt` = up).
   - `ugv_turret` exposes `pan_sign` and `tilt_sign` (`±1.0`) so either axis can be flipped cleanly if needed on the first hardware check.

3. **`T=1001` telemetry on this rover:**
   - Live read on `/dev/ttyTHS1` returned:
     `{"T":1001,"L":0,"R":0,"ax":...,"odl":...,"odr":...,"v":1125}`
   - `pan`/`tilt` fields are absent while `module_type` is `0` (`~/ugv_jetson/config.yaml:19`). `ugv_turret` tracks its commanded angle internally, publishes `/ugv_turret/state`, and defaults to `send_module_init:=false` because `T=133` works without `T=900` (verified on rover hardware) and `T=900` calls `saveMainTypeModuleTpye()`, permanently rewriting the ESP32's `boot.mission` on flash across reboots for every program on the rover. It is opt-in only, done deliberately by hand.

4. **Exclusive `/dev/video0` & onboard vision runtime:**
   - `/dev/video0` (Xitech USB pan-tilt camera, `0abd:8050`) allows only one V4L2 opener at a time. `ugv_turret` opens it explicitly with `cv2.CAP_V4L2`, `MJPG` pixel format (`640×480`), `CAP_PROP_BUFFERSIZE=1`, and a background drain thread stamping `(frame, monotonic_time, seq)`, serving the annotated live camera stream on port `8093` (do not run `rover_view.py` simultaneously). Only new frames (`seq > last_seq`) run detection/tracking, and any frame older than `max_frame_age_sec` (`0.5 s`) is treated as `camera stalled` (`dets=[]`) so a frozen USB camera searches and returns home instead of slewing to a pan limit.
   - Active `~/rover-env.sh` has `cv2 5.0.0`, which removed `cv2.dnn.readNetFromCaffe` but includes `cv2.FaceDetectorYN` (YuNet ONNX) and `HOGDescriptor`. `detector:=auto` tries `yunet` (`~/ugv_jetson/models/face_detection_yunet_2023mar.onnx`, MIT licence from [OpenCV Zoo](https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx), with HOG full-body head-aim fallback when no face is visible) → `mobilenet` → Haar `face` (`haarcascade_frontalface_default.xml`, with `equalizeHist` + HOG fallback) → `hog`. Without the YuNet ONNX file, on OpenCV 5.0 `auto` tracks **faces** via Haar + far-range HOG fallback.

## Software Safety Envelope (`ugv_turret`)

- **Wheels never move:** `ugv_turret` never emits `T=1` (drive) and never publishes `/cmd_vel`; `hardware.launch.py` is not run.
- **Starts disarmed (`armed=False`):** Writes nothing to `/dev/ttyTHS1` until explicitly armed (`ros2 param set /turret_tracker armed true`) with the human watching the rover.
- **Conservative default angle limits & upward idle tilt:** `pan ∈ [-90°, +90°]`, `tilt ∈ [-20°, +45°]` (well inside mechanical `[-180°, +180°]` / `[-30°, +90°]` to protect camera USB cable slack and rear-mast clearance; wider tilt such as `tilt_max_deg:=75.0` is opt-in after hand-checking cable slack at `pan ±90°`). `home_tilt_deg = 40°` (clamped safely inside the active tilt envelope) so the floor-level rover looks up at seated/standing faces when idle/searching — note that **arming immediately tilts the turret up toward `40°`** when no target is in view.
- **Rate limiting & periodic re-send:** Maximum angular slew rate `60°/s`, with 1 Hz periodic re-send of the current target so a dropped UART packet recovers automatically.
- **Center vs. Stop (both move the turret):** Clicking **Center** while armed moves to the active home pose `(0°, home_tilt_deg)` (`40°` by default). Clicking **STOP**, setting `armed:=false`, or pressing Ctrl-C disarms tracking, parks horizontally at `(0°, 0°)` via `T=133` and `T=132` `(0, 0)` (LED off), and flushes the UART and ROS state before shutdown.
- **First hardware smoke test (before widening to `±90°`):** Launch with a tiny `±5°` envelope (`pan_min_deg:=-5.0 pan_max_deg:=5.0 tilt_min_deg:=-5.0 tilt_max_deg:=5.0`) while watching the rover and confirm a small step moves ~2° (not to an end-stop) and that `T=132` `IO5` controls the head LED.

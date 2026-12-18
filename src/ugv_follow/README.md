# ugv_follow: person-following rover (turret + wheels) with Vosk voice override

**This moves both the wheels and the pan-tilt turret.** Per `AGENTS.md`: pass simulation tests first (`./scripts/sim.sh test`), and run on hardware only while the person with the rover watches (first run wheels-off or with clear floor space and a hand near the power switch).

## Architecture & UART ownership

On the Waveshare UGV Rover, wheel drive (`T=1`), pan-tilt gimbal (`T=133`), and head LED (`T=132`) share `/dev/ttyTHS1` (and `ugv_driver`'s gimbal topic uses `T=141` joystick mode). `ugv_follow` therefore opens `/dev/ttyTHS1` directly with `exclusive=True` (`TIOCEXCL`) and **must not** run alongside `ugv_bringup hardware.launch.py`, `ugv_turret`, or Waveshare's `app.py` (`fuser /dev/ttyTHS1` must be empty). Only `lidar.launch.py` (`/dev/ttyACM0` -> `/scan`) runs alongside it.

## Models on the rover (not committed to git)

- **YOLOX-S person detector** (Apache-2.0, OpenCV Zoo):
  `https://github.com/opencv/opencv_zoo/raw/main/models/object_detection_yolox/object_detection_yolox_2022nov.onnx`
  -> `~/ugv_jetson/models/object_detection_yolox_2022nov.onnx` (~125 ms at 416 px on Orin Nano CPU; falls back automatically to YuNet / Haar / HOG if absent).
- **Vosk small English STT** (Apache-2.0):
  `pip install vosk` + `https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip`
  -> `~/ugv_jetson/models/vosk/vosk-model-small-en-us-0.15` (restricted command grammar capturing from `plughw:0,0`, the pan-tilt Xitech USB Camera mic, and playing spoken acknowledgements via PulseAudio `paplay` / `plughw:1,0` on the Waveshare USB PnP speaker).

## 1. Laptop simulation & tests (no ROS, no rover)

```bash
./scripts/sim.sh test
PYTHONPATH=src/ugv_turret python3 -m ugv_follow.sim_world
```

## 2. Run on the rover

```bash
source ~/rover-env.sh && cd ~/jafar2
rm -rf build/ugv_turret install/ugv_turret build/ugv_follow install/ugv_follow
colcon build --packages-select ugv_turret ugv_follow && source install/setup.bash

# Confirm /dev/ttyTHS1 and /dev/video0 are free, battery > 10.5 V, charger unplugged:
fuser /dev/ttyTHS1 /dev/video0

# Start LiDAR (/scan) + person_follower + voice_node (starts DISARMED).
# NOTE: lidar.launch.py (ldlidar) MUST be publishing /scan — without fresh /scan messages,
# forward wheel motion is intentionally blocked by the LiDAR guard (mode='blocked').
ros2 launch ugv_bringup lidar.launch.py &
ros2 launch ugv_follow follow.launch.py                     # add wheels_enabled:=false for turret-only check
# Open http://<rover IP>:8093/ to verify live person detection + voice log while DISARMED.

# Only with human watching the rover:
ros2 param set /person_follower armed true                  # GO (cap 0.60 m/s)
ros2 param set /person_follower armed false                 # STOP (zeroes wheels first, centres turret, LED off)
```

## Voice commands (always override following)

| Spoken phrase | Action | Spoken ack |
|---|---|---|
| `"stop"` / `"halt"` / `"freeze"` / `"wait"` | Immediate stop (acts on partial Vosk result for ~0.15 s latency); pauses following until `"follow me"` | `"stopped"` |
| `"follow me"` / `"come here"` | Resumes autonomous person following (when armed) | `"following"` |
| `"forward"` / `"go forward"` | Timed 1.0 s forward nudge at `0.30 m/s` (still LiDAR-guarded), then holds | `"forward"` |
| `"left"` / `"turn left"` | Timed 1.0 s left turn in place (`0.8 rad/s`), then holds | `"left"` |
| `"right"` / `"turn right"` | Timed 1.0 s right turn in place (`-0.8 rad/s`), then holds | `"right"` |
| `"faster"` / `"slower"` | Adjusts speed cap by `±0.10 m/s` within `[0.10, 0.60] m/s` | `"faster"` / `"slower"` |
| `"disarm"` / `"sleep"` / `"shut down"` | Full disarm: zeroes wheels, parks turret at `(0°, 0°)`, LED off | `"disarmed"` |

Half-duplex deafening suppresses non-stop commands while the rover speaks its one-word acknowledgement, **except stop words (`"stop"`, `"halt"`, `"freeze"`, `"wait"`), which remain active even during speaker playback** (`"stopped"` is not in `STOP_WORDS`, so it cannot self-trigger).

**Demo & network notes:**
- Voice commands are picked up from **anyone speaking in the room** (mitigated by the restricted phrase grammar; brief spectators before arming). `/voice_cmd` only accepts allow-listed spoken commands (never `arm`), and `voice_node` publishes a 1 Hz `/voice_heartbeat` so the UI shows `voice=offline` if the mic stream dies.
- `/voice_cmd` is an unauthenticated ROS 2 `std_msgs/String` topic on the active `ROS_DOMAIN_ID`, and `:8093` exposes unauthenticated `POST /stop`, `POST /center`, and `POST /cmd`. By default (`web_drive:=false`), the web Rover Control toolbar exposes only **stop/slow** controls (`⏹ Stop Rover` wheel-pause keeping camera/turret live, `− Slower`, and `Disarm All`). Pass `web_drive:=true` only on a trusted private demo network to enable web motion/arm buttons (with confirmation prompt on `Arm Rover`).

## Safety envelope

- **Starts disarmed:** zero UART traffic until `armed:=true` (and stays disarmed with a `fuser` hint if `/dev/ttyTHS1` cannot be locked).
- **Speed & acceleration limits:** default cap `0.60 m/s` (hard ceiling `0.80 m/s`), never reverses (`linear >= 0`), max accel `0.6 m/s²`, max turn `0.8 rad/s`, target distance `1.20 m`.
- **LiDAR front guard (`forward_offset_deg = -90°`):** braking-distance speed curve down to a hard stop at `0.40 m`; stale or missing `/scan` (`> 0.5 s`) clamps forward wheel speed to `0.0 m/s`.
- **Stale camera & loop watchdogs:** camera frames older than `0.5 s` clear detections (`camera stalled`), 20 Hz wheel keepalive zeroes wheels if detector age `> 0.35 s`, and an independent watchdog zeroes wheels if the ROS timer stalls `> 0.5 s`.
- **Stop order:** web **STOP**, `armed:=false`, `"disarm"`, or Ctrl-C always sends `T=1 (0, 0)` twice **before** parking the turret at `(0°, 0°)`.

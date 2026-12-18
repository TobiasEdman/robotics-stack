"""ROS 2 node: person-following rover (wheels + pan-tilt turret) with voice override.

Safety contract (AGENTS.md / docs/follow.md):
- Owns /dev/ttyTHS1 exclusively (opened with exclusive=True). Do NOT run ugv_driver
  (hardware.launch.py), ugv_turret or Waveshare's app.py at the same time.
- Starts DISARMED: writes nothing to the UART until ``armed`` is set true.
- Wheels move only while armed, only forward (never reverses), capped at ``follow_speed``
  (default 0.60 m/s, hard ceiling 0.80), slew-limited, and limited by the LiDAR front guard.
- Wheel commands are re-sent at 20 Hz and zeroed if the detector stalls (>0.35 s); a
  separate watchdog thread zeroes the wheels if the main loop stalls (>0.5 s).
- Voice always wins: "stop" halts at once (and following stays paused until "follow me").
- STOP button, ``armed:=false``, SIGINT/SIGTERM: zero wheels first, then centre turret.
"""
from __future__ import annotations

import json
import signal
import threading
import time
from typing import Optional


def main(args=None) -> None:
    import rclpy
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from ugv_turret.detector import PersonDetector, annotate_and_encode_jpeg
    from ugv_turret.esp32_protocol import Esp32SerialLink, command_to_wire_messages
    from ugv_turret.server import STOP_FAILED_HINT, TurretWebServer
    from ugv_turret.tracker import TurretConfig, TurretTracker

    from . import commands as C
    from .camera import Camera
    from .controller import FollowCommand, FollowConfig, FollowController, front_min_m, safe_speed_limit
    from .drive_protocol import build_drive, build_stop, twist_to_wheels

    class FollowNode(Node):
        def __init__(self) -> None:
            super().__init__("person_follower")
            d = self.declare_parameter
            d("armed", False)
            d("wheels_enabled", True)
            d("web_drive", False)
            d("voice_expected", True)
            d("host", "0.0.0.0")
            d("port", 8093)
            d("serial_port", "/dev/ttyTHS1")
            d("baud_rate", 115200)
            d("gimbal_acc", 10)
            d("camera_device", "/dev/video0")
            d("camera_width", 640)
            d("camera_height", 480)
            d("detector", "auto")
            d("model_dir", "")
            d("min_score", 0.40)
            d("scan_topic", "/scan")
            d("voice_topic", "/voice_cmd")
            d("voice_heartbeat_topic", "/voice_heartbeat")
            d("follow_speed", 0.60)
            d("follow_dist_m", 1.20)
            d("override_speed", 0.30)
            d("forward_offset_deg", -90.0)
            d("fx_px", 457.0)
            d("person_width_m", 0.50)
            d("pan_min_deg", -90.0)
            d("pan_max_deg", 90.0)
            d("tilt_min_deg", -20.0)
            d("tilt_max_deg", 45.0)
            d("home_tilt_deg", 40.0)
            g = lambda n: self.get_parameter(n).value  # noqa: E731

            self.tcfg = TurretConfig(
                pan_min_deg=float(g("pan_min_deg")), pan_max_deg=float(g("pan_max_deg")),
                tilt_min_deg=float(g("tilt_min_deg")), tilt_max_deg=float(g("tilt_max_deg")),
                home_tilt_deg=float(g("home_tilt_deg")), min_score=float(g("min_score")),
            )
            self.fcfg = FollowConfig(
                max_speed=float(g("follow_speed")), follow_dist_m=float(g("follow_dist_m")),
                override_speed=min(float(g("override_speed")), float(g("follow_speed"))),
                forward_offset_deg=float(g("forward_offset_deg")),
                fx_px=float(g("fx_px")), person_width_m=float(g("person_width_m")),
                image_width_px=float(g("camera_width")),
            )
            self._lock = threading.RLock()
            self._wheels_enabled = bool(g("wheels_enabled"))
            self._web_drive = bool(g("web_drive"))
            self._voice_expected = bool(g("voice_expected"))
            self._boot_t = time.monotonic()
            self.tracker = TurretTracker(self.tcfg)
            self.ctl = FollowController(self.fcfg)
            self._link = Esp32SerialLink(str(g("serial_port")), int(g("baud_rate")))
            self._acc = max(1, min(100, int(g("gimbal_acc"))))
            self.detector = PersonDetector(
                backend=str(g("detector")), model_dir=str(g("model_dir")) or None, min_score=self.tcfg.min_score
            )
            self.camera = Camera(str(g("camera_device")), int(g("camera_width")), int(g("camera_height")),
                                 log=lambda s: self.get_logger().info(s))

            self._front: Optional[float] = None
            self._scan_t: Optional[float] = None
            self._wheel = (0.0, 0.0, 0.0)  # linear, angular, stamp
            self._wheel_nonzero = False
            self._last_tick = time.monotonic()
            self._last_proc_t: Optional[float] = None
            self._last_frame_stamp = 0.0
            self._last_gimbal: Optional[tuple] = None
            self._last_gimbal_t = 0.0
            self._hw_error = ""
            self._last_voice = ""
            self._voice_hb_t: Optional[float] = None
            self._status = "disarmed"

            self.create_subscription(LaserScan, str(g("scan_topic")), self._on_scan, qos_profile_sensor_data)
            self.create_subscription(String, str(g("voice_topic")), self._on_voice, 10)
            self.create_subscription(String, str(g("voice_heartbeat_topic")), self._on_voice_hb, 10)
            self.state_pub = self.create_publisher(String, "/person_follower/state", 10)
            self.server = TurretWebServer(
                str(g("host")), int(g("port")), title="Person follower", sim_mode=False,
                on_stop=self.on_stop_http, on_center=self.on_center_http, on_cmd=self.on_cmd_http,
            )
            self.server.start()
            self.add_on_set_parameters_callback(self._on_params)
            self.create_timer(0.05, self._wheel_tick)
            self._halt_evt = threading.Event()
            threading.Thread(target=self._detect_loop, name="follow-detect", daemon=True).start()
            threading.Thread(target=self._watchdog, name="follow-watchdog", daemon=True).start()
            self.get_logger().warn(
                f"person_follower ready (DISARMED): cam={self.camera.device}, detector={self.detector.backend}, "
                f"speed cap {self.fcfg.max_speed:.2f} m/s, wheels_enabled={self._wheels_enabled}, "
                f"web_drive={self._web_drive}, web port {self.server.port}. "
                "Arm: ros2 param set /person_follower armed true"
            )

        # ----------------------------------------------------------------- inputs
        def _on_scan(self, msg: LaserScan) -> None:
            front = front_min_m(msg.angle_min, msg.angle_increment, list(msg.ranges), self.fcfg)
            with self._lock:
                self._front, self._scan_t = front, time.monotonic()

        def _scan_state(self, now: float) -> tuple[Optional[float], Optional[float]]:
            with self._lock:
                age = None if self._scan_t is None else now - self._scan_t
                return self._front, age

        def _on_voice_hb(self, _msg: String) -> None:
            with self._lock:
                self._voice_hb_t = time.monotonic()

        def _apply_command(self, cmd: str, source: str) -> tuple[bool, str]:
            allowed, reason = C.validate_command_source(cmd, source, web_drive=self._web_drive)
            if not allowed:
                self.get_logger().warn(f"{source.upper()}: rejected {cmd!r} ({reason})")
                return False, reason
            now = time.monotonic()
            with self._lock:
                self._last_voice = f"{source}:{cmd}" if source != "voice" else cmd
                if cmd == C.STOP:
                    self.ctl.stop()
                    ok = self._send_wheels_now(0.0, 0.0) if self.ctl.armed else True
                    self.get_logger().warn(f"{source.upper()}: stop rover wheels (following paused; turret & camera stay live)")
                    return (True, "") if ok else (False, self._hw_error or "UART write failed")
                if cmd == C.DISARM:
                    return self._disarm_all(f"{source} disarm")
                if cmd == "arm":
                    try:
                        self._link.open()
                    except Exception as exc:
                        msg = f"Cannot open {self._link.port} ({exc}); check `fuser {self._link.port}`"
                        self.get_logger().error(msg)
                        return False, msg
                    self.tracker.arm()
                    self.ctl.arm()
                    try:
                        self.set_parameters([Parameter("armed", value=True)])
                    except Exception:
                        pass
                    self.get_logger().warn(f"{source.upper()}: person_follower ARMED (cap {self.ctl.speed_cap:.2f} m/s)")
                    return True, ""
                if not self.ctl.armed:
                    msg = f"Rover is disarmed (click 'Arm Rover' or set armed:=true first)"
                    self.get_logger().info(f"{source} '{cmd}' ignored: not armed")
                    return False, msg
                if cmd == C.FOLLOW:
                    self.ctl.follow()
                    self.get_logger().warn(f"{source.upper()}: follow me")
                    return True, ""
                if cmd == C.FORWARD:
                    self.ctl.manual(self.fcfg.override_speed, 0.0, now)
                    return True, ""
                if cmd == C.LEFT:
                    self.ctl.manual(0.0, self.fcfg.override_turn, now)
                    return True, ""
                if cmd == C.RIGHT:
                    self.ctl.manual(0.0, -self.fcfg.override_turn, now)
                    return True, ""
                if cmd == C.FASTER:
                    self.get_logger().warn(f"{source.upper()}: speed cap {self.ctl.faster():.2f} m/s")
                    return True, ""
                if cmd == C.SLOWER:
                    self.get_logger().warn(f"{source.upper()}: speed cap {self.ctl.slower():.2f} m/s")
                    return True, ""
                return False, f"Unknown command: {cmd}"

        def _on_voice(self, msg: String) -> None:
            self._apply_command((msg.data or "").strip().lower(), "voice")

        def on_cmd_http(self, cmd: str) -> tuple[bool, str]:
            return self._apply_command(cmd, "web")

        # ------------------------------------------------------------------- UART
        def _send(self, payload: dict) -> None:
            self._link.send(payload)

        def _send_wheels_now(self, lin: float, ang: float) -> bool:
            if not self._wheels_enabled:
                return True
            try:
                left, right = twist_to_wheels(lin, ang)
                self._send(build_drive(left, right))
                self._wheel_nonzero = abs(lin) > 1e-3 or abs(ang) > 1e-3
                self._wheel = (lin, ang, time.monotonic())
                return True
            except Exception as exc:
                self._hw_error = f"UART error ({self._link.port}): {exc}"
                self.get_logger().error(self._hw_error)
                return False

        def _zero_wheels(self) -> bool:
            ok = True
            for _ in range(2):
                try:
                    self._send(build_stop())
                except Exception as exc:
                    ok = False
                    self._hw_error = f"UART error ({self._link.port}): {exc}"
            self._wheel = (0.0, 0.0, time.monotonic())
            self._wheel_nonzero = False
            return ok

        def _publish_gimbal(self, cmd, *, force: bool = False) -> tuple[bool, str]:
            now = time.monotonic()
            sig = (round(cmd.pan_deg, 2), round(cmd.tilt_deg, 2), int(cmd.led_head))
            if not force and sig == self._last_gimbal and now - self._last_gimbal_t < 1.0:
                return True, ""
            try:
                for payload in command_to_wire_messages(cmd, acc=self._acc):
                    self._send(payload)
            except Exception as exc:
                self._hw_error = f"ESP32 UART error ({self._link.port}): {exc}"
                self.get_logger().error(self._hw_error)
                return False, self._hw_error
            self._last_gimbal, self._last_gimbal_t = sig, now
            return True, ""

        # ---------------------------------------------------------------- arming
        def _disarm_all(self, why: str) -> tuple[bool, str]:
            """Zero the wheels FIRST, then centre the turret and light off."""
            with self._lock:
                self.ctl.disarm()
                wheels_ok = self._zero_wheels() if self._link_opened() else True
                tcmd = self.tracker.stop()
                ok, err = self._publish_gimbal(tcmd, force=True) if self._link_opened() else (True, "")
                self._status = f"stopped ({why})"
                self._publish_state(tcmd, [], None)
            try:
                self.set_parameters([Parameter("armed", value=False)])
            except Exception:
                pass
            self.get_logger().warn(f"DISARMED ({why}): wheels zeroed, turret centred, LED off")
            if not wheels_ok or not ok:
                return False, f"{STOP_FAILED_HINT} ({self._hw_error or err})"
            return True, ""

        def _link_opened(self) -> bool:
            return getattr(self._link, "_ser", None) is not None

        def _on_params(self, params) -> SetParametersResult:
            for p in params:
                if p.name != "armed":
                    continue
                with self._lock:
                    if bool(p.value):
                        try:
                            self._link.open()
                        except Exception as exc:
                            msg = (f"Cannot open {self._link.port} ({exc}); check `fuser {self._link.port}` "
                                   "(stop ugv_driver / ugv_turret / app.py). Staying DISARMED.")
                            self.get_logger().error(msg)
                            return SetParametersResult(successful=False, reason=msg)
                        self.tracker.arm()
                        self.ctl.arm()
                        self.get_logger().warn(f"person_follower ARMED (cap {self.ctl.speed_cap:.2f} m/s)")
                    elif self.ctl.armed or self.tracker.armed:
                        tcmd = self.tracker.stop()
                        self.ctl.disarm()
                        if self._link_opened():
                            self._zero_wheels()
                            self._publish_gimbal(tcmd, force=True)
                        self.get_logger().warn("person_follower DISARMED: wheels zeroed, turret centred")
            return SetParametersResult(successful=True)

        def on_stop_http(self) -> tuple[bool, str]:
            return self._disarm_all("web STOP")

        def on_center_http(self) -> tuple[bool, str]:
            with self._lock:
                if not self.tracker.armed:
                    return False, "Not armed"
                ok, err = self._publish_gimbal(self.tracker.center(), force=True)
            return (True, "") if ok else (False, f"Center failed ({err})")

        # ------------------------------------------------------------ control loop
        def _detect_loop(self) -> None:
            while not self._halt_evt.is_set():
                frame, stamp = self.camera.latest()
                now = time.monotonic()
                if frame is None:
                    self._process([], None, now, stalled_age=None)
                    time.sleep(0.1)
                    continue
                if stamp == self._last_frame_stamp:
                    age = now - stamp
                    if age > 0.5:
                        self._process([], frame, now, stalled_age=age)
                        time.sleep(0.1)
                    else:
                        time.sleep(0.01)
                    continue
                self._last_frame_stamp = stamp
                try:
                    dets = self.detector.detect(frame)
                    self._process(dets, frame, time.monotonic(), stalled_age=None)
                except Exception as exc:
                    self.get_logger().error(f"detect/process error: {exc}")
                    with self._lock:
                        self.ctl.stop()
                        self._wheel = (0.0, 0.0, time.monotonic())
                    time.sleep(0.2)

        def _process(self, dets, frame, now: float, *, stalled_age: Optional[float] = None) -> None:
            with self._lock:
                dt = 0.0 if self._last_proc_t is None else now - self._last_proc_t
                self._last_proc_t = now
                tcmd = self.tracker.step(dets, dt, now)
                armed = self.tracker.armed
                front, scan_age = self._scan_state(now)
                if self._wheels_enabled:
                    fcmd = self.ctl.step(self.tracker.last_target, self.tracker.pan_deg, front, scan_age, now, dt)
                else:
                    fcmd = FollowCommand(0.0, 0.0, "turret-only")
                if armed:
                    self._wheel = (fcmd.linear, fcmd.angular, now)
                    ok, err = self._publish_gimbal(tcmd)
                    if not ok:
                        self.ctl.stop()
                dist = f"{fcmd.dist_m:.2f} m" if fcmd.dist_m else "-"
                fr = f"{front:.2f} m" if front is not None else "clear"
                cam_note = f"camera stalled ({stalled_age:.1f} s) · " if stalled_age is not None else ""
                voice_stale = self._voice_expected and (
                    (self._voice_hb_t is None and (now - self._boot_t) > 4.0)
                    or (self._voice_hb_t is not None and (now - self._voice_hb_t) > 3.5)
                )
                if voice_stale:
                    voice_note = " · voice=offline"
                elif self._last_voice:
                    voice_note = f" · voice={self._last_voice}"
                else:
                    voice_note = ""
                self._status = (f"{cam_note}{fcmd.mode} v={fcmd.linear:.2f} w={fcmd.angular:+.2f} dist={dist} "
                                f"front={fr} cap={self.ctl.speed_cap:.2f} cam={self.camera.device}{voice_note}"
                                + (f" ({fcmd.reason})" if fcmd.reason else "") + (f" · {self._hw_error}" if self._hw_error else ""))
                selected = self.tracker.last_target
            self._publish_state(tcmd, dets, fcmd)
            if frame is not None:
                jpg = annotate_and_encode_jpeg(frame, dets, selected, tcmd, self.tcfg.deadband, armed)
                if jpg:
                    self.server.update_frame(jpg)

        def _wheel_tick(self) -> None:
            """20 Hz keepalive: resend the latest wheel command, re-checking staleness + LiDAR."""
            now = time.monotonic()
            self._last_tick = now
            with self._lock:
                if not (self.ctl.armed and self._wheels_enabled):
                    return
                lin, ang, stamp = self._wheel
                if now - stamp > 0.35:
                    lin = ang = 0.0
                front, scan_age = self._scan_state(now)
                if scan_age is None or scan_age > self.fcfg.scan_timeout_s:
                    lin = ang = 0.0
                else:
                    lin = min(lin, safe_speed_limit(front, self.fcfg))
                if not self._send_wheels_now(lin, ang):
                    self.ctl.stop()

        def _watchdog(self) -> None:
            while not self._halt_evt.is_set():
                time.sleep(0.1)
                if self._wheel_nonzero and time.monotonic() - self._last_tick > 0.5:
                    try:
                        self._send(build_stop())
                        self._wheel_nonzero = False
                        self.get_logger().error("watchdog: control loop stalled, wheels zeroed")
                    except Exception:
                        pass

        def _publish_state(self, tcmd, dets, fcmd) -> None:
            payload = {
                "armed": self.tracker.armed,
                "can_web_drive": self._web_drive,
                "camera_device": self.camera.device,
                "pan_limits": [self.tcfg.pan_min_deg, self.tcfg.pan_max_deg],
                "tilt_limits": [self.tcfg.tilt_min_deg, self.tcfg.tilt_max_deg],
                "deadband": self.tcfg.deadband,
                "detector": self.detector.backend,
                "detections": [x.to_dict() for x in dets],
                "target": self.tracker.last_target.to_dict() if self.tracker.last_target else None,
                "status": self._status,
                **tcmd.to_dict(),
            }
            if fcmd is not None:
                payload["follow"] = {
                    "mode": fcmd.mode, "linear": fcmd.linear, "angular": fcmd.angular,
                    "dist_m": fcmd.dist_m, "speed_cap": fcmd.speed_cap, "front_m": fcmd.front_m,
                }
            self.server.update_state(**payload)
            msg = String()
            msg.data = json.dumps(payload)
            self.state_pub.publish(msg)

        def shutdown_safe(self) -> None:
            self._halt_evt.set()
            with self._lock:
                try:
                    self.ctl.disarm()
                    if self._link_opened():
                        self._zero_wheels()
                        tcmd = self.tracker.stop()
                        self._publish_gimbal(tcmd, force=True)
                except Exception:
                    pass
            time.sleep(0.15)
            self.camera.close()
            self._link.close()
            self.server.stop()

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FollowNode()
    stop_evt = threading.Event()

    def _handle_sig(_sig, _frame) -> None:
        stop_evt.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)
    try:
        while rclpy.ok() and not stop_evt.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.shutdown_safe()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

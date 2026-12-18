"""ROS 2 node: pan-tilt turret person tracker + live web view (port 8093).

Safety contract (AGENTS.md & docs/turret.md):
- Never sends T=1 (wheel drive) or publishes /cmd_vel: wheels stay stationary.
- Uses T=133 (CMD_GIMBAL_CTRL_SIMPLE, absolute degrees) and T=132 (LED PWM) directly
  over UART (/dev/ttyTHS1) — NEVER T=141 (joystick command). Do not run
  ugv_bringup hardware.launch.py at the same time (exclusive UART access).
- Starts DISARMED (armed=False): writes nothing to /dev/ttyTHS1 until armed.
- Stop (web STOP button, armed:=false, or Ctrl-C) is a motion command that disarms,
  returns the turret to centre (0°, 0°) via T=133, and turns the head LED off (0).
"""
from __future__ import annotations

import json
import signal
import threading
import time
from typing import Optional

DEFAULT_SEND_MODULE_INIT = False
DEFAULT_MAX_FRAME_AGE_SEC = 0.5


def initial_arm_wire_messages(send_module_init: bool = DEFAULT_SEND_MODULE_INIT) -> list[dict]:
    """Return any one-time init messages emitted before the first armed gimbal command."""
    if send_module_init:
        from .esp32_protocol import build_module_pan_tilt

        return [build_module_pan_tilt()]
    return []


def classify_camera_frame(
    frame,
    frame_time: Optional[float],
    seq: int,
    last_seq: int,
    now: float,
    max_age_sec: float = DEFAULT_MAX_FRAME_AGE_SEC,
) -> tuple[str, float]:
    """Classify the camera buffer as ``'none'``, ``'stalled'``, ``'repeat'``, or ``'new'``."""
    if frame is None or frame_time is None:
        return "none", 0.0
    age = max(0.0, float(now) - float(frame_time))
    if age > max_age_sec:
        return "stalled", age
    if seq == last_seq:
        return "repeat", age
    return "new", age


def main(args=None) -> None:
    import cv2
    import rclpy
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    from .detector import PersonDetector, annotate_and_encode_jpeg
    from .esp32_protocol import (
        Esp32SerialLink,
        build_module_pan_tilt,
        command_to_wire_messages,
    )
    from .server import STOP_FAILED_HINT, TurretWebServer
    from .tracker import TurretCommand, TurretConfig, TurretTracker

    class TurretTrackerNode(Node):
        def __init__(self) -> None:
            super().__init__("turret_tracker")
            self.declare_parameter("armed", False)
            self.declare_parameter("host", "0.0.0.0")
            self.declare_parameter("port", 8093)
            self.declare_parameter("serial_port", "/dev/ttyTHS1")
            self.declare_parameter("baud_rate", 115200)
            self.declare_parameter("gimbal_acc", 10)
            self.declare_parameter("send_module_init", DEFAULT_SEND_MODULE_INIT)
            self.declare_parameter("resend_sec", 1.0)
            self.declare_parameter("camera_device", "/dev/video0")
            self.declare_parameter("camera_width", 640)
            self.declare_parameter("camera_height", 480)
            self.declare_parameter("max_frame_age_sec", DEFAULT_MAX_FRAME_AGE_SEC)
            self.declare_parameter("rate_hz", 10.0)
            self.declare_parameter("detector", "auto")
            self.declare_parameter("model_dir", "")
            self.declare_parameter("pan_min_deg", -90.0)
            self.declare_parameter("pan_max_deg", 90.0)
            self.declare_parameter("tilt_min_deg", -20.0)
            self.declare_parameter("tilt_max_deg", 45.0)
            self.declare_parameter("home_tilt_deg", 40.0)
            self.declare_parameter("max_speed_deg_s", 60.0)
            self.declare_parameter("servo_speed", 60)
            self.declare_parameter("kp_pan", 210.0)
            self.declare_parameter("kp_tilt", 160.0)
            self.declare_parameter("deadband", 0.06)
            self.declare_parameter("lock_error", 0.14)
            self.declare_parameter("lost_center_sec", 3.0)
            self.declare_parameter("min_score", 0.5)
            self.declare_parameter("led_idle", 0)
            self.declare_parameter("led_searching", 40)
            self.declare_parameter("led_locked", 200)
            self.declare_parameter("pan_sign", 1.0)
            self.declare_parameter("tilt_sign", 1.0)

            g = lambda n: self.get_parameter(n).value  # noqa: E731
            self.cfg = TurretConfig(
                pan_min_deg=float(g("pan_min_deg")),
                pan_max_deg=float(g("pan_max_deg")),
                tilt_min_deg=float(g("tilt_min_deg")),
                tilt_max_deg=float(g("tilt_max_deg")),
                home_tilt_deg=float(g("home_tilt_deg")),
                max_speed_deg_s=float(g("max_speed_deg_s")),
                servo_speed=int(g("servo_speed")),
                kp_pan=float(g("kp_pan")),
                kp_tilt=float(g("kp_tilt")),
                deadband=float(g("deadband")),
                lock_error=float(g("lock_error")),
                lost_center_sec=float(g("lost_center_sec")),
                min_score=float(g("min_score")),
                led_idle=int(g("led_idle")),
                led_searching=int(g("led_searching")),
                led_locked=int(g("led_locked")),
                pan_sign=float(g("pan_sign")),
                tilt_sign=float(g("tilt_sign")),
            )
            self._lock = threading.RLock()
            self._gimbal_acc = max(1, min(100, int(g("gimbal_acc"))))
            self._send_module_init = bool(g("send_module_init"))
            self._module_initialized = False
            self._resend_sec = max(0.1, float(g("resend_sec")))
            self._link = Esp32SerialLink(str(g("serial_port")), int(g("baud_rate")))
            self.tracker = TurretTracker(self.cfg)
            if bool(g("armed")):
                self.tracker.arm()

            self.detector = PersonDetector(
                backend=str(g("detector")),
                model_dir=str(g("model_dir")) or None,
                min_score=self.cfg.min_score,
            )
            self._camera_dev = str(g("camera_device"))
            self._max_frame_age_sec = max(0.1, float(g("max_frame_age_sec")))
            self._cam_lock = threading.Lock()
            self._latest_frame = None
            self._latest_frame_time: Optional[float] = None
            self._latest_frame_seq: int = 0
            self._last_proc_seq: int = -1
            self._last_cmd: Optional[TurretCommand] = None
            self._cam_stop = threading.Event()
            self._cam_thread = None
            if hasattr(cv2, "CAP_V4L2"):
                self._cap = cv2.VideoCapture(self._camera_dev, cv2.CAP_V4L2)
            else:
                self._cap = cv2.VideoCapture(self._camera_dev)
            if self._cap.isOpened():
                if hasattr(cv2, "VideoWriter_fourcc"):
                    self._cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(g("camera_width")))
                self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(g("camera_height")))
                if hasattr(cv2, "CAP_PROP_BUFFERSIZE"):
                    self._cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                actual_w = int(self._cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                actual_h = int(self._cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                self.get_logger().info(f"opened camera {self._camera_dev} at {actual_w}x{actual_h} (V4L2)")
                self._cam_thread = threading.Thread(target=self._camera_loop, name="turret-cam", daemon=True)
                self._cam_thread.start()
            else:
                self.get_logger().warn(f"could not open camera {self._camera_dev}; waiting for frames")

            # Telemetry only (NO /cmd_vel and NO /ugv_driver/gimbal/cmd T=141).
            self.state_pub = self.create_publisher(String, "/ugv_turret/state", 10)

            self.server = TurretWebServer(
                str(g("host")),
                int(g("port")),
                title="Pan-tilt turret tracker",
                sim_mode=False,
                on_stop=self.on_stop_http,
                on_center=self.on_center_http,
            )
            self.server.start()
            self.add_on_set_parameters_callback(self._on_params)

            self._last_t: Optional[float] = None
            self._last_sent_cmd: Optional[tuple[float, float, int]] = None
            self._last_sent_time: float = 0.0
            self._last_hw_error: str = ""
            period = 1.0 / max(1.0, float(g("rate_hz")))
            self.create_timer(period, self._tick)
            self.get_logger().warn(
                f"turret_tracker ready ({'ARMED' if self.tracker.armed else 'DISARMED'}), "
                f"uart={self._link.port} (T=133/T=132), detector={self.detector.backend}, "
                f"web port {self.server.port}. Arm: ros2 param set /turret_tracker armed true"
            )

        def _publish_hw(self, cmd: TurretCommand, *, force: bool = False) -> tuple[bool, str]:
            now = time.monotonic()
            sig = (round(cmd.pan_deg, 2), round(cmd.tilt_deg, 2), int(cmd.led_head))
            if not force and sig == self._last_sent_cmd and (now - self._last_sent_time) < self._resend_sec:
                return True, ""
            try:
                if self._send_module_init and not self._module_initialized:
                    self._link.send(build_module_pan_tilt())
                    self._module_initialized = True
                for payload in command_to_wire_messages(cmd, acc=self._gimbal_acc):
                    self._link.send(payload)
            except Exception as exc:
                self._last_hw_error = f"ESP32 UART error ({self._link.port}): {exc}"
                self.get_logger().error(self._last_hw_error)
                return False, self._last_hw_error
            self._last_sent_cmd = sig
            self._last_sent_time = now
            self._last_hw_error = ""
            return True, ""

        def _publish_state(self, cmd: TurretCommand, dets: list, status: str) -> None:
            payload = {
                "armed": self.tracker.armed,
                "pan_limits": [self.cfg.pan_min_deg, self.cfg.pan_max_deg],
                "tilt_limits": [self.cfg.tilt_min_deg, self.cfg.tilt_max_deg],
                "deadband": self.cfg.deadband,
                "detector": self.detector.backend,
                "detections": [d.to_dict() for d in dets],
                "target": self.tracker.last_target.to_dict() if self.tracker.last_target else None,
                "status": status,
                **cmd.to_dict(),
            }
            self.server.update_state(**payload)
            msg = String()
            msg.data = json.dumps(payload)
            self.state_pub.publish(msg)

        def _on_params(self, params) -> SetParametersResult:
            for p in params:
                if p.name == "armed":
                    with self._lock:
                        if bool(p.value):
                            try:
                                self._link.open()
                            except Exception as exc:
                                msg = (
                                    f"Cannot open {self._link.port} ({exc}); "
                                    f"check `fuser {self._link.port}` (stop ugv_driver/app.py). Staying DISARMED."
                                )
                                self._last_hw_error = msg
                                self.get_logger().error(msg)
                                return SetParametersResult(successful=False, reason=msg)
                            self.tracker.arm()
                            self.get_logger().warn("turret_tracker ARMED")
                        else:
                            cmd = self.tracker.stop()
                            ok, err = self._publish_hw(cmd, force=True)
                            self._publish_state(cmd, [], "stopped (disarmed)" if ok else err)
                            self.get_logger().warn("turret_tracker DISARMED: centred (0, 0) via T=133, LED off")
            return SetParametersResult(successful=True)

        def on_stop_http(self) -> tuple[bool, str]:
            with self._lock:
                cmd = self.tracker.stop()
                ok, err = self._publish_hw(cmd, force=True)
                self._publish_state(cmd, [], "stopped from web interface" if ok else err)
            try:
                self.set_parameters([Parameter("armed", value=False)])
            except Exception as exc:
                self.get_logger().warn(f"could not sync ROS armed param after STOP: {exc}")
            if not ok:
                return False, f"{STOP_FAILED_HINT} ({err})"
            self.get_logger().warn("STOP from web interface: turret disarmed, centred (0, 0) via T=133, LED off")
            return True, ""

        def on_center_http(self) -> tuple[bool, str]:
            with self._lock:
                if not self.tracker.armed:
                    return False, "Turret is disarmed; arm with `ros2 param set /turret_tracker armed true` first"
                cmd = self.tracker.center()
                ok, err = self._publish_hw(cmd, force=True)
                self._publish_state(cmd, [], "centred" if ok else err)
            if not ok:
                return False, f"Center failed ({err})"
            return True, ""

        def _camera_loop(self) -> None:
            while not self._cam_stop.is_set() and self._cap.isOpened():
                ok, frame = self._cap.read()
                if ok and frame is not None:
                    stamp = time.monotonic()
                    with self._cam_lock:
                        self._latest_frame = frame
                        self._latest_frame_time = stamp
                        self._latest_frame_seq += 1
                else:
                    time.sleep(0.05)

        def _tick(self) -> None:
            now = time.monotonic()
            with self._cam_lock:
                frame = self._latest_frame
                ftime = self._latest_frame_time
                seq = self._latest_frame_seq
            fstate, age = classify_camera_frame(
                frame, ftime, seq, self._last_proc_seq, now, self._max_frame_age_sec
            )
            if fstate == "repeat":
                # Same fresh frame already processed: never double-integrate detections.
                with self._lock:
                    if self.tracker.armed and self._last_cmd is not None:
                        self._publish_hw(self._last_cmd)
                return

            if fstate == "new":
                self._last_proc_seq = seq
                dets = self.detector.detect(frame)
            else:
                dets = []

            with self._lock:
                dt = 0.0 if self._last_t is None else (now - self._last_t)
                self._last_t = now
                cmd = self.tracker.step(dets, dt, now)
                self._last_cmd = cmd
                armed = self.tracker.armed
                selected = self.tracker.last_target
                hw_err = ""
                if armed:
                    hw_ok, hw_err = self._publish_hw(cmd)
                    if not hw_ok:
                        hw_err = f" · {hw_err}"

            if fstate == "new":
                base_status = f"live ({self.detector.backend})"
            elif fstate == "stalled":
                base_status = f"camera stalled ({age:.1f} s)"
            else:
                base_status = f"no camera frame ({self._camera_dev})"
            self._publish_state(cmd, dets, base_status + hw_err)
            if frame is not None:
                jpg = annotate_and_encode_jpeg(frame, dets, selected, cmd, self.cfg.deadband, armed)
                if jpg:
                    self.server.update_frame(jpg)

        def shutdown_safe(self) -> None:
            with self._lock:
                was_armed = self.tracker.armed
                cmd = self.tracker.stop()
                if was_armed:
                    self._publish_hw(cmd, force=True)
                    self._publish_state(cmd, [], "shutdown: centred & disarmed")
            # Allow final ROS state and UART writes to flush before tearing down.
            try:
                if rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.05)
            except Exception:
                pass
            time.sleep(0.15)
            self._cam_stop.set()
            if self._cam_thread is not None:
                self._cam_thread.join(timeout=1.0)
            self._link.close()
            if self._cap.isOpened():
                self._cap.release()
            self.server.stop()

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = TurretTrackerNode()
    stop_evt = threading.Event()

    def _handle_sig(_sig, _frame) -> None:
        stop_evt.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)
    try:
        while rclpy.ok() and not stop_evt.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.shutdown_safe()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

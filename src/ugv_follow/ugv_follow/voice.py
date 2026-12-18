"""Offline voice control: Vosk (restricted grammar) -> /voice_cmd.

Runs on the rover, reading the USB microphone with ``arecord`` (no PulseAudio needed).

    ros2 run ugv_follow voice_node                       # publishes std_msgs/String on /voice_cmd
    python3 -m ugv_follow.voice --test                   # no ROS: print what it hears

Safety: a stop word in a *partial* result is acted on immediately (lowest latency), and
the recogniser is deaf while the rover speaks its one-word acknowledgement (half duplex),
so it can never trigger itself.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from typing import Callable, Optional

from .commands import ACK_TEXT, GRAMMAR_WORDS, VOSK_PHRASES, has_stop_word, parse_command, STOP

DEFAULT_MODEL = os.path.expanduser("~/ugv_jetson/models/vosk/vosk-model-small-en-us-0.15")
DEFAULT_DEVICE = "plughw:0,0"  # Xitech pan-tilt USB Camera microphone (ALSA fallback)
PULSE_SOURCE = "alsa_input.usb-Xitech_USB_Camera_20250606105-02.analog-stereo"
DEFAULT_SPEAKER_DEVICE = "plughw:1,0"  # Waveshare USB PnP Audio Device speaker
PULSE_SINK = "alsa_output.usb-Solid_State_System_Co._Ltd._USB_PnP_Audio_Device_000000000000-00.analog-stereo"
RATE = 16000
CHUNK_BYTES = 4000  # 0.125 s of 16 kHz mono S16


class Speaker:
    """Very short spoken acknowledgements through the rover's own speaker (espeak -> paplay/aplay)."""

    def __init__(
        self,
        device: str = DEFAULT_SPEAKER_DEVICE,
        enabled: bool = True,
        pulse_sink: str = PULSE_SINK,
    ) -> None:
        self.device = device
        self.enabled = enabled
        self.pulse_sink = pulse_sink
        self.busy_until = 0.0
        self._lock = threading.Lock()

    def say(self, text: str) -> None:
        if not self.enabled or not text:
            return
        self.busy_until = time.monotonic() + 1.2  # deaf window, refined when playback ends

        def _run() -> None:
            try:
                wav = subprocess.check_output(["espeak", "-s", "145", "--stdout", text],
                                              stderr=subprocess.DEVNULL, timeout=3)
                r = subprocess.run(["paplay", f"--device={self.pulse_sink}"], input=wav, timeout=5,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                if r.returncode != 0:
                    r = subprocess.run(["paplay"], input=wav, timeout=5,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                if r.returncode != 0:
                    subprocess.run(["aplay", "-q", "-D", self.device], input=wav, timeout=5,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except Exception:
                pass
            finally:
                self.busy_until = time.monotonic() + 0.35

        threading.Thread(target=_run, daemon=True).start()

    def deaf(self) -> bool:
        return time.monotonic() < self.busy_until


def _result_confidence(res_obj: dict) -> float:
    """Mean per-word Vosk confidence in ``0..1`` (defaults to ``1.0`` when word metadata absent)."""
    words = res_obj.get("result")
    if not isinstance(words, list) or not words:
        return 1.0
    confs = [float(w.get("conf", 1.0)) for w in words if isinstance(w, dict) and w.get("word") != "[unk]"]
    return (sum(confs) / len(confs)) if confs else 0.0


def process_audio_chunk(
    rec,
    data: bytes,
    *,
    deaf: bool,
    fired_partial_stop: bool,
    on_command: Callable[[str, str], None],
    rms: Optional[float] = None,
) -> bool:
    """Feed one PCM chunk to ``rec`` and fire ``on_command``; returns updated ``fired_partial_stop``.

    Safety invariant: ``STOP`` is NEVER gated by ``deaf``, ``rms``, or Vosk ``conf`` — any
    partial or final stop word fires immediately even at low volume or during speaker playback.
    Phrase grammar + ``conf >= 0.75`` apply strictly to non-stop commands.
    """
    if rec.AcceptWaveform(data):
        res_obj = json.loads(rec.Result())
        text = res_obj.get("text", "")
        conf = _result_confidence(res_obj)
        cmd = parse_command(text)
        if cmd is not None:
            if cmd == STOP:
                if not fired_partial_stop:
                    on_command(STOP, text)
            elif not deaf and conf >= 0.75:
                on_command(cmd, text)
        return False

    partial = json.loads(rec.PartialResult()).get("partial", "")
    if not fired_partial_stop and has_stop_word(partial):
        on_command(STOP, partial)
        return True
    return fired_partial_stop


def _open_capture_process(device: str, *, prefer_parec: bool = True):
    """Prefer PulseAudio ``parec`` when PulseAudio is active (avoids ALSA EBUSY races), else ``arecord``."""
    if prefer_parec and device in (DEFAULT_DEVICE, "pulse", "default") and shutil.which("parec"):
        cmd = ["parec", "--format=s16le", f"--rate={RATE}", "--channels=1", "--raw", "--latency-msec=80"]
        if device == DEFAULT_DEVICE:
            cmd.append(f"--device={PULSE_SOURCE}")
        return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0), " ".join(cmd[:2])
    cmd = ["arecord", "-q", "-D", device, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-t", "raw"]
    return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0), f"arecord ({device})"


def listen(
    on_command: Callable[[str, str], None],
    *,
    model_path: str = DEFAULT_MODEL,
    device: str = DEFAULT_DEVICE,
    stop_event: Optional[threading.Event] = None,
    speaker: Optional[Speaker] = None,
    log: Callable[[str], None] = print,
    on_level: Optional[Callable[[float], None]] = None,
    on_heartbeat: Optional[Callable[[], None]] = None,
) -> None:
    """Blocking loop. ``on_command(cmd, heard_text)`` is called once per recognised command."""
    from vosk import KaldiRecognizer, Model, SetLogLevel

    SetLogLevel(-1)
    stop_event = stop_event or threading.Event()
    model = Model(model_path)
    grammar = json.dumps(VOSK_PHRASES)
    rec = KaldiRecognizer(model, RATE, grammar)
    if hasattr(rec, "SetWords"):
        rec.SetWords(True)

    prefer_parec = True
    last_hb = 0.0
    while not stop_event.is_set():
        proc, desc = _open_capture_process(device, prefer_parec=prefer_parec)
        log(f"voice: listening via {desc}; phrases={len(VOSK_PHRASES) - 1}")
        fired_partial_stop = False
        got_bytes = False
        try:
            while not stop_event.is_set():
                data = proc.stdout.read(CHUNK_BYTES)
                if not data:
                    break
                got_bytes = True
                now = time.monotonic()
                if on_heartbeat is not None and (now - last_hb) >= 1.0:
                    last_hb = now
                    on_heartbeat()
                import array
                samples = array.array("h", data[: len(data) // 2 * 2])
                rms = ((sum(s * s for s in samples) / len(samples)) ** 0.5) if samples else 0.0
                if on_level is not None and samples:
                    on_level(rms)
                is_deaf = speaker is not None and speaker.deaf()
                fired_partial_stop = process_audio_chunk(
                    rec,
                    data,
                    deaf=is_deaf,
                    fired_partial_stop=fired_partial_stop,
                    on_command=on_command,
                    rms=rms,
                )
        finally:
            proc.terminate()
        if stop_event.is_set():
            break
        # Fall back to resampling ALSA plughw:0,0 (never raw hw:0,0) if parec exited without data.
        if not got_bytes and prefer_parec:
            prefer_parec = False
        log("voice: microphone stream ended; retrying in 1 s")
        time.sleep(1.0)


def main(args=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--test", action="store_true", help="no ROS: print recognised commands")
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--device", default=DEFAULT_DEVICE, help="ALSA capture device (default plughw:0,0 camera mic)")
    ap.add_argument("--speaker-device", default=DEFAULT_SPEAKER_DEVICE, help="Fallback ALSA playback device")
    ap.add_argument("--no-speak", action="store_true")
    ns, ros_args = ap.parse_known_args(args)
    speaker = Speaker(ns.speaker_device, enabled=not ns.no_speak)

    if ns.test:
        def show(cmd: str, text: str) -> None:
            print(f"heard {text!r} -> {cmd}", flush=True)
            speaker.say(ACK_TEXT.get(cmd, ""))

        try:
            listen(show, model_path=ns.model, device=ns.device, speaker=speaker)
        except KeyboardInterrupt:
            pass
        return

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    class VoiceNode(Node):
        def __init__(self) -> None:
            super().__init__("voice_node")
            self.declare_parameter("model", ns.model)
            self.declare_parameter("device", ns.device)
            self.declare_parameter("speaker_device", ns.speaker_device)
            self.declare_parameter("speak", not ns.no_speak)
            self.pub = self.create_publisher(String, "/voice_cmd", 10)
            self.hb_pub = self.create_publisher(String, "/voice_heartbeat", 10)
            self.speaker = Speaker(str(self.get_parameter("speaker_device").value), bool(self.get_parameter("speak").value))
            self.stop_evt = threading.Event()
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

        def _on_hb(self) -> None:
            msg = String()
            msg.data = "ok"
            self.hb_pub.publish(msg)

        def _on_cmd(self, cmd: str, text: str) -> None:
            msg = String()
            msg.data = cmd
            self.pub.publish(msg)
            self.get_logger().warn(f"heard {text!r} -> {cmd}")
            self.speaker.say(ACK_TEXT.get(cmd, ""))

        def _run(self) -> None:
            try:
                listen(
                    self._on_cmd,
                    model_path=str(self.get_parameter("model").value),
                    device=str(self.get_parameter("device").value),
                    stop_event=self.stop_evt,
                    speaker=self.speaker,
                    log=lambda s: self.get_logger().info(s),
                    on_heartbeat=self._on_hb,
                )
            except Exception as exc:  # keep the process alive but loud
                self.get_logger().error(f"voice recogniser died: {exc}")

    rclpy.init(args=ros_args)
    node = VoiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_evt.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv[1:])

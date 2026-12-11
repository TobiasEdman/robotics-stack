"""Shutdown tests: the lamps end dark after SIGINT or SIGTERM.

Need rclpy, so they run in the ros:jazzy CI job and are skipped where ROS
is not installed. The nodes run as processes of their own, as on the
rover, each in a namespace of its own with its absolute topics remapped
under it, so a running rover or sim is untouched.

The last test runs ugv_driver and lights_node together against a stand-in
ESP32 on a local socket and sends SIGINT to both at once, as a terminal's
Ctrl-C does, twice, as ros2 launch adds its own: the last lamp command
the ESP32 gets must be 0/0. Before ugv_driver 0.5.1 it was the lamps'
last level (in 8 of 8 trials).
"""
from __future__ import annotations

import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import Vector3  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from std_msgs.msg import String  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
DRIVER = PACKAGE.parent / "ugv_driver"
TABLE = PACKAGE / "config" / "signals.yaml"
COUNT = [0]
LIT, DARK = {"T": 132, "IO4": 255, "IO5": 255}, {"T": 132, "IO4": 0, "IO5": 0}


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def namespace():
    COUNT[0] += 1
    return f"/lights_shutdown_{os.getpid()}_{COUNT[0]}"


def start(module, ns, arguments, log, group=None):
    """``python -m module`` with ROS arguments, in process group ``group`` (0: its own)."""
    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(
        [str(PACKAGE), str(DRIVER), env.get("PYTHONPATH", "")]).rstrip(os.pathsep)
    remaps = []
    for topic in ("/cmd_vel", "/ugv_driver/lights", "/ugv_driver/battery"):
        remaps += ["-r", f"{topic}:={ns}{topic}"]
    return subprocess.Popen(
        [sys.executable, "-m", module, "--ros-args", "-r", f"__ns:={ns}", *remaps, *arguments],
        env=env, stdout=log, stderr=subprocess.STDOUT,
        process_group=0 if group is None else group)


class World:
    """A node that asks for lamps_on and hears what goes to the driver."""

    def __init__(self, ns):
        self.node = rclpy.create_node(f"shutdown_world_{COUNT[0]}", namespace=ns)
        self.lights = []
        self.node.create_subscription(Vector3, f"{ns}/ugv_driver/lights",
                                      lambda m: self.lights.append((m.x, m.y)), 100)
        self.signal = self.node.create_publisher(String, f"{ns}/ugv_lights/signal", 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()

    def until(self, done, timeout=20.0, ask=False):
        """Spin until ``done()``; with ``ask``, ask for lamps_on every 0.5 s meanwhile."""
        end, asked = time.monotonic() + timeout, 0.0
        while not done():
            assert time.monotonic() < end, "timed out"
            if ask and time.monotonic() - asked > 0.5:
                self.signal.publish(String(data="lamps_on"))
                asked = time.monotonic()
            self.executor.spin_once(timeout_sec=0.05)


def lights_args():
    return ["-p", f"signals_file:={TABLE}"]


@pytest.mark.parametrize("signals", [
    [signal.SIGINT], [signal.SIGINT, signal.SIGINT], [signal.SIGTERM]],
    ids=["sigint", "sigint-twice", "sigterm"])
def test_lights_node_turns_the_lamps_off_and_exits_cleanly(signals, tmp_path):
    ns = namespace()
    world = World(ns)
    log = open(tmp_path / "lights.log", "w")
    node = start("ugv_lights.lights_node", ns, lights_args(), log)
    try:
        world.until(lambda: world.lights and world.lights[-1] == (255.0, 255.0), ask=True)
        for sig in signals:
            node.send_signal(sig)
            time.sleep(0.02)
        assert node.wait(timeout=10) == 0, (tmp_path / "lights.log").read_text()
        world.until(lambda: world.lights[-1] == (0.0, 0.0), timeout=2.0)
    finally:
        if node.poll() is None:
            node.kill()
        world.close()
        log.close()


class Esp32:
    """A stand-in ESP32 on a local socket: keeps every lamp command it gets."""

    def __init__(self):
        self.server = socket.create_server(("127.0.0.1", 0))
        self.port = self.server.getsockname()[1]
        self.lamps = []
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self):
        conn, _ = self.server.accept()
        buffer = b""
        while data := conn.recv(4096):
            buffer += data
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                try:
                    command = json.loads(line)
                except ValueError:
                    continue
                if command.get("T") == 132:
                    self.lamps.append(command)


def test_ctrl_c_to_driver_and_lights_leaves_the_lamps_dark(tmp_path):
    pytest.importorskip("serial")  # the driver's socket:// link
    ns = namespace()
    esp32, world = Esp32(), World(ns)
    log = open(tmp_path / "nodes.log", "w")
    driver = start("ugv_driver.node", ns, [
        "-r", "__node:=ugv_driver", "-p", f"serial_port:=socket://127.0.0.1:{esp32.port}"], log)
    lights = start("ugv_lights.lights_node", ns, lights_args(), log, group=driver.pid)
    try:
        world.until(lambda: esp32.lamps and esp32.lamps[-1] == LIT, ask=True)
        for _ in range(2):  # the terminal's Ctrl-C, then ros2 launch's own SIGINT
            os.killpg(driver.pid, signal.SIGINT)
            time.sleep(0.02)
        codes = (driver.wait(timeout=15), lights.wait(timeout=15))
        assert codes == (0, 0), (tmp_path / "nodes.log").read_text()
        assert esp32.lamps[-1] == DARK
    finally:
        for process in (driver, lights):
            if process.poll() is None:
                process.kill()
        world.close()
        log.close()

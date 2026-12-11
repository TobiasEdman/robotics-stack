"""Defaults that must match ugv_driver's. No ROS.

Both are read from the source as written, so the test runs without ROS,
the driver's serial port or either node.
"""
from __future__ import annotations

import ast
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]


def tree(path: Path) -> ast.AST:
    return ast.parse(path.read_text())


def lights_parameters() -> dict:
    """lights_node's PARAMETERS, the dict literal it declares from."""
    for node in ast.walk(tree(PACKAGE / "ugv_lights" / "lights_node.py")):
        if isinstance(node, ast.Assign) and [getattr(t, "id", "") for t in node.targets] == [
                "PARAMETERS"]:
            return ast.literal_eval(node.value)
    raise AssertionError("lights_node.py declares no PARAMETERS")


def driver_default(name: str) -> list:
    """The defaults of the driver's declare_parameter(name, default) calls."""
    source = PACKAGE.parent / "ugv_driver" / "ugv_driver" / "node.py"
    calls = [node for node in ast.walk(tree(source)) if isinstance(node, ast.Call)
             and getattr(node.func, "attr", "") == "declare_parameter"]
    return [ast.literal_eval(call.args[1]) for call in calls
            if isinstance(call.args[0], ast.Constant) and call.args[0].value == name]


def test_battery_threshold_matches_the_drivers():
    """The driver warns at its battery_low_voltage; the lamps signal at the same."""
    assert driver_default("battery_low_voltage") == [lights_parameters()["battery_low_v"]]

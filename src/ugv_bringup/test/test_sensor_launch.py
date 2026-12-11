"""Launch tests for ugv_bringup: the rover's sensors, the
driver's calibration and the sim's.

Needs launch and launch_ros, so it runs in the ros:jazzy CI job and is
skipped where ROS is not installed. Each test builds a launch description
and checks what it would start, and with what, without starting anything,
so neither the drivers nor the hardware need to be present.
"""
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

pytest.importorskip("launch")
pytest.importorskip("launch_ros")

import yaml  # noqa: E402  (a test_depend; a missing one must fail, not skip)
from launch import LaunchContext  # noqa: E402
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription  # noqa: E402
from launch.utilities import (  # noqa: E402
    normalize_to_list_of_substitutions, perform_substitutions)
from launch_ros.actions import Node  # noqa: E402
from launch_ros.utilities import evaluate_parameters  # noqa: E402

PACKAGE = Path(__file__).resolve().parents[1]
LAUNCH = PACKAGE / "launch"
SIM = PACKAGE.parent / "ugv_sim"

# ugv_driver's calibration keys and the mock ESP32's scales; the packages
# sit next to this one.
sys.path.insert(0, str(PACKAGE.parent / "ugv_driver"))
sys.path.insert(0, str(SIM))
from ugv_driver.calibration import DRIVER_PARAMETERS  # noqa: E402
from ugv_sim.feedback import Config  # noqa: E402


def load(filename, directory=LAUNCH):
    spec = importlib.util.spec_from_file_location(filename.split(".")[0], directory / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def describe(filename, directory=LAUNCH, **arguments):
    """A launch file's description, and a context with its arguments set.

    The context holds each declared argument's default, overridden by
    ``arguments``, as `ros2 launch ... name:=value` would set them. A
    default that names an installed package's file stays unset, so the
    tests do not need the workspace installed.
    """
    module = load(filename, directory)
    description = module.generate_launch_description()
    context = LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            try:
                context.launch_configurations[entity.name] = perform_substitutions(
                    context, entity.default_value)
            except LookupError:  # FindPackageShare: package not installed
                pass
    context.launch_configurations.update(arguments)
    return module, description, context


def entities(description, kind):
    return [e for e in description.entities if isinstance(e, kind)]


def include(description, filename):
    """The IncludeLaunchDescription whose source is ``filename``."""
    found = [i for i in entities(description, IncludeLaunchDescription)
             if filename in i.launch_description_source.location]
    assert len(found) == 1, [i.launch_description_source.location
                             for i in entities(description, IncludeLaunchDescription)]
    return found[0]


def runs(action, context):
    return action.condition is None or action.condition.evaluate(context)


def text(context, value):
    """A launch argument's key or value as text: a string, or substitutions."""
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def arguments(action, context):
    return {text(context, k): text(context, v) for k, v in action.launch_arguments}


def described(value):
    """What a substitution or list of them would expand to, unexpanded."""
    return "".join(s.describe() for s in normalize_to_list_of_substitutions(value))


def node_parameters(node, context):
    """The parameters a Node passes its process, merged and typed.

    launch_ros keeps them private; this is how it evaluates them itself.
    """
    merged = {}
    for layer in evaluate_parameters(context, node._Node__parameters):
        merged.update(layer)
    return merged


# --- hardware.launch.py ------------------------------------------------------

def test_hardware_starts_the_driver_robot_description_and_lights_only():
    _, description, context = describe("hardware.launch.py")
    nodes = entities(description, Node)
    assert {n.node_package for n in nodes} == {
        "ugv_driver", "robot_state_publisher", "ugv_lights"}
    assert all(runs(n, context) for n in nodes)
    assert not runs(include(description, "lidar.launch.py"), context)
    assert not runs(include(description, "camera.launch.py"), context)


def lights_node(description):
    node, = [n for n in entities(description, Node) if n.node_package == "ugv_lights"]
    return node


def test_hardware_lights_flash_the_rover_id():
    _, description, context = describe("hardware.launch.py", rover_id="2")
    node = lights_node(description)
    assert node.node_executable == "lights_node"
    assert node_parameters(node, context) == {"rover_id": 2}
    _, description, context = describe("hardware.launch.py")
    assert node_parameters(lights_node(description), context) == {"rover_id": 0}


def test_hardware_without_lights_leaves_the_lamps_to_the_driver():
    _, description, context = describe("hardware.launch.py", lights="false")
    assert not runs(lights_node(description), context)


def test_hardware_starts_the_lidar_on_its_port():
    _, description, context = describe("hardware.launch.py", lidar="true",
                                       lidar_port="/dev/ttyUSB0")
    lidar = include(description, "lidar.launch.py")
    assert runs(lidar, context)
    assert arguments(lidar, context) == {"lidar_port": "/dev/ttyUSB0"}
    assert not runs(include(description, "camera.launch.py"), context)


def test_hardware_and_lidar_launch_default_to_the_same_port():
    _, hardware, hardware_context = describe("hardware.launch.py", lidar="true")
    _, _, lidar_context = describe("lidar.launch.py")
    assert arguments(include(hardware, "lidar.launch.py"), hardware_context) == {
        "lidar_port": "/dev/ttyACM0"}
    assert lidar_context.launch_configurations["lidar_port"] == "/dev/ttyACM0"


def test_hardware_starts_the_camera():
    _, description, context = describe("hardware.launch.py", camera="true")
    assert runs(include(description, "camera.launch.py"), context)
    assert not runs(include(description, "lidar.launch.py"), context)


def test_hardware_robot_state_publisher_reads_ugv_description():
    _, description, context = describe("hardware.launch.py")
    rsp, = [n for n in entities(description, Node) if n.node_package == "robot_state_publisher"]
    assert rsp.node_executable == "robot_state_publisher"
    assert runs(rsp, context)
    # The xacro command is left unexpanded: it needs ugv_description installed.
    # launch_ros keeps parameter names as substitutions, so perform them.
    (layer,) = rsp._Node__parameters
    values = {text(context, list(key)): value for key, value in layer.items()}
    assert described(values["robot_description"].value) == (
        "Command(FindExec('xacro') + ' ' + PathJoinSubstitution("
        "'FindPackageShare(pkg='ugv_description'), 'urdf', 'ugv_rover.urdf.xacro''))")


# --- lidar.launch.py ---------------------------------------------------------

def test_lidar_runs_the_ld19_driver_with_typed_parameters():
    module, description, context = describe("lidar.launch.py")
    node, = entities(description, Node)
    assert (node.node_package, node.node_executable) == ("ldlidar_stl_ros2",
                                                         "ldlidar_stl_ros2_node")
    expected = {
        "product_name": "LDLiDAR_LD19",
        "topic_name": "scan",
        "frame_id": "base_lidar_link",
        "port_baudrate": 230400,
        "laser_scan_dir": True,
        "enable_angle_crop_func": False,
        "angle_crop_min": 135.0,
        "angle_crop_max": 225.0,
    }
    assert module.LIDAR_PARAMETERS == expected
    passed = node_parameters(node, context)
    assert passed == {**expected, "port_name": "/dev/ttyACM0"}
    assert type(passed["port_baudrate"]) is int and type(passed["laser_scan_dir"]) is bool


def test_lidar_port_argument_reaches_the_driver():
    _, description, context = describe("lidar.launch.py", lidar_port="/dev/ttyUSB3")
    node, = entities(description, Node)
    assert node_parameters(node, context)["port_name"] == "/dev/ttyUSB3"


# --- camera.launch.py --------------------------------------------------------

def test_camera_includes_depthai_for_the_oak_d_lite():
    module, description, context = describe("camera.launch.py")
    depthai = include(description, "camera.launch.py")
    assert "depthai_ros_driver" in depthai.launch_description_source.location
    passed = dict(depthai.launch_arguments)
    params_file = passed.pop("params_file")
    assert {k: text(context, v) for k, v in passed.items()} == module.CAMERA_ARGUMENTS == {
        "name": "oak",
        "namespace": "camera",
        "camera_model": "OAK-D-LITE",
        "parent_frame": "3d_camera_link",
    }
    assert "FindPackageShare(pkg='ugv_bringup')" in described(params_file)
    assert "oak_d_lite.yaml" in described(params_file)


def test_camera_parameters_drop_depthais_detector():
    params = yaml.safe_load((PACKAGE / "config" / "oak_d_lite.yaml").read_text())
    camera = params["/**"]["ros__parameters"]["camera"]
    assert camera == {"i_pipeline_type": "RGBD", "i_enable_imu": True,
                      "i_enable_ir": False, "i_nn_type": "none"}


# --- the driver's calibration ------------------------------------------------

def test_hardware_driver_loads_the_calibration_file_after_its_parameters():
    _, description, context = describe("hardware.launch.py")
    driver, = [n for n in entities(description, Node) if n.node_package == "ugv_driver"]
    # launch_ros keeps a parameter file as a ParameterFile, a dict as a dict.
    layers = ["dict" if isinstance(layer, dict) else described(layer.param_file)
              for layer in driver._Node__parameters]
    assert layers[1:] == ["LaunchConfig('calibration_file')", "dict"]
    assert "ugv_params.yaml" in layers[0]
    default = [e for e in description.entities
               if isinstance(e, DeclareLaunchArgument) and e.name == "calibration_file"]
    assert "FindPackageShare(pkg='ugv_bringup')" in described(default[0].default_value)
    assert "calibration.yaml" in described(default[0].default_value)


def test_calibration_file_holds_only_driver_calibration():
    # The placeholder, or the rover's own calibration once committed
    # (what ugv_calibrate params writes): ugv_calibrate params' keys,
    # as numbers, and publish_odom_tf.
    params = yaml.safe_load((PACKAGE / "config" / "calibration.yaml").read_text())
    assert list(params) == ["ugv_driver"] and list(params["ugv_driver"]) == ["ros__parameters"]
    values = params["ugv_driver"]["ros__parameters"]
    assert set(values) <= set(DRIVER_PARAMETERS) | {"publish_odom_tf"}
    assert all(type(v) is bool if k == "publish_odom_tf" else type(v) in (int, float)
               for k, v in values.items())


# --- the sim's calibration ----------------------------------------------------

def driver_layers(description):
    driver, = [n for n in entities(description, Node) if n.node_package == "ugv_driver"]
    return ["dict" if isinstance(layer, dict) else described(layer.param_file)
            for layer in driver._Node__parameters]


def test_sim_driver_loads_the_sim_calibration_after_its_parameters():
    _, description, _ = describe("sim.launch.py")
    layers = driver_layers(description)
    assert "ugv_params.yaml" in layers[0]
    assert layers[1:] == ["LaunchConfig('calibration_file')", "dict"]
    default, = [e for e in entities(description, DeclareLaunchArgument)
                if e.name == "calibration_file"]
    assert "FindPackageShare(pkg='ugv_bringup')" in described(default.default_value)
    assert "sim_calibration.yaml" in described(default.default_value)


def test_sim_calibration_is_the_mock_esp32s_scales():
    # So the driver publishes Imu, odometry and odom -> base_link in sim,
    # through the same arithmetic as on the rover.
    params = yaml.safe_load((PACKAGE / "config" / "sim_calibration.yaml").read_text())
    assert list(params) == ["ugv_driver"] and list(params["ugv_driver"]) == ["ros__parameters"]
    values = params["ugv_driver"]["ros__parameters"]
    assert set(values) == set(DRIVER_PARAMETERS) | {"publish_odom_tf"}
    assert values["publish_odom_tf"] is True
    mock = Config()
    for key in set(DRIVER_PARAMETERS) - {"odom_track_width"}:
        assert values[key] == pytest.approx(getattr(mock, key), rel=1e-12), key
    # Gazebo's skid is not measured: the controller's wheel separation.
    controller = yaml.safe_load((SIM / "config" / "diff_drive_controller.yaml").read_text())
    assert values["odom_track_width"] == (
        controller["diff_drive_controller"]["ros__parameters"]["wheel_separation"])


def test_sim_controller_leaves_the_odom_transform_to_the_driver():
    controller = yaml.safe_load((SIM / "config" / "diff_drive_controller.yaml").read_text())
    drive = controller["diff_drive_controller"]["ros__parameters"]
    assert drive["enable_odom_tf"] is False


@pytest.mark.parametrize("bursts", [None, "false"])
def test_sim_passes_bursts_to_the_mock_esp32(bursts):
    given = {} if bursts is None else {"bursts": bursts}
    _, bringup, context = describe("sim.launch.py", **given)
    forwarded = arguments(include(bringup, "sim.launch.py"), context)
    assert forwarded["bursts"] == (bursts or "true")
    _, sim, sim_context = describe("sim.launch.py", SIM / "launch",
                                   bursts=forwarded["bursts"])
    mock, = [n for n in entities(sim, Node) if n.node_executable == "mock_esp32"]
    assert node_parameters(mock, sim_context)["bursts"] is (bursts is None)

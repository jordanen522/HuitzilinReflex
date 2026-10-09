"""hardware.launch.py can carry the whole measured camera mount to depthai.

Runs without ROS (stdlib only):
    python -m pytest src/huitzilin_perception/test/test_hw_launch_args.py

The launch file is read as TEXT and parsed with ast, never imported, because
importing it needs launch_ros. The mount is measured on the airframe in X, Y
and Z, and a tilted bracket adds a pitch; an argument that is missing here has
nowhere to go but an edit to the launch file. The names match the sim
launches' camera_link_x/y/z so one measurement is passed the same way in both.
"""

import ast
import pathlib

LAUNCH = (pathlib.Path(__file__).resolve().parents[1]
          / "launch" / "hardware.launch.py")

# launch argument -> the depthai_ros_driver camera.launch.py argument it feeds
MOUNT_ARGS = {
    "camera_link_x": "cam_pos_x",
    "camera_link_y": "cam_pos_y",
    "camera_link_z": "cam_pos_z",
    "camera_link_pitch": "cam_pitch",
}


def _calls(tree, name):
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == name):
            yield node


def _first_str(call):
    if call.args and isinstance(call.args[0], ast.Constant):
        return call.args[0].value
    return None


def _tree():
    return ast.parse(LAUNCH.read_text(encoding="utf-8"))


def _declared():
    return {_first_str(c) for c in _calls(_tree(), "DeclareLaunchArgument")}


def _depthai_forwarding():
    """Every dict entry 'cam_*': LaunchConfiguration('<arg>') in the file."""
    out = {}
    for node in ast.walk(_tree()):
        if not isinstance(node, ast.Dict):
            continue
        for key, value in zip(node.keys, node.values):
            if (isinstance(key, ast.Constant) and isinstance(value, ast.Call)
                    and isinstance(value.func, ast.Name)
                    and value.func.id == "LaunchConfiguration"):
                out[key.value] = _first_str(value)
    return out


def test_every_mount_axis_is_a_launch_argument():
    missing = set(MOUNT_ARGS) - _declared()
    assert not missing, f"hardware.launch.py does not declare {sorted(missing)}"


def test_every_mount_axis_reaches_depthai():
    forwarded = _depthai_forwarding()
    for arg, depthai_arg in MOUNT_ARGS.items():
        assert forwarded.get(depthai_arg) == arg, (
            f"{depthai_arg} is fed {forwarded.get(depthai_arg)!r}, not {arg!r}")


def test_old_mount_names_are_gone():
    # camera_x / camera_z were the hardware-only spellings; two names for one
    # offset is how a measured mount ends up passed to the wrong argument.
    stale = {"camera_x", "camera_y", "camera_z"} & _declared()
    assert not stale, f"stale mount arguments still declared: {sorted(stale)}"

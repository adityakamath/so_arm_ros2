#!/usr/bin/env python3
"""
Smoke tests for so_arm_description's URDF xacro files.

MJCF xacro tests live in so_arm_mujoco/test/test_simulation.py - the MJCF model itself moved
to that package. Pure xacro-processing + XML-structure checks: no ROS graph, no rclpy, no
nodes. Runs `xacro` as a subprocess and inspects its output, the same way so_arm_control's
conftest.py does for its so101_robot_description fixture.
"""

import os
import re
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

_SHARE = get_package_share_directory('so_arm_description')

_MODELS = ('so100', 'so101')
_MOVABLE_JOINTS = (
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint',
    'wrist_flex_joint', 'wrist_roll_joint', 'gripper_joint',
)
_HARDWARE_PLUGINS = {
    'mock_components': 'mock_components/GenericSystem',
    'mujoco': 'mujoco_ros2_control/MujocoSystemInterface',
    'real': 'sts_hardware_interface/STSHardwareInterface',
}


def _run_xacro(*args):
    result = subprocess.run(
        ['xacro', *args], capture_output=True, text=True, timeout=30,
    )
    assert result.returncode == 0, f'xacro failed for {args}:\n{result.stderr}'
    return result.stdout


def _process_urdf(model, **mappings):
    xacro_file = os.path.join(_SHARE, 'urdf', model, f'{model}.urdf.xacro')
    args = [xacro_file] + [f'{key}:={value}' for key, value in mappings.items()]
    return ET.fromstring(_run_xacro(*args))


def _mesh_paths(root):
    for mesh in root.iter('mesh'):
        filename = mesh.get('filename')
        if filename and filename.startswith('package://so_arm_description/'):
            yield filename.removeprefix('package://so_arm_description/')


# ── URDF xacro ──────────────────────────────────────────────────────────────

@pytest.mark.parametrize('model', _MODELS)
class TestUrdfXacroDefaults:

    def test_processes_to_valid_xml(self, model):
        root = _process_urdf(model)
        assert root.tag == 'robot'

    def test_movable_joints_present_with_valid_limits(self, model):
        root = _process_urdf(model)
        joints = {j.get('name'): j for j in root.findall('joint')}
        for name in _MOVABLE_JOINTS:
            assert name in joints, f'{model}: missing joint {name}'
            limit = joints[name].find('limit')
            assert limit is not None, f'{model}: {name} has no <limit>'
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
            assert lower < upper, f'{model}: {name} lower={lower} >= upper={upper}'

    def test_ros2_control_block_covers_every_movable_joint(self, model):
        root = _process_urdf(model)
        ros2_control = root.find('ros2_control')
        assert ros2_control is not None
        rc_joints = {j.get('name') for j in ros2_control.findall('joint')}
        assert rc_joints == set(_MOVABLE_JOINTS)

    def test_referenced_meshes_exist_on_disk(self, model):
        root = _process_urdf(model)
        paths = list(_mesh_paths(root))
        assert paths, f'{model}: no mesh references found'
        for rel_path in paths:
            full_path = os.path.join(_SHARE, rel_path)
            assert os.path.isfile(full_path), f'{model}: missing mesh {full_path}'


@pytest.mark.parametrize('model', _MODELS)
@pytest.mark.parametrize('hardware_type', ('mock_components', 'real', 'mujoco'))
def test_ros2_control_hardware_plugin_matches_type(model, hardware_type):
    root = _process_urdf(model, ros2_control_hardware_type=hardware_type)
    plugin = root.find('ros2_control/hardware/plugin')
    assert plugin is not None, f'{model}/{hardware_type}: no <plugin> emitted'
    assert plugin.text == _HARDWARE_PLUGINS[hardware_type]


@pytest.mark.parametrize('model', _MODELS)
def test_pwm_operating_mode_switches_to_effort_command_interface(model):
    root = _process_urdf(model, arm_operating_mode='2', gripper_operating_mode='2')
    ros2_control = root.find('ros2_control')
    for joint in ros2_control.findall('joint'):
        cmd_interfaces = {c.get('name') for c in joint.findall('command_interface')}
        assert cmd_interfaces == {'effort'}, (
            f'{model}: {joint.get("name")} command interfaces {cmd_interfaces} '
            "!= {'effort'} under operating_mode 2 (PWM)"
        )


@pytest.mark.parametrize('model', _MODELS)
def test_position_operating_mode_is_default(model):
    root = _process_urdf(model)
    ros2_control = root.find('ros2_control')
    for joint in ros2_control.findall('joint'):
        cmd_interfaces = {c.get('name') for c in joint.findall('command_interface')}
        assert cmd_interfaces == {'position', 'velocity'}, (
            f'{model}: {joint.get("name")} command interfaces {cmd_interfaces} '
            "!= {'position', 'velocity'} under the default operating mode"
        )


# ── checked-in static URDFs ─────────────────────────────────────────────────

@pytest.mark.parametrize('model', _MODELS)
def test_checked_in_static_urdf_matches_the_xacro(model):
    """urdf/<model>/<model>.urdf is the xacro's output with default arguments and its
    package:// mesh URIs rewritten to paths relative to the file (see the README's
    "Regenerating the pre-built URDFs"); it must not fall behind the xacro."""
    urdf_dir = os.path.join(_SHARE, 'urdf', model)
    expanded = _run_xacro(os.path.join(urdf_dir, f'{model}.urdf.xacro'))
    expected = expanded.replace('package://so_arm_description/', '../../')
    with open(os.path.join(urdf_dir, f'{model}.urdf')) as f:
        static = f.read()
    assert 'package://' not in static, 'static URDF mesh paths must be relative, not package://'
    assert ET.canonicalize(static, strip_text=True) == ET.canonicalize(expected, strip_text=True), (
        f'{model}.urdf is out of date - regenerate it (see the README)')


# ── joint-limit arguments ───────────────────────────────────────────────────

def _limit(root, joint):
    limit = root.find(f"joint[@name='{joint}']/limit")
    return float(limit.get('lower')), float(limit.get('upper'))


def test_so101_joint_limit_arguments_override_the_limits_of_that_joint_only():
    default = _process_urdf('so101')
    root = _process_urdf('so101', shoulder_lift_lower=-1.0, shoulder_lift_upper=1.5)
    assert _limit(root, 'shoulder_lift_joint') == (-1.0, 1.5)
    for joint in _MOVABLE_JOINTS:
        if joint != 'shoulder_lift_joint':
            assert _limit(root, joint) == _limit(default, joint), joint


def test_so101_joint_limit_arguments_reach_the_ros2_control_servo_limits():
    root = _process_urdf('so101', elbow_flex_lower=-1.2, elbow_flex_upper=1.3)
    params = {p.get('name'): p.text for p in root.findall(
        "ros2_control/joint[@name='elbow_flex_joint']/param")}
    assert -1.2 in {float(v) for v in params.values() if _is_number(v)}
    assert 1.3 in {float(v) for v in params.values() if _is_number(v)}


def _is_number(text):
    try:
        float(text)
    except (TypeError, ValueError):
        return False
    return True


def test_every_urdf_config_key_is_a_declared_xacro_argument():
    """A typo in urdf_config.yaml would otherwise be silently ignored by xacro."""
    import yaml

    with open(os.path.join(_SHARE, 'config', 'urdf_config.yaml')) as f:
        keys = set(yaml.safe_load(f))
    declared = set()
    for path in (os.path.join(_SHARE, 'urdf', 'so101', f) for f in os.listdir(
            os.path.join(_SHARE, 'urdf', 'so101')) if f.endswith('.xacro')):
        with open(path) as f:
            declared |= set(re.findall(r'<xacro:arg name="(\w+)"', f.read()))
    assert keys <= declared, sorted(keys - declared)

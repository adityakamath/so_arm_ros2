#!/usr/bin/env python3
"""
Smoke tests for so_arm_description's URDF xacro files.

MJCF xacro tests live in so_arm_mujoco/test/test_simulation.py - the MJCF model itself moved
to that package. Pure xacro-processing + XML-structure checks: no ROS graph, no rclpy, no
nodes. Runs `xacro` as a subprocess and inspects its output, the same way so_arm_control's
conftest.py does for its so101_robot_description fixture.
"""

import math
import os
import re
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

_SHARE = get_package_share_directory('so_arm_description')

_MODELS = ('so100', 'so101')
_MOVABLE_JOINTS = (
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_flex_joint',
    'wrist_flex_joint',
    'wrist_roll_joint',
    'gripper_joint',
)
_HARDWARE_PLUGINS = {
    'mock_components': 'mock_components/GenericSystem',
    'mujoco': 'mujoco_ros2_control/MujocoSystemInterface',
    'real': 'sts_hardware_interface/STSHardwareInterface',
}


def _run_xacro(*args):
    result = subprocess.run(
        ['xacro', *args],
        capture_output=True,
        text=True,
        timeout=30,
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
    """
    Check that each committed URDF matches the default xacro output.

    urdf/<model>/<model>.urdf is the xacro's output with default arguments and its package://
    mesh URIs rewritten to paths relative to the file (see the README's "Regenerating the pre-
    built URDFs"); it must not fall behind the xacro.
    """
    urdf_dir = os.path.join(_SHARE, 'urdf', model)
    expanded = _run_xacro(os.path.join(urdf_dir, f'{model}.urdf.xacro'))
    expected = expanded.replace('package://so_arm_description/', '../../')
    with open(os.path.join(urdf_dir, f'{model}.urdf')) as f:
        static = f.read()
    assert 'package://' not in static, 'static URDF mesh paths must be relative, not package://'
    assert ET.canonicalize(static, strip_text=True) == ET.canonicalize(
        expected, strip_text=True
    ), f'{model}.urdf is out of date - regenerate it (see the README)'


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
    params = {
        p.get('name'): p.text
        for p in root.findall("ros2_control/joint[@name='elbow_flex_joint']/param")
    }
    assert -1.2 in {float(v) for v in params.values() if _is_number(v)}
    assert 1.3 in {float(v) for v in params.values() if _is_number(v)}


def _is_number(text):
    try:
        float(text)
    except (TypeError, ValueError):
        return False
    return True


def _declared_args(*folders):
    declared = set()
    for folder in folders:
        directory = os.path.join(_SHARE, 'urdf', folder)
        for name in os.listdir(directory):
            if name.endswith('.xacro'):
                with open(os.path.join(directory, name)) as f:
                    declared |= set(re.findall(r'<xacro:arg name="(\w+)"', f.read()))
    return declared


def _urdf_config():
    import yaml

    with open(os.path.join(_SHARE, 'config', 'urdf_config.yaml')) as f:
        config = yaml.safe_load(f)
    names = [key for key, value in config.items() if isinstance(value, dict)]
    sections = {name: config.pop(name) for name in names}
    return config, sections


def test_every_urdf_config_key_is_a_declared_xacro_argument():
    """A typo in urdf_config.yaml would otherwise be silently ignored by xacro."""
    keys, sections = _urdf_config()
    assert set(sections) == {'so100', 'so101'}, sorted(sections)
    shared = set(keys) - _declared_args('so101', 'common')
    assert not shared, sorted(shared)
    for model, section in sections.items():
        undeclared = set(section) - _declared_args(model, 'common')
        assert not undeclared, (model, sorted(undeclared))
    # The speed caps are shared: the SO100 xacro must declare them too, or they are ignored.
    caps = {  # wrist_yaw is the SO101 6-DoF motor: the SO100 has none
        key for key in keys if key.endswith('_max_velocity_steps') and 'wrist_yaw' not in key
    }
    assert caps and caps <= _declared_args('so100', 'common'), sorted(caps)


def test_both_models_set_the_same_joint_limit_keys():
    _, sections = _urdf_config()
    limits = {  # the stock joints: the 6-DoF yaw and the pinion belong to the SO101 variants
        model: {
            key
            for key in section
            if key.endswith(('_lower', '_upper')) and not key.startswith(('wrist_yaw', 'pgripper'))
        }
        for model, section in sections.items()
    }
    assert limits['so100'] == limits['so101'], sorted(limits['so100'] ^ limits['so101'])
    assert len(limits['so101']) == 12


def test_so100_starts_at_zero_unless_a_start_pose_is_given():
    def initial_positions(root):
        return {
            joint.get('name'): joint.find("param[@name='initial_position']")
            for joint in root.findall('ros2_control/joint')
        }

    assert all(param is None for param in initial_positions(_process_urdf('so100')).values())
    root = _process_urdf('so100', elbow_flex_initial_position='-0.5')
    positions = initial_positions(root)
    assert float(positions['elbow_flex_joint'].text) == -0.5
    assert positions['shoulder_pan_joint'] is None


def test_so100_speed_cap_follows_the_config():
    assert set(_speed_caps(_process_urdf('so100')).values()) == {65535}
    caps = _speed_caps(_process_urdf('so100', elbow_flex_max_velocity_steps=5120))
    assert caps['elbow_flex_joint'] == 5120 and caps['shoulder_pan_joint'] == 65535


def _centres(root):
    return {
        joint.get('name'): int(joint.find("param[@name='position_center_steps']").text)
        for joint in root.findall('ros2_control/joint')
    }


@pytest.mark.parametrize('model', _MODELS)
def test_position_centre_is_per_joint_and_defaults_to_2048(model):
    assert set(_centres(_process_urdf(model)).values()) == {2048}
    root = _process_urdf(model, elbow_flex_position_center_steps=1900)
    centres = _centres(root)
    assert centres['elbow_flex_joint'] == 1900
    assert {v for name, v in centres.items() if name != 'elbow_flex_joint'} == {2048}


def test_wrist_yaw_has_its_own_position_centre():
    root = _process_urdf('so101', **{'6dof': 'true', 'wrist_yaw_position_center_steps': 2100})
    centres = _centres(root)
    assert centres['wrist_yaw_joint'] == 2100
    assert centres['wrist_roll_joint'] == 2048


_VARIANT_KEYS = {
    'wrist_yaw_lower': -0.5,
    'wrist_yaw_upper': 0.5,
    'wrist_yaw_initial_position': 0.3,
    'wrist_yaw_max_velocity_steps': 3072,
    'wrist_yaw_position_center_steps': 1000,
    'wrist_flex_6dof_lower': -0.5,
    'wrist_flex_6dof_upper': 0.5,
    'pgripper_lower': 0.2,
    'pgripper_upper': 1.0,
}


def test_the_6dof_and_pinion_keys_do_nothing_without_their_variant():
    assert ET.tostring(_process_urdf('so101', **_VARIANT_KEYS)) == ET.tostring(
        _process_urdf('so101')
    )


def test_the_6dof_wrist_yaw_keys_apply_with_6dof():
    root = _process_urdf('so101', **{'6dof': 'true', **_VARIANT_KEYS})
    assert _limit(root, 'wrist_yaw_joint') == (-0.5, 0.5)
    joint = root.find("ros2_control/joint[@name='wrist_yaw_joint']")
    params = {p.get('name'): p.text for p in joint.findall('param')}
    assert float(params['initial_position']) == 0.3
    assert int(params['max_velocity_steps']) == 3072
    assert int(params['position_center_steps']) == 1000
    assert _limit(root, 'wrist_flex_joint') == (-0.5, 0.5)  # the 6dof limits, not the stock ones


def test_the_6dof_and_pinion_defaults_come_from_the_modules():
    # urdf_config.yaml has no 6-DoF or pinion keys yet: the modules' own defaults apply.
    keys, sections = _urdf_config()
    names = set(keys) | set(sections['so101'])
    assert not {n for n in names if 'wrist_yaw' in n or '6dof' in n or 'pgripper' in n}, names
    yaw = _limit(_process_urdf('so101', **{'6dof': 'true'}), 'wrist_yaw_joint')
    assert yaw == pytest.approx((-math.radians(70), math.radians(70)))
    flex = _limit(_process_urdf('so101', **{'6dof': 'true'}), 'wrist_flex_joint')
    assert flex == pytest.approx((-1.65806, math.radians(80)))
    assert _limit(_process_urdf('so101', pgripper='true'), 'gripper_joint') == (0.0, 2.17)


def test_so100_limits_follow_the_config():
    root = _process_urdf('so100', shoulder_lift_upper='1.0')
    limit = root.find("joint[@name='shoulder_lift_joint']/limit")
    assert float(limit.get('upper')) == 1.0
    param = root.find(
        "ros2_control/joint[@name='shoulder_lift_joint']/param[@name='max_position']"
    )
    assert float(param.text) == 1.0


@pytest.mark.parametrize('camera', ('true', 'false'))
@pytest.mark.parametrize('mode', ('0', '2'))
def test_so101_6dof_chain_meshes_and_control_interfaces(camera, mode):
    root = _process_urdf(
        'so101',
        **{
            '6dof': 'true',
            'wrist_camera_urdf': camera,
            'arm_operating_mode': mode,
            'wrist_yaw_motor_id': '8',
            'wrist_yaw_lower': '-1.1',
            'wrist_yaw_upper': '1.2',
            'wrist_yaw_initial_position': '0.2',
        },
    )
    expected = set(_MOVABLE_JOINTS) | {'wrist_yaw_joint'}
    movable = {j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed'}
    controlled = {j.get('name') for j in root.findall('ros2_control/joint')}
    assert movable == controlled == expected
    links = [link.get('name') for link in root.findall('link')]
    assert len(links) == len(set(links))
    # Each non-root link must have exactly one incoming edge, including the gripper.
    children = [j.find('child').get('link') for j in root.findall('joint')]
    assert len(children) == len(set(children))
    assert set(children) == set(links) - {'base_footprint'}
    for name, parent, child in (
        ('wrist_flex_joint', 'lower_arm_link', 'wrist_link'),
        ('wrist_yaw_joint', 'wrist_link', 'wrist_yaw_link'),
        ('wrist_roll_joint', 'wrist_yaw_link', 'gripper_link'),
    ):
        joint = root.find(f"joint[@name='{name}']")
        assert joint.find('parent').get('link') == parent
        assert joint.find('child').get('link') == child
    paths = list(_mesh_paths(root))
    assert any('6dof/wrist_yaw_back.stl' in p for p in paths)
    assert any('6dof/wrist_yaw_front.stl' in p for p in paths)
    assert not any('wrist_roll_pitch_so101' in p for p in paths)
    assert not any('no_horn' in p for p in paths)
    for path in paths:
        with open(os.path.join(_SHARE, path), 'rb') as mesh:
            assert not mesh.read(100).startswith(b'version https://git-lfs')
    assert ('wrist_camera_mount_link' in links) == (camera == 'true')
    assert _limit(root, 'wrist_yaw_joint') == (-1.1, 1.2)
    yaw = root.find("ros2_control/joint[@name='wrist_yaw_joint']")
    params = {p.get('name'): p.text for p in yaw.findall('param')}
    assert params['motor_id'] == '8'
    assert float(params['min_position']) == -1.1
    assert float(params['max_position']) == 1.2
    assert float(params['initial_position']) == 0.2
    assert {c.get('name') for c in yaw.findall('command_interface')} == (
        {'effort'} if mode == '2' else {'position', 'velocity'}
    )


def test_so101_6dof_is_opt_in_and_uses_sequential_servo_ids():
    default = _process_urdf('so101')
    disabled = _process_urdf('so101', **{'6dof': 'false'})
    assert ET.tostring(default) == ET.tostring(disabled)
    assert default.find("joint[@name='wrist_yaw_joint']") is None
    assert (
        default.find("ros2_control/joint[@name='wrist_roll_joint']/param[@name='motor_id']").text
        == '5'
    )
    assert (
        default.find("ros2_control/joint[@name='gripper_joint']/param[@name='motor_id']").text
        == '6'
    )
    root = _process_urdf('so101', **{'6dof': 'true'})
    ids = {
        j.get('name'): j.find("param[@name='motor_id']").text
        for j in root.findall('ros2_control/joint')
    }
    assert len(set(ids.values())) == 7
    assert ids['wrist_yaw_joint'] == '5'
    assert ids['wrist_roll_joint'] == '6'
    assert ids['gripper_joint'] == '7'


def test_checked_in_so101_6dof_matches_xacro():
    folder = os.path.join(_SHARE, 'urdf', 'so101')
    expanded = _run_xacro(os.path.join(folder, 'so101.urdf.xacro'), '6dof:=true')
    expected = expanded.replace('package://so_arm_description/', '../../')
    with open(os.path.join(folder, 'so101_6dof.urdf')) as f:
        static = f.read()
    assert 'package://' not in static
    assert ET.canonicalize(static, strip_text=True) == ET.canonicalize(expected, strip_text=True)


@pytest.mark.parametrize(
    'name, arguments',
    [
        ('so101_pgripper', ['pgripper:=true']),
        ('so101_6dof_pgripper', ['6dof:=true', 'pgripper:=true']),
    ],
)
def test_checked_in_pgripper_urdfs_match_xacro(name, arguments):
    folder = os.path.join(_SHARE, 'urdf', 'so101')
    expanded = _run_xacro(os.path.join(folder, 'so101.urdf.xacro'), *arguments)
    expected = expanded.replace('package://so_arm_description/', '../../')
    with open(os.path.join(folder, f'{name}.urdf')) as f:
        static = f.read()
    assert 'package://' not in static
    assert ET.canonicalize(static, strip_text=True) == ET.canonicalize(expected, strip_text=True)


def test_six_dof_limits_clamp_calibration_overrides_in_urdf_and_hardware():
    import math

    root = _process_urdf(
        'so101',
        **{
            '6dof': 'true',
            'wrist_yaw_lower': -10,
            'wrist_yaw_upper': 10,
            'wrist_roll_lower': -10,
            'wrist_roll_upper': 10,
            'wrist_flex_6dof_lower': -10,
            'wrist_flex_6dof_upper': 10,
        },
    )
    for name, degrees in [('wrist_yaw_joint', (-70, 70)), ('wrist_roll_joint', (-150, 150))]:
        assert _limit(root, name) == pytest.approx(tuple(map(math.radians, degrees)))
    assert _limit(root, 'wrist_flex_joint') == pytest.approx((-1.65806, math.radians(80)))
    for name in ('wrist_yaw_joint', 'wrist_roll_joint', 'wrist_flex_joint'):
        low, high = _limit(root, name)
        params = {
            p.get('name'): p.text
            for p in root.findall(f"ros2_control/joint[@name='{name}']/param")
        }
        assert float(params['min_position']) == low
        assert float(params['max_position']) == high


@pytest.mark.parametrize('model', _MODELS)
def test_native_mujoco_exports_only_position_commands(model):
    root = _process_urdf(model, ros2_control_hardware_type='mujoco')
    for joint in root.findall('ros2_control/joint'):
        assert {item.get('name') for item in joint.findall('command_interface')} == {'position'}


def test_so100_simulation_starts_in_ready_pose_without_changing_real_or_mock_start():
    expected = {
        'shoulder_pan_joint': 0.0,
        'shoulder_lift_joint': 1.5,
        'elbow_flex_joint': -1.5,
        'wrist_flex_joint': 0.0,
        'wrist_roll_joint': 0.0,
        'gripper_joint': 0.0,
    }
    for hardware in ('real', 'mock_components', 'mujoco'):
        root = _process_urdf('so100', ros2_control_hardware_type=hardware)
        for joint in root.findall('ros2_control/joint'):
            initial = joint.find("state_interface[@name='position']/param[@name='initial_value']")
            if hardware == 'mujoco':
                assert float(initial.text) == expected[joint.get('name')]
            else:
                assert initial is None


# ── SO101 parallel gripper (pgripper) ────────────────────────────────────────

_PGRIPPER_LINKS = {'gripper_link', 'gripper_pinion_link', 'left_jaw_link', 'right_jaw_link'}
_PGRIPPER_CAMERA_LINKS = {
    'wrist_camera_mount_link',
    'wrist_camera_body_link',
    'wrist_camera_frame',
    'wrist_camera_optical_frame',
}


def _xyz(element):
    return [float(v) for v in element.get('xyz').split()]


def test_so101_pgripper_is_opt_in():
    default = _process_urdf('so101')
    links = {link.get('name') for link in default.findall('link')}
    assert 'moving_jaw_link' in links
    assert not (_PGRIPPER_LINKS - {'gripper_link'}) & links
    off = _process_urdf('so101', pgripper='false')
    assert {link.get('name') for link in off.findall('link')} == links
    assert _limit(off, 'gripper_joint') == _limit(default, 'gripper_joint')


@pytest.mark.parametrize('six_dof', ('false', 'true'))
@pytest.mark.parametrize('camera', ('true', 'false'))
def test_so101_pgripper_chain_meshes_and_control_interfaces(camera, six_dof):
    root = _process_urdf(
        'so101', pgripper='true', wrist_camera_urdf=camera, **{'6dof': six_dof}
    )
    links = [link.get('name') for link in root.findall('link')]
    assert len(links) == len(set(links))
    assert _PGRIPPER_LINKS <= set(links)
    assert 'moving_jaw_link' not in links
    assert (_PGRIPPER_CAMERA_LINKS <= set(links)) == (camera == 'true')
    children = [j.find('child').get('link') for j in root.findall('joint')]
    assert len(children) == len(set(children))
    assert set(children) == set(links) - {'base_footprint'}
    # The gripper hangs from the wrist roll joint, with or without the yaw module before it.
    roll = root.find("joint[@name='wrist_roll_joint']")
    assert roll.find('child').get('link') == 'gripper_link'
    expected_parent = 'wrist_yaw_link' if six_dof == 'true' else 'wrist_link'
    assert roll.find('parent').get('link') == expected_parent
    # Only the pinion is driven; the jaws follow it.
    jaws = {'left_jaw_joint', 'right_jaw_joint'}
    movable = {j.get('name') for j in root.findall('joint') if j.get('type') != 'fixed'}
    controlled = {j.get('name') for j in root.findall('ros2_control/joint')}
    assert movable - jaws == controlled
    assert jaws <= movable
    paths = list(_mesh_paths(root))
    assert all(os.path.exists(os.path.join(_SHARE, path)) for path in paths)
    assert any('pgripper/pgripper_base.stl' in path for path in paths)
    assert not any('moving_jaw_so101' in path for path in paths)
    assert not any('wrist_roll_follower' in path for path in paths)
    assert any('pgripper_camera_mount.stl' in path for path in paths) == (camera == 'true')


def test_so101_pgripper_pinion_and_jaws():
    root = _process_urdf('so101', pgripper='true')
    pinion = root.find("joint[@name='gripper_joint']")
    assert pinion.get('type') == 'revolute'
    assert pinion.find('parent').get('link') == 'gripper_link'
    assert pinion.find('child').get('link') == 'gripper_pinion_link'
    assert pinion.find('axis').get('xyz') == '0 0 -1'
    assert _limit(root, 'gripper_joint') == (0.0, 2.17)
    travel = 2.17 * 0.0115
    for name, side, axis in (('left_jaw_joint', -1, 1), ('right_jaw_joint', 1, -1)):
        jaw = root.find(f"joint[@name='{name}']")
        assert jaw.get('type') == 'prismatic'
        mimic = jaw.find('mimic')
        assert mimic.get('joint') == 'gripper_joint'
        assert float(mimic.get('multiplier')) == 0.0115
        assert _limit(root, name) == pytest.approx((0.0, travel), abs=1e-4)
        # Each jaw starts on its own side and slides toward the centre as the pinion closes.
        x, ax = _xyz(jaw.find('origin'))[0], _xyz(jaw.find('axis'))[0]
        assert x * side > 0
        assert ax == axis
        assert abs(x + ax * travel) < abs(x)
    end_effector = root.find("joint[@name='end_effector_joint']")
    assert end_effector.find('parent').get('link') == 'gripper_link'
    assert _xyz(end_effector.find('origin')) == [0.0, 0.0, -0.0981]


def test_so101_pgripper_limits_reach_the_servo_but_arm_limits_are_untouched():
    default = _process_urdf('so101')
    root = _process_urdf('so101', pgripper='true')
    for joint in _MOVABLE_JOINTS[:-1]:
        assert _limit(root, joint) == _limit(default, joint)
    params = {
        p.get('name'): p.text
        for p in root.find("ros2_control/joint[@name='gripper_joint']").findall('param')
    }
    assert float(params['min_position']) == 0.0
    assert float(params['max_position']) == 2.17
    # The pinion range has its own arguments; the stock claw's gripper_lower/_upper skip it.
    custom = _process_urdf('so101', pgripper='true', pgripper_lower='0.1', pgripper_upper='2.0')
    assert _limit(custom, 'gripper_joint') == (0.1, 2.0)
    claw = _process_urdf('so101', pgripper='true', gripper_lower='-1', gripper_upper='1')
    assert _limit(claw, 'gripper_joint') == (0.0, 2.17)


def test_so101_pgripper_camera_sits_on_the_mount_and_looks_along_the_tool():
    from scipy.spatial.transform import Rotation

    root = _process_urdf('so101', pgripper='true')
    mount = root.find("joint[@name='wrist_camera_mount_joint']")
    assert mount.find('parent').get('link') == 'gripper_link'
    # The frame hangs off the camera body, which hangs off the mount: compose the chain.
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}
    rotation = Rotation.identity()
    link = 'wrist_camera_optical_frame'
    while link != 'gripper_link':
        origin = by_child[link].find('origin')
        rpy = [float(v) for v in origin.get('rpy').split()]
        rotation = Rotation.from_euler('xyz', rpy) * rotation
        link = by_child[link].find('parent').get('link')
    axis = rotation.apply([0, 0, 1])
    # The tool points along -Z of gripper_link; the camera is on the +Y side, as on the stock one.
    # The stock camera relation keeps its 0.18 degree tilt, so calibration stays comparable.
    assert axis == pytest.approx([0, 0, -1], abs=5e-3)
    assert _xyz(root.find("joint[@name='wrist_camera_body_joint']/origin"))[1] > 0.05


@pytest.mark.parametrize('six_dof', ['false', 'true'])
@pytest.mark.parametrize(
    'pose',
    [
        {},
        {'shoulder_lift_joint': 1.72, 'elbow_flex_joint': -1.55, 'wrist_flex_joint': -0.99},
    ],
    ids=['zeros', 'rest'],
)
def test_so101_pgripper_at_roll_zero_has_vertical_plane_jaws_and_the_camera_on_the_minus_y_side(
    six_dof, pose
):
    """At roll 0 the jaws slide in the arm's vertical plane and the camera is on the -Y side."""
    import numpy as np
    from scipy.spatial.transform import Rotation

    root = _process_urdf('so101', pgripper='true', **{'6dof': six_dof})
    by_child = {j.find('child').get('link'): j for j in root.findall('joint')}

    def world(link):
        chain = []
        while link != 'base_link':
            chain.append(by_child[link])
            link = by_child[link].find('parent').get('link')
        transform = np.eye(4)
        for joint in reversed(chain):
            origin = joint.find('origin')
            step = np.eye(4)
            step[:3, :3] = Rotation.from_euler(
                'xyz', [float(v) for v in origin.get('rpy', '0 0 0').split()]
            ).as_matrix()
            step[:3, 3] = [float(v) for v in origin.get('xyz', '0 0 0').split()]
            if joint.get('type') == 'revolute' and joint.get('name') in pose:
                axis = [float(v) for v in joint.find('axis').get('xyz').split()]
                step[:3, :3] = step[:3, :3] @ Rotation.from_rotvec(
                    np.array(axis) * pose[joint.get('name')]
                ).as_matrix()
            transform = transform @ step
        return transform

    gripper = world('gripper_link')
    jaw_axis = gripper[:3, :3] @ [1, 0, 0]  # the jaws slide along gripper_link X
    to_camera = world('wrist_camera_body_link')[:3, 3] - gripper[:3, 3]
    assert abs(jaw_axis[1]) < 0.1, jaw_axis  # no sideways component
    assert to_camera[1] < -0.03, to_camera  # the camera is on the -Y side


# ── per-joint motor specs ────────────────────────────────────────────────────


def _speed_caps(root):
    """Return {joint: max_velocity_steps} from the ros2_control block."""
    caps = {}
    for joint in root.findall('ros2_control/joint'):
        params = {p.get('name'): p.text for p in joint.findall('param')}
        if 'max_velocity_steps' in params:
            # torque numbers only identify the motor: they are not a parameter
            assert 'stall_torque' not in params, joint.get('name')
            caps[joint.get('name')] = int(params['max_velocity_steps'])
    return caps


def _effort_limit(root, joint):
    return float(root.find(f"joint[@name='{joint}']/limit").get('effort'))


@pytest.mark.parametrize('six_dof', ['false', 'true'])
def test_so101_speed_is_not_capped_by_default(six_dof):
    """65535 steps/s is the protocol maximum: no cap. The effort limit stays the one constant."""
    root = _process_urdf('so101', **{'6dof': six_dof})
    caps = _speed_caps(root)
    expected = {'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_flex_joint',
                'wrist_flex_joint', 'wrist_roll_joint', 'gripper_joint'}
    if six_dof == 'true':
        expected.add('wrist_yaw_joint')
    assert set(caps) == expected
    for joint, steps in caps.items():
        assert steps == 65535, joint
        assert _effort_limit(root, joint) == pytest.approx(2.942), joint


def test_so101_speed_cap_can_differ_per_joint():
    """Different STS models on one bus: capping the elbow changes only the elbow."""
    root = _process_urdf('so101', elbow_flex_max_velocity_steps=5120)
    caps = _speed_caps(root)
    assert caps['elbow_flex_joint'] == 5120
    for joint in ('shoulder_pan_joint', 'shoulder_lift_joint', 'wrist_flex_joint',
                  'wrist_roll_joint', 'gripper_joint'):
        assert caps[joint] == 65535, joint
    for joint in caps:
        assert _effort_limit(root, joint) == pytest.approx(2.942), joint
    elbow = {
        p.get('name'): p.text
        for p in root.findall("ros2_control/joint[@name='elbow_flex_joint']/param")
    }
    assert float(elbow['max_velocity']) == pytest.approx(5120 * 2 * math.pi / 4096)


def test_so101_pgripper_meshes_carry_their_licence_and_provenance():
    folder = os.path.join(_SHARE, 'meshes', 'so101', 'pgripper')
    for name in ('LICENSE.txt', 'README.md'):
        assert os.path.isfile(os.path.join(folder, name))
    with open(os.path.join(folder, 'LICENSE.txt')) as f:
        assert 'Apache License' in f.read()
    with open(os.path.join(folder, 'README.md')) as f:
        text = f.read()
    assert 'norma-core/norma-core' in text
    assert re.search(r'\b[0-9a-f]{40}\b', text)

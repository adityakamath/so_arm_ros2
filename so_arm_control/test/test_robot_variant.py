"""Joint selection must agree across the description, chained controllers and bridge."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
from so_arm_control.utilities import load_urdf_config
import yaml

ROOT = Path(__file__).resolve().parents[2]


def _capture_launch(package, filename, **arguments):
    spec = importlib.util.spec_from_file_location(
        'tested_launch', ROOT / package / 'launch' / filename
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(arguments)
    captured = []
    real_node = module.Node

    def capture(*args, **kwargs):
        captured.append(kwargs)
        return real_node(*args, **kwargs)

    with patch.object(module, 'Node', capture):
        module.launch_setup(context)
    return captured, context


def _robot_description(node, context):
    value = node['parameters'][0]['robot_description']
    return ET.fromstring(value.evaluate(context) if hasattr(value, 'evaluate') else value)


@pytest.mark.parametrize('model, enabled', [('so100', False), ('so101', False), ('so101', True)])
def test_joint_lists_match_the_selected_urdf(model, enabled):
    nodes, context = _capture_launch(
        'so_arm_control',
        'control.launch.py',
        model=model,
        **{'6dof': str(enabled).lower(), 'use_mock': 'true'},
    )
    manager = next(
        node
        for node in nodes
        if node['package'] == 'controller_manager' and node['executable'] == 'ros2_control_node'
    )
    robot = _robot_description(manager, context)
    movable = {j.get('name') for j in robot.findall('joint') if j.get('type') == 'revolute'}
    arm = movable - {'gripper_joint'}
    selected = yaml.safe_load(Path(manager['parameters'][1]).read_text())
    params = {
        name.removeprefix('/**/'): data['ros__parameters'] for name, data in selected.items()
    }
    for controller in ('so_arm_controller', 'joint_state_broadcaster'):
        assert set(params[controller]['joints']) == movable
    assert set(params['droop_compensator']['joints']) == arm
    assert set(params['arm_trajectory_controller']['joints']) == arm
    assert set(params['so_arm_controller']['command_joints']) == {
        *(f'droop_compensator/{name}' for name in arm),
        'gripper_joint',
    }
    assert params['droop_compensator']['compensated_joints'] == [
        'shoulder_lift_joint',
        'elbow_flex_joint',
        'wrist_flex_joint',
    ]
    bridge = next(node for node in nodes if node.get('executable') == 'joint_trajectory_bridge')
    assert set(bridge['parameters'][0]['joint_names']) == movable
    original = yaml.safe_load((ROOT / 'so_arm_control/config/control.yaml').read_text())
    assert 'wrist_yaw_joint' not in original['/**/droop_compensator']['ros__parameters']['joints']
    if enabled:
        assert params['arm_trajectory_controller']['constraints']['wrist_yaw_joint']['goal'] > 0


@pytest.mark.parametrize(
    'package, filename',
    [
        ('so_arm_control', 'control.launch.py'),
        ('so_arm_bringup', 'teleop.launch.py'),
        ('so_arm_moveit', 'move_group.launch.py'),
        ('so_arm_bringup', 'record_replay.launch.py'),
    ],
)
def test_unsupported_six_dof_model_is_rejected(package, filename):
    with pytest.raises(ValueError, match='only for so101'):
        _capture_launch(package, filename, model='so100', **{'6dof': 'true'})


@pytest.mark.parametrize('enabled', [False, True])
def test_control_and_moveit_generate_the_same_robot_and_motor_ids(enabled):
    arguments = {'6dof': str(enabled).lower(), 'use_mock': 'true'}
    control_nodes, control_context = _capture_launch(
        'so_arm_control', 'control.launch.py', **arguments
    )
    moveit_nodes, moveit_context = _capture_launch(
        'so_arm_moveit', 'move_group.launch.py', **arguments
    )
    control = next(
        node
        for node in control_nodes
        if node['package'] == 'controller_manager' and node['executable'] == 'ros2_control_node'
    )
    planner = next(node for node in moveit_nodes if node['package'] == 'moveit_ros_move_group')
    roots = [
        _robot_description(control, control_context),
        _robot_description(planner, moveit_context),
    ]
    ids = [
        {
            joint.get('name'): joint.find("param[@name='motor_id']").text
            for joint in root.findall('ros2_control/joint')
        }
        for root in roots
    ]
    assert ids[0] == ids[1]
    for root in roots:
        root.remove(root.find('ros2_control'))
    assert ET.tostring(roots[0]) == ET.tostring(roots[1])
    mapping = planner['parameters'][5]['moveit_simple_controller_manager'][
        'arm_trajectory_controller'
    ]
    expected = {
        j.get('name')
        for j in roots[0].findall('joint')
        if j.get('type') == 'revolute' and j.get('name') != 'gripper_joint'
    }
    assert set(mapping['joints']) == expected


@pytest.mark.parametrize('enabled', [False, True])
@pytest.mark.parametrize('parent, namespace', [('', ''), ('', 'arm'), ('/fleet', 'arm')])
@pytest.mark.parametrize('camera', [False, True])
def test_mujoco_launch_matches_urdf_joints_limits_and_camera(enabled, parent, namespace, camera):
    spec = importlib.util.spec_from_file_location(
        'control_launch', ROOT / 'so_arm_control/launch/control.launch.py'
    )
    control = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(control)
    context = LaunchContext()
    for action in control.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(
        {
            '6dof': str(enabled).lower(),
            'ros2_control_hardware_type': 'mujoco',
            'mujoco_headless': 'true',
            'wrist_camera_urdf': str(camera).lower(),
            'ros_namespace': parent,
            'namespace': namespace,
        }
    )
    captured = []
    real_node = control.Node

    def capture(*args, **kwargs):
        captured.append(kwargs)
        return real_node(*args, **kwargs)

    with patch.object(control, 'Node', capture):
        control.launch_setup(context)  # construct actions only; never start a simulator/node
    simulator = next(node for node in captured if node['package'] == 'mujoco_ros2_control')
    urdf = ET.fromstring(simulator['parameters'][0]['robot_description'].evaluate(context))
    ids = {
        j.get('name'): int(j.find("param[@name='motor_id']").text)
        for j in urdf.findall('ros2_control/joint')
    }
    assert ids['wrist_roll_joint'] == (6 if enabled else 5)
    assert ids['gripper_joint'] == (7 if enabled else 6)
    if enabled:
        assert ids['wrist_yaw_joint'] == 5
    assert len(set(ids.values())) == len(ids)
    config = yaml.safe_load(Path(simulator['parameters'][1]).read_text())
    assert config['/**/droop_compensator']['ros__parameters']['interfaces'] == ['position']
    for controller in ('so_arm_controller', 'arm_trajectory_controller'):
        assert config[f'/**/{controller}']['ros__parameters']['command_interfaces'] == ['position']
    full_namespace = '/'.join(part.strip('/') for part in (parent, namespace) if part)
    service = f'/{full_namespace}/emergency_stop' if full_namespace else '/emergency_stop'
    assert {'mujoco_plugins.emergency_stop_plugin.service_name': service} in simulator[
        'parameters'
    ]
    manager = f'/{full_namespace}/controller_manager' if full_namespace else '/controller_manager'
    for spawner in (node for node in captured if node.get('executable') == 'spawner'):
        assert spawner['namespace'] == (f'/{full_namespace}' if full_namespace else '/')
        assert spawner['arguments'][spawner['arguments'].index('-c') + 1] == manager
    for joint in urdf.findall('ros2_control/joint'):
        assert [c.get('name') for c in joint.findall('command_interface')] == ['position']
    model_path = urdf.find("ros2_control/hardware/param[@name='mujoco_model']").text
    mjcf = ET.parse(model_path).getroot()
    urdf_joints = {j.get('name'): j for j in urdf.findall('joint') if j.get('type') == 'revolute'}
    sim_joints = {j.get('name'): j for j in mjcf.findall('.//body/joint')}
    assert urdf_joints.keys() == sim_joints.keys()
    assert len(urdf_joints) == (7 if enabled else 6)
    wrist_names = ['wrist_flex_joint', 'wrist_roll_joint']
    if enabled:
        wrist_names.append('wrist_yaw_joint')
    for name in wrist_names:
        expected = tuple(float(urdf_joints[name].find('limit').get(k)) for k in ('lower', 'upper'))
        assert tuple(map(float, sim_joints[name].get('range').split())) == pytest.approx(expected)
    assert (mjcf.find('.//camera') is not None) == camera
    assert (urdf.find("link[@name='wrist_camera_mount_link']") is not None) == camera
    if camera:
        frame_prefix = f'{namespace}/' if namespace else ''
        assert {
            'mujoco_plugins.mujoco_camera_plugin.wrist_cam.frame_name': (
                f'{frame_prefix}wrist_camera_' 'optical_frame'
            ),
        } in simulator['parameters']
        plugin_file = next(
            path
            for path in simulator['parameters']
            if isinstance(path, str)
            and path.endswith('mujoco_ros2_control_plugins_so101_camera.yaml')
        )
        params = yaml.safe_load(Path(plugin_file).read_text())['/**']['ros__parameters']
        camera_params = params['mujoco_plugins']['mujoco_camera_plugin']['wrist_cam']
        assert camera_params['image_topic'] == 'image_raw'
        assert camera_params['info_topic'] == 'camera_info'


def test_failed_spawner_stops_startup_instead_of_activating_more_controllers():
    from launch.actions import EmitEvent

    spec = importlib.util.spec_from_file_location(
        'control_launch', ROOT / 'so_arm_control/launch/control.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    following = object()
    assert module._continue_startup(
        SimpleNamespace(returncode=0), None, next_spawner=following
    ) == [following]
    assert module._continue_startup(SimpleNamespace(returncode=0), None) == []
    failed = module._continue_startup(SimpleNamespace(returncode=1), None, next_spawner=following)
    assert len(failed) == 1 and isinstance(failed[0], EmitEvent)
    failed_final = module._continue_startup(SimpleNamespace(returncode=1), None)
    assert len(failed_final) == 1 and isinstance(failed_final[0], EmitEvent)


@pytest.mark.parametrize('override, mock', [('', True), ('false', False)])
def test_droop_profile_respects_mock_setting_from_yaml_and_launch_override(override, mock):
    real_load = yaml.safe_load

    def load(stream):
        data = real_load(stream)
        if getattr(stream, 'name', '').endswith('/config/urdf_config.yaml'):
            data['use_mock'] = True
        return data

    with patch.object(yaml, 'safe_load', side_effect=load):
        nodes, context = _capture_launch('so_arm_control', 'control.launch.py', use_mock=override)
    manager = next(
        node
        for node in nodes
        if node['package'] == 'controller_manager'
        and node.get('executable') == 'ros2_control_node'
    )
    description = _robot_description(manager, context)
    assert (
        description.find("ros2_control/hardware/param[@name='enable_mock_mode']").text
        == str(mock).lower()
    )
    resolved = yaml.safe_load(Path(manager['parameters'][1]).read_text())
    assert resolved['/**/droop_compensator']['ros__parameters']['enabled'] is (not mock)


def test_load_urdf_config_is_flat_and_holds_the_models_own_values():
    path = Path(get_package_share_directory('so_arm_description')) / 'config' / 'urdf_config.yaml'
    so101, so100 = load_urdf_config(path, 'so101'), load_urdf_config(path, 'so100')
    for config in (so100, so101):
        assert not any(isinstance(value, dict) for value in config.values())
        assert config['serial_port'] == '/dev/ttySERVO'  # shared keys reach both
    assert so101['shoulder_lift_upper'] == 1.82 and so100['shoulder_lift_upper'] == 3.5
    assert 'shoulder_lift_initial_position' in so101  # the SO101 rests at its start pose
    assert not any(key.endswith('_initial_position') for key in so100)  # the SO100 starts at zero
    assert so100['elbow_flex_max_velocity_steps'] == so101['elbow_flex_max_velocity_steps']


@pytest.mark.parametrize(
    'model, lower, upper', [('so100', 0.0, 3.5), ('so101', -1.73, 1.82)]
)
def test_the_urdf_joint_limits_are_the_models_own(model, lower, upper):
    nodes, context = _capture_launch(
        'so_arm_control', 'control.launch.py', model=model, use_mock='true'
    )
    manager = next(
        node
        for node in nodes
        if node['package'] == 'controller_manager' and node['executable'] == 'ros2_control_node'
    )
    limit = _robot_description(manager, context).find("joint[@name='shoulder_lift_joint']/limit")
    assert (float(limit.get('lower')), float(limit.get('upper'))) == (lower, upper)


def test_pgripper_joint_lists_and_range_come_from_the_pgripper_urdf():
    nodes, context = _capture_launch(
        'so_arm_control', 'control.launch.py', model='so101', pgripper='true', use_mock='true'
    )
    manager = next(
        node
        for node in nodes
        if node['package'] == 'controller_manager' and node['executable'] == 'ros2_control_node'
    )
    robot = _robot_description(manager, context)
    limit = robot.find("joint[@name='gripper_joint']/limit")
    # The stock claw range from urdf_config.yaml must not reach the pinion.
    assert (float(limit.get('lower')), float(limit.get('upper'))) == (0.0, 2.17)
    movable = {j.get('name') for j in robot.findall('joint') if j.get('type') == 'revolute'}
    selected = yaml.safe_load(Path(manager['parameters'][1]).read_text())
    joints = selected['/**/joint_state_broadcaster']['ros__parameters']['joints']
    assert set(joints) == movable


def test_pgripper_is_refused_on_real_hardware_unless_overridden():
    arguments = {'model': 'so101', 'pgripper': 'true', 'ros2_control_hardware_type': 'real'}
    with pytest.raises(ValueError, match='allow_unverified_hardware'):
        _capture_launch('so_arm_control', 'control.launch.py', **arguments)
    _capture_launch(
        'so_arm_control', 'control.launch.py', allow_unverified_hardware='true', **arguments
    )
    # Mock hardware needs no override.
    _capture_launch('so_arm_control', 'control.launch.py', use_mock='true', **arguments)


@pytest.mark.parametrize(
    'package, filename',
    [
        ('so_arm_control', 'control.launch.py'),
        ('so_arm_moveit', 'move_group.launch.py'),
    ],
)
def test_pgripper_is_rejected_for_so100(package, filename):
    with pytest.raises(ValueError, match='only for so101'):
        _capture_launch(package, filename, model='so100', pgripper='true')

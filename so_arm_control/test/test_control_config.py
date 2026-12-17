#!/usr/bin/env python3
"""
Tests for so_arm_control config files and launch argument surface.

Config tests: validate YAML structure and required keys without starting any nodes.
Launch tests: validate argument declarations using `ros2 launch --show-arguments`.
"""

import os
from pathlib import Path
import subprocess

from so_arm_control.utilities import deep_merge, load_config
import yaml

# Resolve source package root (works with both symlink-install and regular install).
_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_CFG = os.path.join(_PKG_SRC, 'config')


def _load(name):
    """Load a config yaml, stripping node names' leading '/**/' wildcard-namespace prefix."""
    with open(os.path.join(_CFG, name)) as f:
        raw = yaml.safe_load(f)
    return {key.removeprefix('/**/'): value for key, value in raw.items()}


def _show_arguments(package, launch_file):
    result = subprocess.run(
        ['ros2', 'launch', '--show-arguments', package, launch_file],
        capture_output=True,
        text=True,
        timeout=30,
    )
    return result.stdout + result.stderr


# ── control.yaml ─────────────────────────────────────────────────────────────


class TestControlYaml:

    def setup_method(self):
        self.cfg = _load('control.yaml')

    def test_update_rate_positive(self):
        rate = self.cfg['controller_manager']['ros__parameters']['update_rate']
        assert isinstance(rate, (int, float)) and rate > 0

    def test_controllers_registered_with_expected_types(self):
        types = self.cfg['controller_manager']['ros__parameters']
        assert types['so_arm_controller']['type'] == (
            'joint_trajectory_controller/JointTrajectoryController'
        )
        assert types['joint_state_broadcaster']['type'] == (
            'joint_state_broadcaster/JointStateBroadcaster'
        )
        assert types['state_interfaces_broadcaster']['type'] == (
            'state_interfaces_broadcaster/StateInterfacesBroadcaster'
        )

    def test_so_arm_controller_commands_arm_and_gripper(self):
        joints = self.cfg['so_arm_controller']['ros__parameters']['joints']
        assert 'gripper_joint' in joints
        assert len(joints) == 6

    def test_moveit_controller_checks_tracking_for_every_arm_joint(self):
        params = self.cfg['arm_trajectory_controller']['ros__parameters']
        constraints = params['constraints']
        assert constraints['goal_time'] > 0
        assert constraints['stopped_velocity_tolerance'] > 0
        for joint in params['joints']:
            assert constraints[joint]['goal'] > 0
            assert constraints[joint].get('trajectory', 0) == 0
        assert 'gripper_joint' not in constraints

    def test_joint_state_broadcaster_covers_every_commanded_joint(self):
        jsb_joints = set(self.cfg['joint_state_broadcaster']['ros__parameters']['joints'])
        commanded_joints = set(self.cfg['so_arm_controller']['ros__parameters']['joints'])
        assert commanded_joints <= jsb_joints


# ── joint_trajectory_bridge.yaml ──────────────────────────────────────────────

# ── controller_modes.yaml ────────────────────────────────────────────────────


class TestControllerModes:
    """Check that controllers sharing joints are loaded together but never active together."""

    def setup_method(self):
        with open(os.path.join(_CFG, 'controller_modes.yaml')) as f:
            self.modes = yaml.safe_load(f)
        self.declared = set(_load('control.yaml')['controller_manager']['ros__parameters']) - {
            'update_rate',
            'statistics_publish_rate',
            'enforce_command_limits',
            'handle_exceptions',
        }

    def test_default_mode_is_teleop_with_the_bridge_controller(self):
        assert self.modes['default_mode'] == 'teleop'
        assert self.modes['modes']['teleop'] == ['so_arm_controller']

    def test_every_named_controller_is_declared(self):
        named = set(self.modes['always'])
        for controllers in self.modes['modes'].values():
            named |= set(controllers)
        assert named <= self.declared, named - self.declared

    def test_every_declared_motion_controller_is_in_some_mode(self):
        in_modes = {c for names in self.modes['modes'].values() for c in names}
        assert self.declared - set(self.modes['always']) == in_modes

    def test_no_mode_activates_two_controllers_on_the_same_joints(self):
        cfg = _load('control.yaml')
        for mode, names in self.modes['modes'].items():
            claimed = {}
            for name in names:
                params = cfg[name]['ros__parameters']
                for joint in params.get('joints', [params.get('joint')]):
                    assert joint not in claimed, f'{mode}: {joint} by {claimed[joint]} and {name}'
                    claimed[joint] = name

    def test_moveit_modes_leave_so_arm_controller_inactive(self):
        assert 'so_arm_controller' not in self.modes['modes']['moveit']


class TestJointTrajectoryBridgeYaml:

    def setup_method(self):
        self.cfg = _load('joint_trajectory_bridge.yaml')
        self.params = self.cfg['joint_trajectory_bridge']['ros__parameters']

    def test_required_keys_present(self):
        for key in (
            'input_topic',
            'output_topic',
            'robot_description_topic',
            'joint_states_topic',
            'joint_names',
            'min_time_from_start',
            'enable_self_collision_check',
        ):
            assert key in self.params, f"Missing key '{key}' in joint_trajectory_bridge.yaml"

    def test_topics_are_relative_for_namespace_support(self):
        """
        Check that command topics and services can be isolated by ROS namespaces.

        Absolute (leading '/') topics/services can't be isolated by leader/follower
        namespacing - see docs/plans/2026-08-14-leader-follower-launch-design.md.
        """
        for key in (
            'input_topic',
            'output_topic',
            'robot_description_topic',
            'joint_states_topic',
        ):
            assert not self.params[key].startswith('/'), f"'{key}' must not be absolute"

    def test_joint_names_include_gripper(self):
        """The bridge commands the full 6-DOF set - gripper flows through so_arm_controller too."""
        names = self.params['joint_names']
        assert isinstance(names, list) and len(names) == 6
        assert 'gripper_joint' in names

    def test_bridge_controller_and_moveit_joint_lists_agree(self):
        controllers = _load('control.yaml')
        bridge = self.params['joint_names']
        assert bridge == controllers['so_arm_controller']['ros__parameters']['joints']
        moveit_path = (
            Path(_PKG_SRC).parent / 'so_arm_moveit' / 'config' / 'moveit_controllers.yaml'
        )
        moveit = yaml.safe_load(moveit_path.read_text(encoding='utf-8'))
        moveit_controllers = moveit['moveit_simple_controller_manager']
        assert bridge == (
            moveit_controllers['arm_trajectory_controller']['joints']
            + moveit_controllers['gripper_controller']['joints']
        )

    def test_self_collision_check_enabled_by_default(self):
        """Safety default: collision checking must be on unless explicitly overridden."""
        assert self.params['enable_self_collision_check'] is True

    def test_output_topic_feeds_so_arm_controller(self):
        assert self.params['output_topic'] == 'so_arm_controller/joint_trajectory'


# ── teleop.yaml ──────────────────────────────────────────────────────────────


class TestTeleopYaml:

    def setup_method(self):
        self.cfg = _load('teleop.yaml')

    def test_deadman_buttons_defined_and_shared(self):
        """Cartesian and gripper teleop must share a deadman - else one moves unsafely alone."""
        params = self.cfg['joy_teleop']['ros__parameters']
        teleop_deadman = params['teleop']['deadman_buttons']
        gripper_deadman = params['gripper_teleop']['deadman_buttons']
        assert len(teleop_deadman) > 0
        assert teleop_deadman == gripper_deadman

    def test_toggle_services_present(self):
        actions = self.cfg['joy_teleop']['ros__parameters']
        for svc in ('estop_toggle', 'joint_state_switch_toggle'):
            assert svc in actions, f"Missing toggle service '{svc}' in teleop.yaml"

    def test_bool_toggle_node_has_emergency_stop(self):
        toggles = self.cfg['bool_toggle_node']['ros__parameters']['toggles']
        assert 'emergency_stop' in toggles
        assert 'joint_state_switch' in toggles

    def test_each_toggle_has_required_fields(self):
        params = self.cfg['bool_toggle_node']['ros__parameters']
        for name in params['toggles']:
            assert name in params, f"Toggle '{name}' missing from params"
            assert 'trigger_service' in params[name]
            assert 'target_service' in params[name]
            assert 'initial_state' in params[name]

    def test_emergency_stop_toggle_targets_hardware_service(self):
        """Emergency_stop's target_service is owned by the hardware interface, not this pkg."""
        estop = self.cfg['bool_toggle_node']['ros__parameters']['emergency_stop']
        target = estop['target_service']
        assert target == 'emergency_stop'

    def test_joint_state_switch_node_priority_order(self):
        """Ik is the fallback (last); replay is highest so it can lock out teleop."""
        inputs = self.cfg['joint_state_switch_node']['ros__parameters']['inputs']
        assert inputs[-1] == 'ik'
        assert inputs[0] == 'replay'

    def test_replay_input_watches_record_replay_nodes_status_topic(self):
        params = self.cfg['joint_state_switch_node']['ros__parameters']
        assert params['replay.status_topic'] == 'replay_active'

    def test_ik_input_has_no_switch_service(self):
        """The fallback input has neither service - _active_input_name() treats it as default."""
        params = self.cfg['joint_state_switch_node']['ros__parameters']
        assert 'ik.own_service' not in params
        assert 'ik.status_topic' not in params

    def test_teleop_ik_publish_rate_matches_control_yaml_update_rate(self):
        """Check that teleop IK and the controller manager use the same publication rate."""
        ik_rate = self.cfg['teleop_ik_node']['ros__parameters']['publish_rate']
        control_cfg = _load('control.yaml')
        update_rate = control_cfg['controller_manager']['ros__parameters']['update_rate']
        assert ik_rate == update_rate


# record_replay.yaml moved to so_arm_bringup along with record_replay_node itself - see
# so_arm_bringup/test/test_bringup_config.py's TestRecordReplayYaml.


# ── launch argument surface ───────────────────────────────────────────────────


class TestControlLaunchArgs:
    EXPECTED_ARGS = [
        'model',
        '6dof',
        'pgripper',
        'allow_unverified_hardware',
        'serial_port',
        'use_mock',
        'use_sim_time',
        'ros2_control_hardware_type',
        'mujoco_headless',
        'frame_prefix',
        'namespace',
        'controller_mode',
        'wrist_camera_urdf',
    ]

    def test_expected_args_declared(self):
        output = _show_arguments('so_arm_control', 'control.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in control.launch.py"

    def test_model_choices_restricted_to_supported_arms(self):
        output = _show_arguments('so_arm_control', 'control.launch.py')
        assert 'so100' in output
        assert 'so101' in output


class TestTeleopLaunchArgs:
    EXPECTED_ARGS = ['frame_prefix', 'namespace']

    def test_expected_args_declared(self):
        """
        Check that teleop exposes its expected launch arguments.

        teleop.launch.py loads teleop.yaml directly, plus this leader-follower override arg -
        see control.launch.py's own frame_prefix for the matching control-side arg.
        record/replay args moved to so_arm_bringup's record_replay.launch.py along with
        record_replay_node.
        """
        output = _show_arguments('so_arm_control', 'teleop.launch.py')
        for arg in self.EXPECTED_ARGS:
            assert arg in output, f"Expected argument '{arg}' not in teleop.launch.py"


# ── six_dof.yaml ─────────────────────────────────────────────────────────────


def _with_yaw(names):
    """Return the stock joint list with the 6-DoF wrist's yaw joint before the roll joint."""
    result = []
    for name in names:
        if name.endswith('wrist_roll_joint'):
            result.append(name.replace('wrist_roll_joint', 'wrist_yaw_joint'))
        result.append(name)
    return result


class TestSixDofOverlay:
    """The overlay repeats the stock lists with yaw added; these tests keep the two in step."""

    def setup_method(self):
        self.overlay = _load('six_dof.yaml')

    def test_every_section_names_a_config_file_in_this_folder(self):
        for name in self.overlay:
            assert os.path.exists(os.path.join(_CFG, name)), name

    def test_every_joint_list_with_a_roll_joint_has_a_matching_overlay_list(self):
        overlay = self.overlay['control.yaml']
        for node, section in _load('control.yaml').items():
            params = section.get('ros__parameters', {}) if isinstance(section, dict) else {}
            for field in ('joints', 'command_joints'):
                names = params.get(field, [])
                if any(name.endswith('wrist_roll_joint') for name in names):
                    merged = overlay[f'/**/{node}']['ros__parameters'][field]
                    assert merged == _with_yaw(names), f'{node}.{field}'

    def test_yaw_has_the_same_tracking_goal_as_roll(self):
        stock = _load('control.yaml')['arm_trajectory_controller']['ros__parameters']
        overlay = self.overlay['control.yaml']['/**/arm_trajectory_controller']
        overlay = overlay['ros__parameters']
        constraints = stock['constraints']
        assert overlay['constraints']['wrist_yaw_joint'] == constraints['wrist_roll_joint']

    def test_bridge_joints_are_the_stock_ones_with_yaw(self):
        stock = _load('joint_trajectory_bridge.yaml')['joint_trajectory_bridge']
        stock = stock['ros__parameters']
        overlay = self.overlay['joint_trajectory_bridge.yaml']['/**/joint_trajectory_bridge']
        assert overlay['ros__parameters']['joint_names'] == _with_yaw(stock['joint_names'])

    def test_load_config_merges_the_overlay_only_for_the_six_dof_variant(self):
        path = os.path.join(_CFG, 'control.yaml')
        stock = yaml.safe_load(open(path))
        assert load_config(path) == stock
        merged = load_config(path, six_dof=True)['/**/so_arm_controller']['ros__parameters']
        assert 'wrist_yaw_joint' in merged['joints']
        assert 'wrist_yaw_joint' not in stock['/**/so_arm_controller']['ros__parameters']['joints']

    def test_deep_merge_merges_maps_and_replaces_lists(self):
        base = {'a': {'x': 1, 'y': [1, 2]}, 'b': 2}
        merged = deep_merge(base, {'a': {'y': [3], 'z': 4}})
        assert merged == {'a': {'x': 1, 'y': [3], 'z': 4}, 'b': 2}
        assert base == {'a': {'x': 1, 'y': [1, 2]}, 'b': 2}

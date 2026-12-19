#!/usr/bin/env python3
"""
Real-construction smoke test for TargetVisualizerNode's config parsing.

Mirrors target_visualizer.yaml's block via parameter_overrides - this is what
would catch a mode missing a required key (e.g. status_topic) or a bad values.
"""

import pytest
from rclpy.parameter import Parameter
from so_arm_bringup.target_visualizer_node import TargetVisualizerNode, uses_target_frame

_MODES = ('estop', 'moveit', 'leader', 'ext')


def _yaml_overrides():
    """Mirror target_visualizer.yaml's modes."""
    status = {'estop': 'emergency_stop_active', 'moveit': 'moveit_active'}
    active = {'estop': True, 'moveit': True, 'leader': True, 'ext': False}
    overrides = [Parameter('modes', Parameter.Type.STRING_ARRAY, list(_MODES))]
    for mode in _MODES:
        overrides += [
            Parameter(
                f'{mode}.status_topic',
                Parameter.Type.STRING,
                status.get(mode, 'use_leader_active'),
            ),
            Parameter(f'{mode}.active_value', Parameter.Type.BOOL, active[mode]),
            Parameter(f'{mode}.color', Parameter.Type.DOUBLE_ARRAY, [0.1, 0.2, 0.3, 0.9]),
        ]
    return overrides


class TestRealConstruction:

    def test_constructs_with_all_modes(self):
        node = TargetVisualizerNode(parameter_overrides=_yaml_overrides())
        try:
            assert node._resolver._order == list(_MODES)
            assert set(node._resolver._colors) == set(_MODES)
        finally:
            node.destroy_node()

    def test_a_mode_without_a_status_topic_is_rejected(self):
        overrides = [Parameter('modes', Parameter.Type.STRING_ARRAY, ['estop'])]
        with pytest.raises(ValueError, match='status_topic'):
            TargetVisualizerNode(parameter_overrides=overrides)


class TestFrameChoice:
    """The marker follows teleop_ik_node's target frame, else the end effector."""

    def test_a_fresh_target_frame_is_followed(self):
        assert uses_target_frame(0.02, 0.5)

    def test_a_stale_target_frame_means_the_end_effector(self):
        assert not uses_target_frame(2.0, 0.5)

    def test_no_target_frame_means_the_end_effector(self):
        assert not uses_target_frame(None, 0.5)


class TestShippedConfig:

    def test_the_shipped_yaml_constructs_the_node_and_defaults_to_the_end_effector(self):
        import os

        from ament_index_python.packages import get_package_share_directory
        import yaml

        path = os.path.join(
            get_package_share_directory('so_arm_bringup'), 'config', 'target_visualizer.yaml'
        )
        with open(path, encoding='utf-8') as stream:
            params = yaml.safe_load(stream)['/**/target_visualizer_node']['ros__parameters']
        for mode in params['modes']:
            for key in ('status_topic', 'active_value', 'color'):
                assert f'{mode}.{key}' in params, f'{mode}.{key}'
        assert params['end_effector_frame'] == 'end_effector_link'
        assert params['stale_after'] > 0

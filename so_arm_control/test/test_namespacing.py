"""Check namespace/frame options on the launch files that actually consume them."""

import pytest
from test_robot_variant import _capture_launch


@pytest.mark.parametrize(
    'namespace, explicit, expected',
    [
        ('', '', ''),
        ('leader', '', 'leader/'),
        ('/leader/', '', 'leader/'),
        ('leader', 'custom/', 'custom/'),
        ('', 'leader/', 'leader/'),
    ],
)
def test_control_and_teleop_frame_prefixes_match(namespace, explicit, expected):
    args = {'namespace': namespace, 'frame_prefix': explicit, 'use_mock': 'true'}
    nodes, _ = _capture_launch('so_arm_control', 'control.launch.py', **args)
    publisher = next(node for node in nodes if node['package'] == 'robot_state_publisher')
    assert publisher['parameters'][1]['frame_prefix'] == expected
    nodes, _ = _capture_launch(
        'so_arm_control', 'teleop.launch.py', namespace=namespace, frame_prefix=explicit
    )
    ik = next(node for node in nodes if node.get('executable') == 'teleop_ik_node')
    if expected:
        assert ik['parameters'][1]['default_parent_frame'] == f'{expected}base_footprint'
        assert ik['parameters'][1]['target_frame'] == f'{expected}ik_target'
    else:
        assert 'default_parent_frame' not in ik['parameters'][1]

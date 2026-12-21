#!/usr/bin/env python3
"""
Node-level unit tests for JointStateSwitchNode: the fixed rest / leader / ext switch.

One real-construction smoke test runs the actual __init__ (parameters, subscriptions, service).
The rest call the real, unbound methods against a lightweight double with the same shape
(_inputs, _pub, _active_pub, ...): the production logic under test, without a full construction
per test case.
"""

import types

import pytest
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.joint_state_switch_node import JointStateSwitchNode
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

METHODS = (
    '_active_input_name',
    '_publish_selection',
    '_on_rest_status',
    '_on_enabled',
    '_on_measured',
    '_handle',
    '_on_use_leader',
    '_on_estop_change',
    '_on_timer',
    '_reported_input',
)


class TestRealConstruction:

    def test_constructs_without_error(self):
        node = JointStateSwitchNode(
            parameter_overrides=[
                Parameter('output_topic', Parameter.Type.STRING, '/joint_commands'),
                Parameter('leader.topic', Parameter.Type.STRING, '/leader/joint_states'),
                Parameter('ext.topic', Parameter.Type.STRING, '/joint_commands_ext'),
                Parameter('enabled_topic', Parameter.Type.STRING, '/moveit_active'),
                Parameter('enabled_invert', Parameter.Type.BOOL, True),
            ]
        )
        node.destroy_node()


def _make_double(node, *, max_velocity=None, period_s=0.02, use_leader=True):
    published = []
    active_published = []
    use_leader_published = []
    double = types.SimpleNamespace(
        _inputs={
            name: {'latest': None, 'max_velocity': 0.0} for name in ('rest', 'leader', 'ext')
        },
        _pub=types.SimpleNamespace(publish=published.append),
        _active_pub=types.SimpleNamespace(publish=active_published.append),
        _use_leader_pub=types.SimpleNamespace(publish=use_leader_published.append),
        _timer=types.SimpleNamespace(timer_period_ns=period_s * 1e9),
        _max_velocity=max_velocity or {},
        _default_velocity=2.0,
        _last_output=None,
        _estop_active=False,
        _measured={},
        _enabled=True,
        _enabled_invert=False,
        _rest_active=False,
        _use_leader=use_leader,
        get_logger=node.get_logger,
        get_clock=node.get_clock,
    )
    double.published = published
    double.active_published = active_published
    double.use_leader_published = use_leader_published
    for method in METHODS:
        setattr(double, method, types.MethodType(getattr(JointStateSwitchNode, method), double))
    return double


def _call_use_leader(double, value):
    return double._on_use_leader(
        SetBool.Request(data=value), SetBool.Response()
    )


class TestActiveInputName:

    def test_leader_ext_or_rest_with_rest_outranking_both_and_the_change_published(self, ros_node):
        assert _make_double(ros_node)._active_input_name() == 'leader'
        assert _make_double(ros_node, use_leader=False)._active_input_name() == 'ext'
        for use_leader in (True, False):
            double = _make_double(ros_node, use_leader=use_leader)
            double._on_rest_status(Bool(data=True))
            assert double._active_input_name() == 'rest'
            assert [m.data for m in double.active_published] == ['rest']
            double._on_rest_status(Bool(data=False))
            assert double._active_input_name() == ('leader' if use_leader else 'ext')


class TestUseLeaderService:

    def test_choosing_ext_is_reported_refused_while_disabled_and_keeps_the_rest_ramp(
        self, ros_node
    ):
        double = _make_double(ros_node)
        response = _call_use_leader(double, False)
        assert response.success
        assert double._active_input_name() == 'ext'
        assert [m.data for m in double.use_leader_published] == [False]
        assert [m.data for m in double.active_published] == ['ext']
        # Refused while disabled.
        double = _make_double(ros_node)
        double._enabled = False
        response = _call_use_leader(double, False)
        assert response.success is False
        assert double._active_input_name() == 'leader'
        assert double.use_leader_published == []
        # A choice during rest does not restart the ramp.
        double = _make_double(ros_node)
        double._on_rest_status(Bool(data=True))
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 0.75}
        _call_use_leader(double, False)  # rest is still forwarded
        assert double._last_output == {'j1': 0.75}


class TestHandle:

    @pytest.mark.parametrize('bad', [float('nan'), float('inf')])
    def test_input_is_recorded_without_publishing_and_a_bad_one_keeps_the_last_valid_target(
        self, ros_node, bad
    ):
        double = _make_double(ros_node)  # leader forwarded
        double._handle(JointState(name=['j1'], position=[0.1]), name='ext')  # not forwarded
        double._handle(JointState(name=['j1'], position=[bad]), name='ext')
        assert double._inputs['ext']['latest'] == {'j1': 0.1}
        double._handle(JointState(name=['j1'], position=[0.1]), name='leader')
        assert double.published == []


class TestOnTimer:

    def test_nothing_is_published_without_data_while_disabled_or_during_estop(self, ros_node):
        double = _make_double(ros_node)
        double._inputs['ext']['latest'] = {'j1': 1.0}  # not the forwarded one
        double._on_timer()
        assert double.published == []
        double._inputs['leader']['latest'] = {'j1': 1.0}
        double._enabled = False
        double._on_timer()
        assert double.published == []
        double._enabled = True
        double._on_estop_change(True)
        double._on_timer()
        assert double.published == []

    def test_bootstraps_to_the_first_sample_then_ramps_with_the_speed_caps(self, ros_node):
        double = _make_double(ros_node)
        double._inputs['leader']['latest'] = {'j1': 1.0}
        double._on_timer()
        assert list(double.published[0].position) == [1.0]  # no ramp on the first sample
        double = _make_double(ros_node, max_velocity={'j1': 1.0}, period_s=0.1)
        double._inputs['leader']['latest'] = {'j1': 0.0}
        double._on_timer()  # bootstrap
        double._inputs['ext']['latest'] = {'j1': 5.0}
        _call_use_leader(double, False)
        double._on_timer()
        assert double.published[-1].position[0] == pytest.approx(0.1)  # stepped, not 5.0
        # A takeover ramps from the measured pose.
        double = _make_double(ros_node, max_velocity={'j1': 5.0}, period_s=0.1)
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 0.75}
        double._inputs['ext']['latest'] = {'j1': -2.0}
        _call_use_leader(double, False)
        double._on_timer()
        assert double.published[-1].position[0] == pytest.approx(0.25 - 0.5)
        # The per-input speed cap limits the step.
        double = _make_double(ros_node, use_leader=False)
        double._inputs['ext'].update(latest={'j1': 10.0}, max_velocity=1.0)
        double._last_output = {'j1': 0.0}
        double._on_timer()
        assert double.published[-1].position[0] == pytest.approx(1.0 * 0.02)


class TestEnabled:

    def test_enabling_disabling_and_inverting_publish_the_change_and_restart_the_ramp(
        self, ros_node
    ):
        double = _make_double(ros_node, use_leader=False)
        double._enabled = False
        assert double._reported_input() == 'none'
        double = _make_double(ros_node, use_leader=False)
        double._enabled_invert = True
        double._on_enabled(Bool(data=True))  # MoveIt in control: off
        assert double._enabled is False
        double._on_enabled(Bool(data=False))  # teleop: on
        assert double._enabled is True
        assert [m.data for m in double.active_published] == ['none', 'ext']
        # Enabling starts the ramp from the measured pose.
        double = _make_double(ros_node)
        double._enabled = False
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 3.0}
        double._on_enabled(Bool(data=True))
        assert double._enabled and double._last_output == {'j1': 0.25}

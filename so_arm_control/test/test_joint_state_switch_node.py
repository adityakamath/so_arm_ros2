#!/usr/bin/env python3
"""
Node-level unit tests for JointStateSwitchNode's priority-ordered, velocity-limited switching.

Covers _active_input_name, _set_active, _handle, and the timer-driven velocity-limited ramp
in _on_timer, plus one real-construction smoke test (TestRealConstruction) that exercises the
actual __init__ via its parameter_overrides passthrough - this is what would have caught
_own_switch_cb/_on_observed_event being referenced but undefined, a bug the __new__()-double
tests below cannot see since they never run __init__ at all.

For the unit tests below, most of __init__ (declare_parameter/create_publisher/create_service
side effects) isn't what's under test - only the pure logic in _active_input_name/_set_active/
_handle/_on_timer is. Rather than pay a full real construction's parameter/QoS/service setup
for every test case, these call the real (unbound) methods against a lightweight double with
the same shape (_inputs, _pub, _active_pub, _timer, _max_velocity, _default_velocity,
get_logger()) - the actual production logic under test, not a reimplementation of it.
"""

import types

import pytest
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.joint_state_switch_node import JointStateSwitchNode


class TestRealConstruction:

    def test_constructs_without_error(self):
        """
        Regression test for _own_switch_cb/_on_status_topic once being undefined.

        'ik' has neither own_service nor status_topic, so this alone wouldn't have caught it -
        'gui' (own_service) and 'replay' (status_topic) exercise both missing-method code paths
        that only broke at real construction time, not in the doubles above.
        """
        node = JointStateSwitchNode(
            parameter_overrides=[
                Parameter('output_topic', Parameter.Type.STRING, '/joint_commands'),
                Parameter('inputs', Parameter.Type.STRING_ARRAY, ['replay', 'gui', 'ik']),
                Parameter('replay.topic', Parameter.Type.STRING, '/joint_commands_replay'),
                Parameter('replay.status_topic', Parameter.Type.STRING, '/replay_active'),
                Parameter('gui.topic', Parameter.Type.STRING, '/joint_commands_gui'),
                Parameter('gui.own_service', Parameter.Type.STRING, '/joint_state_switch'),
                Parameter('ik.topic', Parameter.Type.STRING, '/joint_commands_ik'),
            ]
        )
        node.destroy_node()


def _make_double(node, inputs, *, max_velocity=None, default_velocity=2.0, period_s=0.02):
    published = []
    active_published = []
    own_service_published = {}
    double = types.SimpleNamespace(
        _inputs=inputs,
        _pub=types.SimpleNamespace(publish=lambda msg: published.append(msg)),
        _active_pub=types.SimpleNamespace(publish=lambda msg: active_published.append(msg)),
        _own_service_pubs={
            inp['name']: types.SimpleNamespace(
                publish=lambda msg, name=inp['name']: own_service_published.setdefault(
                    name,
                    [],
                ).append(msg.data),
            )
            for inp in inputs
            if inp['own_service']
        },
        _timer=types.SimpleNamespace(timer_period_ns=period_s * 1e9),
        _max_velocity=max_velocity or {},
        _default_velocity=default_velocity,
        _last_output=None,
        _estop_active=False,
        _measured={},
        _enabled=True,
        get_logger=node.get_logger,
        get_clock=node.get_clock,
    )
    double.published = published
    double.active_published = active_published
    double.own_service_published = own_service_published
    double._active_input_name = types.MethodType(JointStateSwitchNode._active_input_name, double)
    double._set_active = types.MethodType(JointStateSwitchNode._set_active, double)
    double._on_enabled = types.MethodType(JointStateSwitchNode._on_enabled, double)
    double._handle = types.MethodType(JointStateSwitchNode._handle, double)
    double._on_timer = types.MethodType(JointStateSwitchNode._on_timer, double)
    double._on_estop_change = types.MethodType(JointStateSwitchNode._on_estop_change, double)
    double._on_status_topic = types.MethodType(JointStateSwitchNode._on_status_topic, double)
    double._own_switch_cb = types.MethodType(JointStateSwitchNode._own_switch_cb, double)
    return double


def _inputs():
    """Priority order: replay (highest) > gui > ik (no-service fallback, must be last)."""
    return [
        {
            'name': 'replay',
            'active': False,
            'latest': None,
            'own_service': '',
            'status_topic': '/replay_active',
        },
        {
            'name': 'gui',
            'active': False,
            'latest': None,
            'own_service': '/joint_state_switch',
            'status_topic': '',
        },
        {'name': 'ik', 'active': False, 'latest': None, 'own_service': '', 'status_topic': ''},
    ]


def _activate(inputs, *names):
    for inp in inputs:
        if inp['name'] in names:
            inp['active'] = True
    return inputs


class TestActiveInputName:

    def test_fallback_wins_when_nothing_active(self, ros_node):
        double = _make_double(ros_node, _inputs())
        assert double._active_input_name() == 'ik'

    def test_highest_priority_active_input_wins(self, ros_node):
        double = _make_double(ros_node, _activate(_inputs(), 'replay'))
        assert double._active_input_name() == 'replay'

    def test_lower_priority_active_input_used_when_higher_inactive(self, ros_node):
        double = _make_double(ros_node, _activate(_inputs(), 'gui'))  # replay inactive
        assert double._active_input_name() == 'gui'

    def test_higher_priority_wins_even_if_both_active(self, ros_node):
        double = _make_double(ros_node, _activate(_inputs(), 'replay', 'gui'))
        assert double._active_input_name() == 'replay'


class TestSetActive:

    def test_marks_named_input_active(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._set_active('gui', True)
        assert next(i for i in double._inputs if i['name'] == 'gui')['active'] is True

    def test_does_not_affect_other_inputs(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._set_active('gui', True)
        assert next(i for i in double._inputs if i['name'] == 'replay')['active'] is False

    def test_publishes_new_active_input_name(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._set_active('gui', True)
        assert len(double.active_published) == 1
        assert double.active_published[0].data == 'gui'


class TestStatusPropagation:

    def test_status_topic_updates_active(self, ros_node):
        double = _make_double(ros_node, _inputs())
        from std_msgs.msg import Bool

        double._on_status_topic('replay', Bool(data=True))
        assert double._active_input_name() == 'replay'

    def test_own_switch_cb_publishes_and_activates(self, ros_node):
        from std_srvs.srv import SetBool

        double = _make_double(ros_node, _inputs())
        double._own_switch_cb(SetBool.Request(data=True), SetBool.Response(), name='gui')
        assert double._active_input_name() == 'gui'
        assert double.own_service_published['gui'] == [True]


class TestHandle:

    @pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
    def test_bad_input_retains_last_valid_target(self, ros_node, bad):
        double = _make_double(ros_node, _activate(_inputs(), 'gui'))
        double._handle(JointState(name=['j1'], position=[0.1]), name='gui')
        double._handle(JointState(name=['j1'], position=[bad]), name='gui')
        assert next(i for i in double._inputs if i['name'] == 'gui')['latest'] == {'j1': 0.1}

    def test_records_latest_for_active_input(self, ros_node):
        double = _make_double(ros_node, _activate(_inputs(), 'replay'))
        double._handle(JointState(name=['j1'], position=[0.5]), name='replay')
        assert next(i for i in double._inputs if i['name'] == 'replay')['latest'] == {'j1': 0.5}

    def test_records_latest_for_inactive_input_too(self, ros_node):
        """Retain inactive inputs so their latest target is ready when selected."""
        double = _make_double(ros_node, _activate(_inputs(), 'replay'))
        double._handle(JointState(name=['j1'], position=[0.1]), name='gui')
        assert next(i for i in double._inputs if i['name'] == 'gui')['latest'] == {'j1': 0.1}

    def test_does_not_publish(self, ros_node):
        """Publishing now happens only from the timer, not reactively on message receipt."""
        double = _make_double(ros_node, _activate(_inputs(), 'ik'))
        double._handle(JointState(name=['j1'], position=[0.1]), name='ik')
        assert double.published == []


class TestOnTimer:

    def test_no_publish_when_active_input_has_no_data_yet(self, ros_node):
        double = _make_double(ros_node, _inputs())  # ik active (fallback), nothing published to it
        double._on_timer()
        assert double.published == []

    def test_bootstraps_to_first_sample_without_ramping(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._inputs[-1]['latest'] = {'j1': 1.0}  # ik, the fallback
        double._on_timer()
        assert list(double.published[0].position) == [1.0]

    def test_ramps_toward_new_active_input_after_switch(self, ros_node):
        """The generic handover-smoothing case: switching active input doesn't jump the output."""
        double = _make_double(ros_node, _inputs(), max_velocity={'j1': 1.0}, period_s=0.1)
        double._inputs[-1]['latest'] = {'j1': 0.0}  # ik, previously active
        double._on_timer()  # bootstrap
        assert double.published[-1].position[0] == 0.0

        _activate(double._inputs, 'replay')
        double._inputs[0]['latest'] = {'j1': 5.0}  # replay jumps straight to a far target
        double._on_timer()
        assert double.published[-1].position[0] == 0.1  # stepped, not jumped to 5.0


class TestSeedingAndSpeedCap:

    def _two_services(self):
        return [
            {'name': 'leader', 'active': False, 'latest': None, 'own_service': '/l',
             'status_topic': '', 'max_velocity': 0.0},
            {'name': 'external', 'active': False, 'latest': None, 'own_service': '/e',
             'status_topic': '', 'max_velocity': 1.0},
            {'name': 'idle', 'active': False, 'latest': None, 'own_service': '',
             'status_topic': ''},
        ]

    def test_takeover_ramps_from_the_measured_pose(self, ros_node):
        double = _make_double(ros_node, self._two_services())
        double._measured = {'j1': 0.1}
        double._last_output = {'j1': 3.0}  # stale value from before
        double._set_active('leader', True)
        assert double._last_output == {'j1': 0.1}

    @pytest.mark.parametrize('select_leader', [True, False])
    def test_source_change_ramps_from_feedback_at_the_same_speed(self, ros_node, select_leader):
        inputs = self._two_services()
        inputs[0]['active'] = not select_leader
        inputs[0]['latest'] = {'j1': 2.0}
        inputs[1]['active'] = True
        inputs[1]['latest'] = {'j1': -2.0}
        inputs[0]['max_velocity'] = inputs[1]['max_velocity']
        double = _make_double(ros_node, inputs, max_velocity={'j1': 5.0}, period_s=0.1)
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 0.75}

        double._set_active('leader', select_leader)
        double._on_timer()

        direction = 1 if select_leader else -1
        assert double.published[-1].position[0] == pytest.approx(
            0.25 + direction * inputs[1]['max_velocity'] * 0.1
        )

    def test_lower_priority_change_does_not_restart_the_active_ramp(self, ros_node):
        inputs = _activate(self._two_services(), 'leader', 'external')
        double = _make_double(ros_node, inputs)
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 0.75}
        double._set_active('external', False)
        assert double._last_output == {'j1': 0.75}

    def test_per_input_speed_cap_limits_the_step(self, ros_node):
        inputs = _activate(self._two_services(), 'external')
        inputs[1]['latest'] = {'j1': 10.0}
        double = _make_double(ros_node, inputs, default_velocity=50.0)
        double._last_output = {'j1': 0.0}
        double._on_timer()
        assert double.published[-1].position[0] == pytest.approx(1.0 * 0.02)

    def test_nothing_is_published_while_disabled(self, ros_node):
        inputs = self._two_services()
        inputs[2]['latest'] = {'j1': 1.0}
        double = _make_double(ros_node, inputs)
        double._enabled = False
        double._on_timer()
        assert double.published == []

    def test_enabling_starts_the_ramp_from_the_measured_pose(self, ros_node):
        inputs = self._two_services()
        inputs[2]['latest'] = {'j1': 1.0}
        double = _make_double(ros_node, inputs)
        double._enabled = False
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 3.0}
        double._on_enabled(types.SimpleNamespace(data=True))
        assert double._enabled and double._last_output == {'j1': 0.25}

    def test_source_switch_is_refused_while_disabled(self, ros_node):
        double = _make_double(ros_node, self._two_services())
        double._enabled = False
        response = double._own_switch_cb(
            types.SimpleNamespace(data=True), types.SimpleNamespace(success=None, message=''),
            name='leader',
        )
        assert response.success is False
        assert not next(i for i in double._inputs if i['name'] == 'leader')['active']

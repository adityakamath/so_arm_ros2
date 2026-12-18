#!/usr/bin/env python3
"""
Node-level unit tests for JointStateSwitchNode's source tree and velocity-limited ramp.

`resolve_source` is the tree itself: autonomous > debug > leader > joystick. The node tests cover
the real construction (TestRealConstruction runs the actual __init__ through its
parameter_overrides passthrough, which the doubles below never do) and the logic of
_active_input_name, _on_switch, _set_active, _handle and the timer-driven ramp in _on_timer.

Most of __init__ (declare_parameter/create_publisher/create_service side effects) isn't what is
under test there. These tests call the real (unbound) methods against a lightweight double with
the same shape (_inputs, _switches, _pub, _active_pub, _source_pub, _timer, _max_velocity,
_default_velocity, get_logger()) - the actual production logic under test, not a reimplementation.
"""

import itertools
import types

import pytest
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from so_arm_control.joint_state_switch_node import JointStateSwitchNode, resolve_source
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

EXPECTED = {
    # (autonomous, use_leader, debug): the input that writes to the arm
    (True, True, True): 'ext',
    (True, True, False): 'ext',
    (True, False, True): 'ext',
    (True, False, False): 'ext',
    (False, True, True): 'debug',
    (False, False, True): 'debug',
    (False, True, False): 'leader',
    (False, False, False): 'joystick',
}


@pytest.mark.parametrize('switches, expected', list(EXPECTED.items()))
def test_tree_resolves_every_combination(switches, expected):
    assert resolve_source(*switches) == expected


def test_every_combination_is_covered():
    assert set(EXPECTED) == set(itertools.product([True, False], repeat=3))


class TestRealConstruction:

    def test_constructs_without_error(self):
        """Run the real __init__ with the follower's inputs, so a missing method fails here."""
        node = JointStateSwitchNode(
            parameter_overrides=[
                Parameter('output_topic', Parameter.Type.STRING, '/joint_commands'),
                Parameter(
                    'inputs',
                    Parameter.Type.STRING_ARRAY,
                    ['rest', 'leader', 'joystick', 'ext', 'debug'],
                ),
                Parameter('rest.topic', Parameter.Type.STRING, '/leader_rest_pose'),
                Parameter('rest.status_topic', Parameter.Type.STRING, '/fallback_active'),
                Parameter('leader.topic', Parameter.Type.STRING, '/leader/joint_states'),
                Parameter('joystick.topic', Parameter.Type.STRING, '/joint_commands_joystick'),
                Parameter('ext.topic', Parameter.Type.STRING, '/joint_commands_ext'),
                Parameter('debug.topic', Parameter.Type.STRING, '/joint_commands_debug'),
            ]
        )
        try:
            # Start values: a person drives (autonomous false), with the leader (use_leader true).
            assert node._chosen_name() == 'leader'
            assert node._switches == {'autonomous': False, 'use_leader': True, 'debug': False}
        finally:
            node.destroy_node()

    def test_start_values_come_from_parameters(self):
        node = JointStateSwitchNode(
            parameter_overrides=[
                Parameter('output_topic', Parameter.Type.STRING, '/joint_commands'),
                Parameter('inputs', Parameter.Type.STRING_ARRAY, ['ext']),
                Parameter('ext.topic', Parameter.Type.STRING, '/joint_commands_ext'),
                Parameter('initial_autonomous', Parameter.Type.BOOL, True),
            ]
        )
        try:
            assert node._chosen_name() == 'ext'
        finally:
            node.destroy_node()


def _make_double(node, inputs, *, max_velocity=None, default_velocity=2.0, period_s=0.02):
    published = []
    active_published = []
    source_published = []
    switch_published = {}
    double = types.SimpleNamespace(
        _inputs=inputs,
        _switches={'autonomous': False, 'use_leader': True, 'debug': False},
        _switch_pubs={
            name: types.SimpleNamespace(
                publish=lambda msg, name=name: switch_published.setdefault(name, []).append(
                    msg.data
                )
            )
            for name in ('autonomous', 'use_leader', 'debug')
        },
        _pub=types.SimpleNamespace(publish=lambda msg: published.append(msg)),
        _active_pub=types.SimpleNamespace(publish=lambda msg: active_published.append(msg)),
        _source_pub=types.SimpleNamespace(publish=lambda msg: source_published.append(msg)),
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
    double.source_published = source_published
    double.switch_published = switch_published
    for method in (
        '_chosen_name',
        '_active_input_name',
        '_publish_selection',
        '_set_active',
        '_on_enabled',
        '_handle',
        '_on_timer',
        '_on_estop_change',
        '_on_status_topic',
        '_on_switch',
    ):
        setattr(double, method, types.MethodType(getattr(JointStateSwitchNode, method), double))
    return double


def _inputs():
    """Return the follower's inputs: `rest` (outranks the tree) and the four sources."""
    return [
        {
            'name': name,
            'active': False,
            'latest': None,
            'status_topic': '/fallback_active' if name == 'rest' else '',
            'max_velocity': 0.0,
        }
        for name in ('rest', 'leader', 'joystick', 'ext', 'debug')
    ]


def _input(double, name):
    return next(i for i in double._inputs if i['name'] == name)


class TestActiveInputName:

    def test_the_tree_chooses_the_start_input(self, ros_node):
        assert _make_double(ros_node, _inputs())._active_input_name() == 'leader'

    @pytest.mark.parametrize('switches, expected', list(EXPECTED.items()))
    def test_the_chosen_input_is_forwarded(self, ros_node, switches, expected):
        double = _make_double(ros_node, _inputs())
        double._switches = dict(zip(('autonomous', 'use_leader', 'debug'), switches))
        assert double._active_input_name() == expected

    def test_an_active_rest_input_outranks_the_tree(self, ros_node):
        double = _make_double(ros_node, _inputs())
        _input(double, 'rest')['active'] = True
        assert double._active_input_name() == 'rest'
        assert double._chosen_name() == 'leader'  # the chosen source is not hidden


class TestSwitchServices:

    def _call(self, double, name, value):
        return double._on_switch(SetBool.Request(data=value), SetBool.Response(), name=name)

    def test_a_switch_changes_the_chosen_input_and_reports_it(self, ros_node):
        double = _make_double(ros_node, _inputs())
        response = self._call(double, 'autonomous', True)
        assert response.success and double._active_input_name() == 'ext'
        assert double.switch_published['autonomous'] == [True]
        assert double.source_published[-1].data == 'ext'
        assert double.active_published[-1].data == 'ext'

    def test_use_leader_false_chooses_the_joystick(self, ros_node):
        double = _make_double(ros_node, _inputs())
        self._call(double, 'use_leader', False)
        assert double._active_input_name() == 'joystick'

    def test_debug_outranks_leader_and_joystick_but_not_autonomous(self, ros_node):
        double = _make_double(ros_node, _inputs())
        self._call(double, 'debug', True)
        assert double._active_input_name() == 'debug'
        self._call(double, 'autonomous', True)
        assert double._active_input_name() == 'ext'

    def test_a_switch_set_while_autonomous_is_remembered(self, ros_node):
        double = _make_double(ros_node, _inputs())
        self._call(double, 'autonomous', True)
        response = self._call(double, 'use_leader', False)  # no effect yet, but accepted
        assert response.success
        assert double._active_input_name() == 'ext'
        self._call(double, 'autonomous', False)
        assert double._active_input_name() == 'joystick'

    def test_a_switch_is_accepted_while_teleop_is_off(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._enabled = False  # MoveIt is in control
        response = self._call(double, 'debug', True)
        assert response.success and 'teleop is off' in response.message
        assert double._active_input_name() == 'debug'


class TestSetActive:

    def test_marks_named_input_active(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._set_active('rest', True)
        assert _input(double, 'rest')['active'] is True

    def test_publishes_new_active_input_name(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._set_active('rest', True)
        assert double.active_published[-1].data == 'rest'

    def test_status_topic_updates_active(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._on_status_topic('rest', Bool(data=True))
        assert double._active_input_name() == 'rest'


class TestHandle:

    @pytest.mark.parametrize('bad', [float('nan'), float('inf'), -float('inf')])
    def test_bad_input_retains_last_valid_target(self, ros_node, bad):
        double = _make_double(ros_node, _inputs())
        double._handle(JointState(name=['j1'], position=[0.1]), name='ext')
        double._handle(JointState(name=['j1'], position=[bad]), name='ext')
        assert _input(double, 'ext')['latest'] == {'j1': 0.1}

    def test_records_latest_for_inputs_that_are_not_chosen_too(self, ros_node):
        """Retain every input so its latest target is ready when it is chosen."""
        double = _make_double(ros_node, _inputs())
        double._handle(JointState(name=['j1'], position=[0.1]), name='debug')
        assert _input(double, 'debug')['latest'] == {'j1': 0.1}

    def test_does_not_publish(self, ros_node):
        """Publishing happens only from the timer, not reactively on message receipt."""
        double = _make_double(ros_node, _inputs())
        double._handle(JointState(name=['j1'], position=[0.1]), name='leader')
        assert double.published == []


class TestOnTimer:

    def test_no_publish_when_the_chosen_input_has_no_data_yet(self, ros_node):
        double = _make_double(ros_node, _inputs())
        _input(double, 'ext')['latest'] = {'j1': 1.0}  # another input has data
        double._on_timer()  # the leader is chosen and silent: the arm holds
        assert double.published == []

    def test_no_publish_when_the_chosen_input_is_not_configured(self, ros_node):
        double = _make_double(ros_node, _inputs()[:2])  # rest, leader only
        double._switches['autonomous'] = True  # ext is chosen but missing
        double._on_timer()
        assert double.published == []

    def test_bootstraps_to_first_sample_without_ramping(self, ros_node):
        double = _make_double(ros_node, _inputs())
        _input(double, 'leader')['latest'] = {'j1': 1.0}
        double._on_timer()
        assert list(double.published[0].position) == [1.0]

    def test_only_the_chosen_input_writes(self, ros_node):
        double = _make_double(ros_node, _inputs())
        for name, value in (('leader', 1.0), ('joystick', 2.0), ('ext', 3.0), ('debug', 4.0)):
            _input(double, name)['latest'] = {'j1': value}
        for switches, expected in EXPECTED.items():
            double._switches = dict(zip(('autonomous', 'use_leader', 'debug'), switches))
            double._last_output = None
            double.published.clear()
            double._on_timer()
            want = {'leader': 1.0, 'joystick': 2.0, 'ext': 3.0, 'debug': 4.0}[expected]
            assert double.published[-1].position[0] == want, switches

    def test_ramps_toward_the_new_source_after_a_switch(self, ros_node):
        """The generic handover-smoothing case: switching source doesn't jump the output."""
        double = _make_double(ros_node, _inputs(), max_velocity={'j1': 1.0}, period_s=0.1)
        _input(double, 'leader')['latest'] = {'j1': 0.0}
        double._on_timer()  # bootstrap
        assert double.published[-1].position[0] == 0.0

        double._switches['autonomous'] = True
        _input(double, 'ext')['latest'] = {'j1': 5.0}  # the new source is far away
        double._on_timer()
        assert double.published[-1].position[0] == 0.1  # stepped, not jumped to 5.0


class TestSeedingAndSpeedCap:

    def test_a_source_change_ramps_from_the_measured_pose(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._measured = {'j1': 0.1}
        double._last_output = {'j1': 3.0}  # stale value from before
        double._on_switch(SetBool.Request(data=True), SetBool.Response(), name='debug')
        assert double._last_output == {'j1': 0.1}

    def test_a_switch_that_keeps_the_chosen_input_does_not_restart_the_ramp(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._measured = {'j1': 0.25}
        double._on_switch(SetBool.Request(data=True), SetBool.Response(), name='autonomous')
        double._last_output = {'j1': 0.75}
        # autonomous is on, so a debug change leaves `ext` chosen
        double._on_switch(SetBool.Request(data=True), SetBool.Response(), name='debug')
        assert double._last_output == {'j1': 0.75}

    def test_per_input_speed_cap_limits_the_step(self, ros_node):
        double = _make_double(ros_node, _inputs(), default_velocity=50.0)
        double._switches['autonomous'] = True
        _input(double, 'ext')['max_velocity'] = 1.0
        _input(double, 'ext')['latest'] = {'j1': 10.0}
        double._last_output = {'j1': 0.0}
        double._on_timer()
        assert double.published[-1].position[0] == pytest.approx(1.0 * 0.02)

    def test_nothing_is_published_while_disabled(self, ros_node):
        double = _make_double(ros_node, _inputs())
        _input(double, 'leader')['latest'] = {'j1': 1.0}
        double._enabled = False
        double._on_timer()
        assert double.published == []

    def test_nothing_is_published_during_estop(self, ros_node):
        double = _make_double(ros_node, _inputs())
        _input(double, 'leader')['latest'] = {'j1': 1.0}
        double._on_estop_change(True)
        double._on_timer()
        assert double.published == []

    def test_enabling_starts_the_ramp_from_the_measured_pose(self, ros_node):
        double = _make_double(ros_node, _inputs())
        double._enabled = False
        double._measured = {'j1': 0.25}
        double._last_output = {'j1': 3.0}
        double._on_enabled(types.SimpleNamespace(data=True))
        assert double._enabled and double._last_output == {'j1': 0.25}

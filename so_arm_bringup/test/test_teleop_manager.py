"""When the follower may switch between MoveIt and teleop: the teleop manager's rules."""

import types

import pytest
from so_arm_bringup.teleop_manager_node import TeleopManagerNode, TeleopState


def test_starting_with_moveit_idle_is_allowed():
    allowed, _, nothing = TeleopState().check(True)
    assert allowed and not nothing


def test_starting_twice_is_a_no_op():
    allowed, _, nothing = TeleopState(teleop=True).check(True)
    assert allowed and nothing


def test_estop_blocks_teleop():
    allowed, message, _ = TeleopState(estop=True).check(True)
    assert not allowed and 'e-stop' in message


def test_moveit_execution_blocks_teleop():
    allowed, message, _ = TeleopState(moveit_busy=True).check(True)
    assert not allowed and 'MoveIt' in message


def test_stopping_is_always_allowed_even_during_estop():
    allowed, _, nothing = TeleopState(teleop=True, estop=True).check(False)
    assert allowed and not nothing


def test_stopping_when_not_in_teleop_is_a_no_op():
    allowed, _, nothing = TeleopState().check(False)
    assert allowed and nothing


class _Client:
    """A controller manager client that answers, times out, or both."""

    def __init__(self, answers):
        self._answers = list(answers)

    def wait_for_service(self, timeout_sec):
        return True

    def call(self, request, timeout_sec):
        answer = self._answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer


def _manager(switch_answers, list_answers):
    manager = types.SimpleNamespace(
        _switch_controller=_Client(switch_answers),
        _list_controllers=_Client(list_answers),
        _timeout=0.1,
        _moveit=['arm_trajectory_controller'],
        _teleop=['so_arm_controller'],
        _state=TeleopState(teleop=True),
    )
    for name in ('_set_controllers', '_controllers_ready'):
        setattr(manager, name, types.MethodType(getattr(TeleopManagerNode, name), manager))
    return manager


def test_a_switch_that_times_out_is_refused_not_a_crash():
    """A TimeoutError once crashed the node on the real arm and removed the service."""
    manager = _manager([TimeoutError()], [TimeoutError()])
    with pytest.raises(RuntimeError, match='refused'):
        manager._set_controllers(False)


def test_a_slow_switch_that_still_happened_is_accepted():
    done = types.SimpleNamespace(
        controller=[
            types.SimpleNamespace(name='arm_trajectory_controller', state='active'),
            types.SimpleNamespace(name='so_arm_controller', state='inactive'),
        ]
    )
    manager = _manager([TimeoutError()], [done])
    manager._set_controllers(False)  # no exception: the controllers are as asked

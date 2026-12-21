"""When the follower may switch between MoveIt and teleop: the teleop manager's rules."""

import threading
import types

from controller_manager_msgs.srv import SwitchController
import pytest
from so_arm_bringup.teleop_manager_node import EstopGuard, TeleopManagerNode, TeleopState
from std_msgs.msg import Bool


def _check_starting_with_moveit_idle_is_allowed():
    allowed, _, nothing = TeleopState().check(True)
    assert allowed and not nothing


def _check_starting_twice_is_a_no_op():
    allowed, _, nothing = TeleopState(teleop=True).check(True)
    assert allowed and nothing


def _check_estop_blocks_teleop():
    allowed, message, _ = TeleopState(estop=True).check(True)
    assert not allowed and 'e-stop' in message


def _check_moveit_execution_blocks_teleop():
    allowed, message, _ = TeleopState(moveit_busy=True).check(True)
    assert not allowed and 'MoveIt' in message


def _check_stopping_is_always_allowed_even_during_estop():
    allowed, _, nothing = TeleopState(teleop=True, estop=True).check(False)
    assert allowed and not nothing


def _check_stopping_when_not_in_teleop_is_a_no_op():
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


def _check_a_switch_that_times_out_is_refused_not_a_crash():
    # A TimeoutError once crashed the node on the real arm and removed the service.
    manager = _manager([TimeoutError()], [TimeoutError()])
    with pytest.raises(RuntimeError, match='refused'):
        manager._set_controllers(False)


def _check_a_slow_switch_that_still_happened_is_accepted():
    done = types.SimpleNamespace(
        controller=[
            types.SimpleNamespace(name='arm_trajectory_controller', state='active'),
            types.SimpleNamespace(name='so_arm_controller', state='inactive'),
        ]
    )
    manager = _manager([TimeoutError()], [done])
    manager._set_controllers(False)  # no exception: the controllers are as asked


# ----- The e-stop switches the command controllers off and, after the release, on again -----


class _Publisher:

    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)


class _CancelClient:

    def __init__(self):
        self.requests = []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)


class _SwitchClient:
    """Records each switch request; answers `ok` per call (an Exception is raised)."""

    def __init__(self, answers):
        self._answers = list(answers)
        self.requests = []

    def wait_for_service(self, timeout_sec):
        return True

    def call(self, request, timeout_sec):
        self.requests.append(request)
        answer = self._answers.pop(0) if self._answers else True
        if isinstance(answer, Exception):
            raise answer
        return types.SimpleNamespace(ok=answer)


class _Logger:

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


def _estop_manager(teleop=False, switch_answers=()):
    manager = types.SimpleNamespace(
        _switch_controller=_SwitchClient(switch_answers),
        _cancel_clients=[_CancelClient()],
        _moveit_stop_pub=_Publisher(),
        _timeout=0.1,
        _moveit=['arm_trajectory_controller', 'gripper_controller'],
        _teleop=['so_arm_controller'],
        _state=TeleopState(teleop=teleop),
        _guard=EstopGuard(),
        _lock=threading.Lock(),
        get_logger=lambda: _Logger(),
    )
    for name in ('_on_estop', '_switch_best_effort', '_stop_for_estop', '_resume_after_estop'):
        setattr(manager, name, types.MethodType(getattr(TeleopManagerNode, name), manager))
    return manager


def _check_the_guard_acts_only_on_the_edges():
    guard = EstopGuard()
    assert guard.on_status(False) == 'none'
    assert guard.on_status(True) == 'stop'
    assert guard.on_status(True) == 'none'
    guard.stopped = ['arm_trajectory_controller']
    assert guard.on_status(False) == 'resume'
    assert guard.on_status(False) == 'none'


def _check_a_release_with_nothing_switched_off_does_nothing():
    guard = EstopGuard(estopped=True)
    assert guard.on_status(False) == 'none'


def _check_the_estop_stops_moveit_and_switches_its_controllers_off():
    manager = _estop_manager(teleop=False)
    manager._on_estop(Bool(data=True))
    assert [m.data for m in manager._moveit_stop_pub.sent] == ['stop']
    assert len(manager._cancel_clients[0].requests) == 1  # cancel every goal
    (request,) = manager._switch_controller.requests
    assert list(request.deactivate_controllers) == manager._moveit
    assert list(request.activate_controllers) == []
    assert request.strictness == SwitchController.Request.BEST_EFFORT
    assert manager._state.stopped and manager._state.estop
    assert manager._guard.stopped == manager._moveit


def _check_in_teleop_mode_the_estop_switches_the_teleop_controller_off():
    manager = _estop_manager(teleop=True)
    manager._on_estop(Bool(data=True))
    request = manager._switch_controller.requests[0]
    assert list(request.deactivate_controllers) == ['so_arm_controller']


def _check_the_release_switches_the_same_controllers_on_again():
    manager = _estop_manager(teleop=False)
    manager._on_estop(Bool(data=True))
    manager._on_estop(Bool(data=False))
    request = manager._switch_controller.requests[-1]
    assert list(request.activate_controllers) == manager._moveit
    assert list(request.deactivate_controllers) == []
    assert not manager._state.stopped and not manager._state.estop
    assert manager._guard.stopped is None


def _check_a_second_estop_message_does_not_switch_again():
    manager = _estop_manager()
    manager._on_estop(Bool(data=True))
    manager._on_estop(Bool(data=True))
    assert len(manager._switch_controller.requests) == 1


def test_a_switch_off_that_times_out_is_still_undone_at_the_release():
    manager = _estop_manager(switch_answers=[TimeoutError(), True])
    manager._on_estop(Bool(data=True))
    assert manager._guard.stopped == manager._moveit  # it may have happened
    manager._on_estop(Bool(data=False))
    assert list(manager._switch_controller.requests[-1].activate_controllers) == manager._moveit
    assert not manager._state.stopped


def test_controllers_that_will_not_switch_on_stay_stopped_until_the_next_release(monkeypatch):
    monkeypatch.setattr('so_arm_bringup.teleop_manager_node.time.sleep', lambda s: None)
    manager = _estop_manager(switch_answers=[True, False, False, False, True])
    manager._on_estop(Bool(data=True))
    manager._on_estop(Bool(data=False))  # three attempts, all refused
    assert manager._state.stopped and manager._guard.stopped == manager._moveit
    manager._on_estop(Bool(data=True))  # nothing new to switch off
    manager._on_estop(Bool(data=False))  # try again
    assert not manager._state.stopped and manager._guard.stopped is None


def _check_a_mode_switch_is_refused_while_the_controllers_are_stopped():
    allowed, message, _ = TeleopState(stopped=True).check(True)
    assert not allowed and 'e-stop' in message
    allowed, _, _ = TeleopState(teleop=True, stopped=True).check(False)
    assert not allowed
    _, _, nothing = TeleopState(stopped=True).check(False)
    assert nothing  # asking for the mode it is in changes nothing


def test_the_state_decides_when_the_follower_may_switch_between_moveit_and_teleop():
    _check_starting_with_moveit_idle_is_allowed()
    _check_starting_twice_is_a_no_op()
    _check_estop_blocks_teleop()
    _check_moveit_execution_blocks_teleop()
    _check_stopping_is_always_allowed_even_during_estop()
    _check_stopping_when_not_in_teleop_is_a_no_op()
    _check_a_mode_switch_is_refused_while_the_controllers_are_stopped()


def test_a_switch_that_times_out_is_refused_unless_it_still_happened():
    _check_a_switch_that_times_out_is_refused_not_a_crash()
    _check_a_slow_switch_that_still_happened_is_accepted()


def test_the_guard_acts_only_on_the_edges_and_not_without_a_switch_off():
    _check_the_guard_acts_only_on_the_edges()
    _check_a_release_with_nothing_switched_off_does_nothing()


def test_the_estop_switches_the_command_controllers_off_and_the_release_on_again():
    _check_the_estop_stops_moveit_and_switches_its_controllers_off()
    _check_in_teleop_mode_the_estop_switches_the_teleop_controller_off()
    _check_the_release_switches_the_same_controllers_on_again()
    _check_a_second_estop_message_does_not_switch_again()

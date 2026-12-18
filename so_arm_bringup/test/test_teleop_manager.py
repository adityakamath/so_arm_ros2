"""When the follower may switch between MoveIt and teleop: the teleop manager's rules."""

from so_arm_bringup.teleop_manager_node import TeleopState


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

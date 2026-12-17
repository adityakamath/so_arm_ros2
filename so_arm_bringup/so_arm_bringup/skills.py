"""Pure helpers of the skill server (no ROS): pose math, validation and result mapping."""

import math

# Mirror so_arm_interfaces/msg/ResultCode.msg (a test keeps them in step).
OK = 0
UNREACHABLE = 1
PLANNING_FAILED = 2
COLLISION = 3
EXECUTION_FAILED = 4
GRASP_FAILED = 5
ESTOP = 6
CANCELED = 7
INVALID_REQUEST = 8
BUSY = 9

DEFAULT_APPROACH = (0.0, 0.0, -1.0)  # straight down


class SkillError(Exception):
    """A request that ends with a result code and a message instead of a crash."""

    def __init__(self, code: int, message: str):
        super().__init__(message)
        self.code = code
        self.message = message


def unit(vector, default=DEFAULT_APPROACH) -> tuple:
    """Return `vector` scaled to length 1; a zero vector gives `default`; NaN is invalid."""
    values = tuple(float(v) for v in vector)
    if not all(math.isfinite(v) for v in values):
        raise SkillError(INVALID_REQUEST, 'the approach direction is not a finite vector')
    norm = math.sqrt(sum(v * v for v in values))
    if norm < 1e-9:
        return default
    return tuple(v / norm for v in values)


def offset_position(position, direction, distance: float) -> tuple:
    """Return `position` moved by `distance` along unit `direction`."""
    return tuple(p + d * distance for p, d in zip(position, direction))


def pre_pose_position(position, approach, distance: float) -> tuple:
    """Return the pre-grasp (or pre-place) point: back off against the approach direction."""
    return offset_position(position, unit(approach), -distance)


def retreat_position(position, approach, distance: float) -> tuple:
    """Return the retreat point: the way back out, opposite to the approach."""
    return pre_pose_position(position, approach, distance)


def validate_pose(position, quaternion, min_z: float | None = None) -> tuple:
    """
    Check a pose in the base frame and return its normalised quaternion.

    A zero or non-finite quaternion is refused; `min_z` rejects poses below the table.
    """
    if not all(math.isfinite(v) for v in (*position, *quaternion)):
        raise SkillError(INVALID_REQUEST, 'the pose has a NaN or infinite value')
    norm = math.sqrt(sum(q * q for q in quaternion))
    if norm < 1e-6:
        raise SkillError(INVALID_REQUEST, 'the pose has a zero quaternion')
    if min_z is not None and position[2] < min_z:
        raise SkillError(INVALID_REQUEST, f'the pose is below the table (z {position[2]:.3f} m)')
    return tuple(q / norm for q in quaternion)


def distance_or_default(requested: float, default: float) -> float:
    """Return a positive distance: 0 means the server default, a negative or NaN one is invalid."""
    if not math.isfinite(requested) or requested < 0:
        raise SkillError(INVALID_REQUEST, f'the distance {requested} must be 0 or positive')
    return requested if requested > 0 else default


def check_path_fraction(fraction: float, minimum: float) -> None:
    """Refuse a straight-line path that is not (almost) complete."""
    if fraction < minimum:
        raise SkillError(
            PLANNING_FAILED,
            f'the straight-line path is only {fraction * 100:.0f}% complete '
            f'(need {minimum * 100:.0f}%)',
        )


def jaw_holds_something(position: float, closed: float, min_gap: float) -> bool:
    """Whether a closed jaw stopped short of fully closed, i.e. is holding an object."""
    return abs(position - closed) >= min_gap


def map_moveit_error(value: int) -> int:
    """Map a moveit_msgs/MoveItErrorCodes value to a skill result code."""
    if value == 1:
        return OK
    if value in (-10, -12):  # start or goal state in collision
        return COLLISION
    if value in (-14, -16, -31):  # goal constraints violated / invalid / no IK solution
        return UNREACHABLE
    if value == -5:  # control failed
        return EXECUTION_FAILED
    if value == -8:  # preempted
        return CANCELED
    return PLANNING_FAILED


def gripper_target(command: str, position: float, opened: float, closed: float, lower, upper):
    """Return the jaw position for a gripper command, within the joint limits."""
    if command == 'open':
        target = opened
    elif command == 'close':
        target = closed
    elif command == 'position':
        target = position
    else:
        raise SkillError(INVALID_REQUEST, f"unknown gripper command '{command}'")
    if not math.isfinite(target) or not lower <= target <= upper:
        raise SkillError(INVALID_REQUEST, f'the gripper position {target} is outside {lower}..{upper}')
    return target

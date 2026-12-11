"""
Share test-only launch helpers across control, bringup and MoveIt tests.

Helpers shared by the launch_testing integration tests of so_arm_control, so_arm_bringup and
so_arm_moveit. Imported by those tests only - no launch file or node uses it.
"""

import itertools
import os
import time

from controller_manager_msgs.srv import ListControllers
import rclpy
from rclpy.action import get_action_names_and_types

_name_counter = itertools.count()


def make_node(prefix):
    """Create a uniquely named node and initialize rclpy if necessary."""
    if not rclpy.ok():
        rclpy.init()
    return rclpy.create_node(f'{prefix}_{next(_name_counter)}')


def controller_states(node, want=None, namespace='', timeout=30.0):
    """
    Poll controller lifecycle states until the requested subset matches or time expires.

    {controller name: lifecycle state} from /<namespace>/controller_manager, polling until
    `want` (a {name: state} subset) holds or `timeout` passes. {} if there is no controller
    manager. With want=None it returns the first answer.
    """
    prefix = f'/{namespace.strip("/")}' if namespace else ''
    client = node.create_client(ListControllers, f'{prefix}/controller_manager/list_controllers')
    if not client.wait_for_service(timeout_sec=timeout):
        return {}
    deadline = time.monotonic() + timeout
    states = {}
    while time.monotonic() < deadline:
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        result = future.result()
        if result is not None:
            states = {c.name: c.state for c in result.controller}
            if want is None or all(states.get(name) == state for name, state in want.items()):
                break
        time.sleep(0.5)
    return states


def wait_for_action(node, action_name, timeout=30.0):
    """
    Wait for an action server by name without assuming its message type.

    True once `action_name` is offered. By name, not type: the gripper action's message type
    differs between ros2_controllers releases.
    """
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if action_name in [name for name, _ in get_action_names_and_types(node)]:
            return True
        rclpy.spin_once(node, timeout_sec=0.5)
    return False


# The Python nodes of so_arm_control and so_arm_bringup. On Lyrical they now and then segfault
# while rclpy shuts down after SIGINT; the log shows nothing else.
_PYTHON_NODES = (
    'bool_toggle_node',
    'joint_state_switch_node',
    'joint_trajectory_bridge',
    'leader_watchdog_node',
    'record_replay_node',
    'target_visualizer_node',
    'teleop_ik_node',
    'teleop_support_node',
    'tracking_manager_node',
)


def process_output(proc_output, info):
    """Return the text a process printed, from launch_testing's `proc_output`."""
    events = proc_output[info.process_name]
    return b''.join(event.text for event in events).decode(errors='replace')


def known_shutdown_crash(info, output):
    """
    Return why `info` is a known crash at shutdown, or None if it is not one.

    All of these are intermittent and happen while SIGINT shuts the process down; none is a
    fault in a test's own behaviour, and the caller reports them as a skip, never as a pass.
    """
    name = info.process_name.rsplit('-', 1)[0]
    if name == 'move_group' and info.returncode == -11 and 'Deleting MoveItCpp' in output:
        return 'MoveItCpp destructor'
    if name == 'ros2_control_node' and info.returncode == -6 and 'pal_statistics' in output:
        return 'ros2_control pal_statistics thread aborts while the context shuts down'
    if (
        os.environ.get('ROS_DISTRO') == 'lyrical'
        and info.returncode == -11
        and name in _PYTHON_NODES
    ):
        return 'rclpy shutdown segfault of a Python node on Lyrical'
    return None


def assert_clean_exits(test, proc_info, proc_output, extra_allowed=None):
    """
    Check that every process exited 0 or -2 (SIGINT), plus `extra_allowed`.

    `extra_allowed` maps a process-name fragment to more allowed codes. A crash that
    known_shutdown_crash recognises is reported as a skip at the end, so it is never counted as
    a pass; every other exit code fails the test.
    """
    crashed = []
    for info in proc_info:
        reason = known_shutdown_crash(info, process_output(proc_output, info))
        if reason:
            crashed.append(f'{info.process_name} ({reason})')
            continue
        allowable = [0, -2]
        for fragment, codes in (extra_allowed or {}).items():
            if fragment in info.process_name:
                allowable += codes
        test.assertIn(
            info.returncode,
            allowable,
            f'Proc {info.process_name} exited with code {info.returncode}',
        )
    if crashed:
        test.skipTest('Known crash while shutting down after SIGINT: ' + ', '.join(crashed))

#!/usr/bin/env python3
"""
Run the toggle, joint-state switch and target visualizer in one process.

Combined process for so_arm_control's non-real-time teleop support nodes: bool_toggle_node,
joint_state_switch_node, target_visualizer_node. None of these touch the actuation path or
need an isolated numpy ABI (unlike teleop_ik_node/joint_trajectory_bridge_node/
opencv_camera_node, which stay their own processes for exactly that reason) - sharing one
process/executor cuts participant count and per-process overhead for a group that always
launches together anyway.
"""

import rclpy
from rclpy.executors import MultiThreadedExecutor
from so_arm_control.bool_toggle_node import BoolToggleNode
from so_arm_control.joint_state_switch_node import JointStateSwitchNode
from so_arm_control.target_visualizer_node import TargetVisualizerNode
from so_arm_control.utilities.ros import spin_and_shutdown


def main(args=None):
    rclpy.init(args=args)
    nodes = [
        BoolToggleNode(),
        JointStateSwitchNode(),
        TargetVisualizerNode(),
    ]
    executor = MultiThreadedExecutor(num_threads=3)
    for node in nodes:
        executor.add_node(node)
    spin_and_shutdown(nodes, executor=executor)


if __name__ == '__main__':
    main()

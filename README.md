# SO-ARM ROS 2

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue?logo=ros)](https://docs.ros.org)
[![CI](https://github.com/adityakamath/so_arm_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/so_arm_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

ROS 2 software stack for the SO-ARM100 family of 5-DOF + gripper robot arms (SO100 and SO101). It provides Pinocchio-based Cartesian IK joystick/GUI teleoperation with self-collision checking, gripper control, MoveIt 2 motion planning, teach-and-repeat record/replay, an optional wrist camera (SO101), a dual-arm leader-follower mode, an interface for your own node (visual servoing, a learned policy) to command joint positions, and a MuJoCo simulation.

> [!NOTE]
> **The `main` branch supports ROS 2 Lyrical only.** For other distributions, use the [`kilted`](https://github.com/adityakamath/so_arm_ros2/tree/kilted) or [`jazzy`](https://github.com/adityakamath/so_arm_ros2/tree/jazzy) branch: `git clone -b kilted https://github.com/adityakamath/so_arm_ros2.git` (or `-b jazzy`), then follow that branch's README.

## ⚠️ Safety

**This arm has no hardwired emergency stop.** `/emergency_stop` is a software service and
cannot protect against a hung or crashed stack or a lost joystick connection. On real hardware
it releases torque, so the arm goes limp. Self-collision checking, when available, does not
replace supervision.

This repository is a work in progress and includes experimental and AI-generated content. Expect breaking changes and incomplete safety coverage. No warranty, express or implied — see [LICENSE](LICENSE).

## Contents

| Package | Purpose |
|---------|---------|
| [`so_arm_bringup`](so_arm_bringup/README.md) | Top-level launch files, teach-and-repeat record/replay, wrist camera driver |
| [`so_arm_control`](so_arm_control/README.md) | `ros2_control` setup, IK teleop, self-collision-checked trajectory bridge, control/teleop-only launch files |
| [`so_arm_description`](so_arm_description/README.md) | URDF models and meshes for SO100 and SO101 |
| [`so_arm_moveit`](so_arm_moveit/README.md) | MoveIt 2 motion planning for SO100 and SO101, executing through `so_arm_control`'s controller |
| [`so_arm_mujoco`](so_arm_mujoco/README.md) | MuJoCo models generated from the URDF, a standalone (no ROS) viewer, and Gymnasium environments |

This is built alongside, not vendored in this tree:

| Repository | Purpose |
|------------|---------|
| [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) | `ros2_control` hardware interface for the Feetech STS servos |

## Hardware

| Component | Details |
|-----------|---------|
| Joints | Six Feetech STS3215 servo motors (IDs 1–6) on one serial bus at 1 Mbaud |
| Controller | A Steam Deck used as a generic joystick (see [Joystick](so_arm_control/README.md#joystick)) |
| Wrist camera | Optional, SO101 only — an Innomaker U20CAM-1080P (or similar UVC webcam) on the Hex-Nut Recess mount |

Real hardware expects the servo bus at a fixed `/dev/ttySERVO`. See [Stable device names (udev)](so_arm_description/README.md#stable-device-names-udev) for the udev rule.

## Installation

Requires [ROS 2](https://docs.ros.org/en/lyrical/) (Lyrical) with:

- [`ros2_control`](https://control.ros.org/) and `ros2_controllers` (`joint_state_broadcaster`, `joint_trajectory_controller`)
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (`sudo apt install ros-lyrical-pinocchio`)
- [`joy`](https://github.com/ros-drivers/joystick_drivers) and [`joy_teleop`](https://index.ros.org/p/joy_teleop/)
- [rosbag2](https://github.com/ros2/rosbag2) with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`), for teach-and-repeat
- Optional, only for [`so_arm_moveit`](so_arm_moveit/README.md): [MoveIt 2](https://moveit.ai) (`ros-<distro>-moveit-ros-move-group`, `-moveit-kinematics`, `-moveit-planners-ompl`, `-moveit-simple-controller-manager`, plus `ros-<distro>-pick-ik` for the default IK solver) and `ros-<distro>-controller-manager-msgs`, which its launch file uses to switch controller modes through services

Clone and build:

```bash
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/so_arm_ros2.git
git clone --recursive https://github.com/adityakamath/sts_hardware_interface.git   # not vendored here
cd ~/ros2_ws
./src/so_arm_ros2/so_arm_control/scripts/bootstrap_external_deps.sh   # python-fcl, numpy-stl
colcon build --packages-up-to so_arm_bringup
source install/setup.bash
```

`sts_hardware_interface` is a plain package dependency, not a submodule — if you already have it built elsewhere in this workspace's `src/`, colcon will find that copy instead.

### Simulation (optional)

`ros2_control_hardware_type:=mujoco` needs the MuJoCo packages, plus [`mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins) for the simulated `/emergency_stop` (not vendored here — same "build alongside" pattern as `sts_hardware_interface` above):

```bash
sudo apt install ros-lyrical-mujoco-ros2-control ros-lyrical-mujoco-ros2-control-plugins
git clone https://github.com/adityakamath/mujoco_ros2_plugins.git src/mujoco_ros2_plugins
./src/so_arm_ros2/so_arm_mujoco/scripts/bootstrap_external_deps.sh
colcon build --packages-select mujoco_ros2_plugins
```

`mujoco_ros2_control_plugins` also drives the simulated wrist camera (SO101 only). See the [`so_arm_mujoco` README](so_arm_mujoco/README.md) for the full list, including the standalone (no ROS) viewer.

## Running

> **First run on a new SO101: calibrate the droop compensation.** The shipped
> [`droop_compensator.yaml`](so_arm_control/config/droop_compensator.yaml) values were fitted on one arm and fit yours only
> roughly. Set the arm up completely first (servo calibration and motor IDs, the serial port in
> [`urdf_config.yaml`](so_arm_description/config/urdf_config.yaml), the gripper, the optional 6-DoF wrist or
> parallel gripper, the wrist camera and any payload, all mounted as you will use them), then run, with the area around the arm clear:
>
> ```bash
> ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=<your serial port>
> ```
>
> It moves the arm between `rest` and `ready`, fits `k_eff`, `friction_offset` and `bias`, writes them into your `droop_compensator.yaml`
> and checks that the error fell. Run it again whenever the mechanics or the payload change. Details:
> [Droop compensator](so_arm_control/README.md#droop-compensator).

```bash
ros2 launch so_arm_bringup teleop.launch.py                                    # joystick/GUI IK teleop + record/replay, real hardware
ros2 launch so_arm_bringup teleop.launch.py model:=so100                       # so100 instead of so101
ros2 launch so_arm_bringup teleop.launch.py use_mock:=true                     # no hardware, simulated motors
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco # MuJoCo simulation
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true  # + graspable cubes/tray
ros2 launch so_arm_bringup teleop.launch.py namespace:=arm1                    # everything under /arm1, tf frames "arm1/..."
ros2 launch so_arm_bringup follower.launch.py                                  # MoveIt in control; tracking:=true = the arm tracks a leader or your own node
ros2 launch so_arm_bringup follower.launch.py leader:=local leader_serial_port:=COM5 tracking:=true  # a read-only leader arm drives this one
```

`so_arm_bringup`'s launch files compose the other packages' launch files for you. MoveIt and teleop can't command the arm at once, so pick one per launch: `teleop.launch.py` for joystick/GUI teleop with record/replay, `follower.launch.py` for MoveIt, a leader arm, or your own node commanding joint positions:

```mermaid
flowchart TB
    T["teleop.launch.py"]
    F["follower.launch.py"]
    V["viz.launch.py"]

    T --> T1["Control<br/>ros2_control, droop compensator"]
    T --> T2["Teleop IK<br/>joystick, GUI sliders"]
    T --> T3["Record / replay<br/>teach and repeat"]
    T -->|"wrist_camera:=true"| T4["Wrist camera<br/>SO101, real hardware"]

    F --> F1["Control<br/>ros2_control, droop compensator"]
    F -->|"in control when tracking:=false"| F2["MoveIt<br/>move_group"]
    F -->|"in control when tracking:=true"| F3["Tracking<br/>switch, bridge, e-stop<br/>source: use_leader:=true or false"]
    F -->|"wrist_camera:=true"| F4["Wrist camera<br/>SO101, real hardware"]
    F -.->|"leader:=local"| F5["Leader arm<br/>leader.launch.py"]

    V -->|"rviz:=true"| V1["RViz<br/>MotionPlanning panel"]
    V -->|"foxglove:=true"| V2["Foxglove<br/>foxglove_bridge"]
```

## Learn more

Each package's README has the details. Start here:

| To learn about | Read |
|----------------|------|
| Joystick buttons, IK teleop, launch arguments, controller modes, the droop compensator and its calibration, gripper compliance, configuration files, how the command path works | [`so_arm_control`](so_arm_control/README.md) ([Joystick](so_arm_control/README.md#joystick), [Launch arguments](so_arm_control/README.md#launch-arguments), [Controller modes](so_arm_control/README.md#controller-modes), [Droop compensator](so_arm_control/README.md#droop-compensator), [Configuration](so_arm_control/README.md#configuration), [Design](so_arm_control/README.md#design)) |
| Which launch file does what, a leader arm or your own node commanding the arm, teach-and-repeat, the wrist camera, the start pose, namespaces, tests and CI | [`so_arm_bringup`](so_arm_bringup/README.md) ([Launch arguments](so_arm_bringup/README.md#launch-arguments), [Who commands the follower](so_arm_bringup/README.md#who-commands-the-follower-tracking), [Tests](so_arm_bringup/README.md#tests)) |
| MoveIt planning, running MoveIt next to your own control stack, limitations | [`so_arm_moveit`](so_arm_moveit/README.md) |
| Robot models, frames, the six-DOF wrist, the parallel gripper, the servo serial port and udev rule, `urdf_config.yaml` | [`so_arm_description`](so_arm_description/README.md) |
| MuJoCo simulation, the standalone viewer, Gymnasium environments | [`so_arm_mujoco`](so_arm_mujoco/README.md) |

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.

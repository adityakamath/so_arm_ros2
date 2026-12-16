# SO-ARM ROS 2

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue?logo=ros)](https://docs.ros.org)
[![CI](https://github.com/adityakamath/so_arm_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/so_arm_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

ROS 2 software stack for the SO-ARM100 family of 5-DOF + gripper robot arms (SO100 and SO101). It provides Pinocchio-based Cartesian IK joystick/GUI teleoperation with self-collision checking, gripper control, teach-and-repeat record/replay, an optional wrist camera (SO101), a dual-arm leader-follower mode, an interface for your own node (visual servoing, a learned policy) to command joint positions, and a MuJoCo simulation.

> [!NOTE]
> **The `main` branch supports ROS 2 Lyrical only.** For other distributions, use the [`kilted`](https://github.com/adityakamath/so_arm_ros2/tree/kilted) or [`jazzy`](https://github.com/adityakamath/so_arm_ros2/tree/jazzy) branch: `git clone -b kilted https://github.com/adityakamath/so_arm_ros2.git` (or `-b jazzy`), then follow that branch's README.

## ⚠️ Safety

**This is a real, motorized robot arm with no hardwired physical emergency stop.** `/emergency_stop` is a software service call (toggled via joystick button) that tells the hardware interface to stop issuing motor commands. It is not a hardware kill switch, and it will not help if the software stack itself has hung, crashed, or lost connection to the joystick. Self-collision checking in `joint_trajectory_bridge` rejects self-colliding targets before they reach the controller, but it is not a substitute for supervision.

On real hardware, `/emergency_stop` is created by `sts_hardware_interface`, which releases torque so the arm goes limp, like cutting power to the servos. While e-stopped, `teleop_ik_node` tracks the arm's live pose, so releasing e-stop holds the arm where it was left instead of snapping back. `ros2_control_hardware_type:=mujoco` serves a simulated `/emergency_stop` that cuts actuation the same way (via [`mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins)), and `use_mock:=true` loads `sts_hardware_interface` with its `/emergency_stop` and faked servo I/O.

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
| Controller | A Steam Deck used as a generic joystick (see [Joystick](#joystick)) |
| Wrist camera | Optional, SO101 only — an Innomaker U20CAM-1080P (or similar UVC webcam) on the Hex-Nut Recess mount |

### Stable device names (udev)

Real hardware (not `ros2_control_hardware_type:=mujoco`) expects the servo bus at a fixed `/dev/ttySERVO`, matching `serial_port`'s xacro default — not whatever `/dev/ttyUSB*`/`/dev/ttyACM*` name the kernel assigns on that boot. This repo doesn't bundle a udev rule; identify the adapter's vendor/product ID with `udevadm info -a -n /dev/ttyUSB0` (or `ttyACM0`) and add a rule like:

```
KERNEL=="ttyACM*", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="xxxx", SYMLINK+="ttySERVO"
```

to `/etc/udev/rules.d/`, then `sudo udevadm control --reload-rules && sudo udevadm trigger` and reconnect the device.

## Installation

Requires [ROS 2](https://docs.ros.org/en/lyrical/) (Lyrical) with:

- [`ros2_control`](https://control.ros.org/) and `ros2_controllers` (`joint_state_broadcaster`, `joint_trajectory_controller`)
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (`sudo apt install ros-lyrical-pinocchio`)
- [`joy`](https://github.com/ros-drivers/joystick_drivers) and [`joy_teleop`](https://index.ros.org/p/joy_teleop/)
- [rosbag2](https://github.com/ros2/rosbag2) with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`), for teach-and-repeat
- Optional, only for [`so_arm_moveit`](so_arm_moveit/README.md): [MoveIt 2](https://moveit.ai) (`ros-<distro>-moveit-ros-move-group`, `-moveit-kinematics`, `-moveit-planners-ompl`, `-moveit-simple-controller-manager`, plus `-moveit-servo` for Servo and `ros-<distro>-pick-ik` for the default IK solver) and `ros-<distro>-controller-manager-msgs`, which its launch file uses to switch controller modes through services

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
> [Droop compensation](#droop-compensation).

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

To restart teleop without restarting control, launch the `so_arm_control` ones separately instead:

```bash
ros2 launch so_arm_control control.launch.py
# in a separate terminal, once that's up:
ros2 launch so_arm_control teleop.launch.py
```

### Launch arguments

The most common arguments for `so_arm_bringup teleop.launch.py` (`--show-arguments` lists them all):

| Argument | Default | Description |
|----------|---------|-------------|
| `model` | `so101` | Robot model: `so100` or `so101` |
| `serial_port` | `""` | Serial port override; empty uses the xacro default (`/dev/ttySERVO`) |
| `use_mock` | `""` | `sts_hardware_interface`'s own mock mode (`true`/`false`); empty uses the xacro default |
| `ros2_control_hardware_type` | `real` | `real` for the STS hardware plugin, `mujoco` for MuJoCo simulation |
| `use_sim_time` | `false` | Use `/clock` from a simulator instead of system time |
| `mujoco_headless` | `false` | `mujoco` only: suppress the viewer window |
| `mujoco_arena` | `false` | `mujoco` only: `true` adds a small tabletop workspace within reach - three graspable cubes and a tray - on top of the default flat skybox+floor scene |
| `namespace` | `""` | ROS namespace for every node (e.g. `arm1`). Every launch file in this repo takes it; it also sets the tf frame prefix to `arm1/` unless `frame_prefix` is given |
| `frame_prefix` | `""` | Prefix for every published TF `frame_id`; empty derives it from `namespace`, or none |
| `wrist_camera` | `true` | Launch the wrist camera driver (real hardware only); `false` if this arm has none fitted |
| `wrist_camera_urdf` | `true` | SO101 only: `false` omits the wrist camera mount/links/joints from `robot_description` |
| `replay_loops` | `""` | Override teach-and-repeat's `replay_loops` (`0` = loop forever, `N>0` = exactly `N` passes); empty uses the yaml default |

The full set for each package is in its own README ([`so_arm_control`](so_arm_control/README.md#launch-arguments), [`so_arm_bringup`](so_arm_bringup/README.md#launch-arguments)).

### Joystick

Teleoperation is configured for a **Steam Deck** used as a generic joystick, not through Steam Input, so the button and axis numbers are specific to that interface.

| Control | Action |
|---------|--------|
| L1 (hold) | Deadman: teleop commands are only sent while it is held |
| Left stick | Linear X / Y |
| Right stick | Linear Z / wrist roll |
| Axis 5 | Gripper open/close (also needs L1) |
| B | Toggle emergency stop |
| X | Toggle between GUI and joystick IK control |
| Y | Toggle recording (teach-and-repeat) |
| A | Toggle replay of the latest recording |

## Configuration

| File | What it sets |
|------|--------------|
| [`so_arm_description/config/urdf_config.yaml`](so_arm_description/config/urdf_config.yaml) | Servo serial port, motor IDs, PID coefficients, mock mode, optional start pose |
| [`so_arm_control/config/control.yaml`](so_arm_control/config/control.yaml) | Controller manager and `so_arm_controller` |
| [`so_arm_control/config/droop_compensator.yaml`](so_arm_control/config/droop_compensator.yaml) | SO101 gravity-droop compensation: fitted per arm, or `enabled: false` (see [Droop compensation](#droop-compensation)) |
| [`so_arm_control/config/teleop.yaml`](so_arm_control/config/teleop.yaml) | Joystick buttons/axes, `teleop_ik_node` parameters (including gripper compliance) |
| [`so_arm_control/config/joint_trajectory_bridge.yaml`](so_arm_control/config/joint_trajectory_bridge.yaml) | Self-collision-check tolerances every control path routes through |
| [`so_arm_bringup/config/record_replay.yaml`](so_arm_bringup/config/record_replay.yaml) | Teach-and-repeat recordings directory, topics, replay loop count |
| [`so_arm_bringup/config/wrist_camera.yaml`](so_arm_bringup/config/wrist_camera.yaml) | Wrist camera device settings |

## Simulation

`ros2_control_hardware_type:=mujoco` runs the same launch files against a MuJoCo model instead of the hardware. The model is generated at launch from the URDF by [`so_arm_mujoco`](so_arm_mujoco/README.md), which is also usable standalone with no ROS. `mujoco_ros2_plugins` and `mujoco_ros2_control_plugins` add a simulated `/emergency_stop` and, for SO101, the wrist camera on `/image_raw`/`/camera_info`, matching the real driver's topics. The dynamics are approximate (see [`so_arm_mujoco`'s Limitations](so_arm_mujoco/README.md#limitations)): use this mode for integration and graph testing, not for validating precise hardware dynamics. To watch a headless run (`mujoco_headless:=true`) from another machine, run `foxglove_bridge` and connect [Foxglove](https://foxglove.dev/) to `ws://<host>:8765`.

## Droop compensation

The SO101's shoulder, elbow and wrist servos droop under the arm's weight. A chained controller, `droop_compensator`, in front of the hardware offsets every arm command to cancel it, for MoveIt, Servo, teleop and replay alike. The shipped values were fitted on one SO101 and only apply between the `rest` and `ready` poses. **Run [`droop_calibration.launch.py`](so_arm_bringup/README.md#droop-compensator-calibration) first, with the arm fully set up** (see [Running](#running)): it writes the values for your arm into [`droop_compensator.yaml`](so_arm_control/config/droop_compensator.yaml). Without a calibration, set `enabled: false`. Toggle it live with `ros2 param set /droop_compensator enabled true|false`. See [`so_arm_control`](so_arm_control/README.md#droop-compensator).

## Gripper compliance (experimental, untested)

`teleop_ik_node`'s `effort_gain` parameter (`so_arm_control/config/teleop.yaml`, default `0.0`) shifts the commanded gripper position away from the raw joystick/GUI target in proportion to `gripper_joint`'s sensed load, so closing on an object yields instead of driving through it — a software approximation of impedance control that stays entirely in Mode 0 (Position): the onboard servo PID remains the fast inner loop, so a stalled host still just holds position rather than pushing indefinitely. Sign and magnitude are uncalibrated — start at `0.0` and raise gradually.

## MoveIt

[`so_arm_moveit`](so_arm_moveit/README.md) plans and executes motions for either model; MoveIt Servo is an option of its `move_group.launch.py`. MoveIt is packaged for Lyrical, and its launch tests run in CI. One command starts everything, with the control stack in the MoveIt mode (and the tracking path next to it, see [Leader arm and external control](#leader-arm-and-external-control)):

```bash
ros2 launch so_arm_bringup follower.launch.py use_mock:=true  # control + move_group (MoveIt in control)
ros2 launch so_arm_bringup viz.launch.py                                    # RViz (MotionPlanning panel) + Foxglove
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4      # fit the droop compensator to your arm
ros2 launch so_arm_moveit move_group.launch.py servo:=true launch_control:=true use_mock:=true  # MoveIt Servo (joint jog) instead
```

Or run MoveIt next to a control stack you started yourself:

```bash
ros2 launch so_arm_control control.launch.py use_mock:=true
ros2 launch so_arm_moveit move_group.launch.py
```

MoveIt Servo (joint jog) is an option of `move_group.launch.py` only. Start the control stack in the `servo` mode, then add `servo:=true`:

```bash
ros2 launch so_arm_control control.launch.py use_mock:=true controller_mode:=servo
ros2 launch so_arm_moveit move_group.launch.py servo:=true
```

Pose goals are solved by `pick_ik` by default; add `kinematics_solver:=kdl` to either command to fall back to KDL.

MoveIt needs different controllers than teleop, and two controllers can't command the same joint, so the control stack runs in one of three [controller modes](so_arm_control/README.md#controller-modes) at a time:

```mermaid
flowchart LR
    subgraph modes["Controller modes, one active at a time"]
        TM["Teleop mode, default<br/>so_arm_controller"]
        MM["MoveIt mode<br/>arm_trajectory_controller<br/>gripper_controller"]
        SM["Servo mode<br/>forward_position_controller<br/>gripper_controller"]
    end
    T["teleop.launch.py"] -->|"starts in"| TM
    F["follower.launch.py"] -->|"tracking:=true"| TM
    F -->|"tracking:=false"| MM
    S["move_group.launch.py"] -->|"servo:=true launch_control:=true"| SM
```

Each launch starts the control stack in its own controller mode: `teleop.launch.py` in `teleop`, `follower.launch.py` in `moveit`, and `move_group.launch.py servo:=true launch_control:=true` in `servo`. Only `follower.launch.py` switches modes while it runs: the `tracking` service swaps `moveit` for `teleop` (tracking a leader or an external client), and back. `follower.launch.py` has no joystick teleop or record/replay (use `teleop.launch.py` for those). To run `move_group` on its own next to a control stack you start yourself, start that stack in the matching mode (`ros2 launch so_arm_control control.launch.py controller_mode:=moveit`). It takes the same `namespace` option, so `namespace:=arm1` on both targets a namespaced arm.

## Leader arm and external control

`follower.launch.py` starts with MoveIt in control (`tracking:=false`, the default); `tracking:=true` at launch, or the `tracking` service, hands the arm to *tracking* a stream of joint positions instead. The stream is either a leader arm (`use_leader`, true by default) or your own node. The follower always starts at the rest pose.

```bash
ros2 launch so_arm_bringup follower.launch.py leader:=local leader_serial_port:=COM5 tracking:=true   # leader arm on this PC, tracked at start-up
ros2 launch so_arm_bringup follower.launch.py leader:=remote tracking:=true             # leader.launch.py runs elsewhere
ros2 launch so_arm_bringup follower.launch.py tracking:=true use_leader:=false          # track your own node (joint_commands_ext)
ros2 launch so_arm_bringup follower.launch.py                                           # start with MoveIt in control (the default)
ros2 service call /tracking std_srvs/srv/SetBool "{data: false}"                       # MoveIt in control ...
ros2 service call /tracking std_srvs/srv/SetBool "{data: true}"                        # ... track again
ros2 service call /use_leader std_srvs/srv/SetBool "{data: false}"                     # while tracking: your node instead of the leader
```

```mermaid
flowchart LR
    M["MoveIt<br/>tracking:=false"] --> C1["MoveIt controllers<br/>arm_trajectory_controller<br/>gripper_controller"]
    L["Leader arm<br/>/leader/joint_states"] -->|"use_leader:=true"| S
    E["Your node<br/>joint_commands_ext"] -->|"use_leader:=false"| S
    W["Watchdog<br/>leader loss / external input stale"] --> S
    S["Tracking<br/>tracking:=true<br/>speed limit, joint limits, self-collision check"] --> C2["so_arm_controller"]
```

- **Leader arm** (`leader:=local|remote`): read-only under `/leader` (torque off, moved by hand), the source once tracking starts. If it stops publishing for a second the follower returns to the rest pose (the gripper keeps its position, so a held object stays held) and follows again once it publishes steadily.
- **Your own node** (visual servoing, a learned policy): publish `sensor_msgs/JointState` positions, any subset of the joints, to `joint_commands_ext` at 10-60 Hz (with `use_leader:=false`, or switch with the `use_leader` service). With a leader attached, `use_leader false` (while tracking) makes the follower take your node's commands instead of the leader's; `use_leader true` goes back. Commands pass joint limits and, when available, a model-based self-collision check, with a default speed cap of 1.5 rad/s per joint for both sources. Read `/joint_states` and `/robot_description` (for pinocchio or your own kinematics) from outside this repository; nothing needs to be edited here. `tracking_config:=<yaml>` overrides the defaults.
- **Stale external input:** after a valid command has been received, 1 s of silence defaults to holding the measured pose. Configure `ext_on_stale` for `hold`, `rest`, `estop` or `none`; `tracking_status` and `fallback_active` report the guard state. An e-stop request can take effect late and does not prove torque-off; the watchdog never releases it.
- **Starting to track** is refused while the e-stop is active or while MoveIt is executing, and `use_leader` is refused while MoveIt is in control. The e-stop works in every mode: `/emergency_stop` (`SetBool`) or the `/emergency_stop_toggle` trigger. The latched `tracking_active` and `use_leader_active` topics say what is in control.
- Joystick teleop (`teleop.launch.py`) is separate and has no leader option. The follower can be real or mocked; the leader is always real.

See [`so_arm_bringup`'s README](so_arm_bringup/README.md#who-commands-the-follower-tracking) for the interface, the parameters, and leader and external-input failure behaviour.

## Tests

```bash
cd so_arm_control/test && for f in test_*.py; do pytest "$f" -q; done   # one file per invocation, in each package
```

ROS style checks run on each package in CI. From this repository's root, with ROS sourced:

```bash
ruff check .
ruff format --check .
for package in so_arm_control so_arm_bringup so_arm_description so_arm_moveit so_arm_mujoco; do
  ament_flake8 "$package"
  ament_pep257 "$package"
done
```

Keep the documented native-library initialization order when sorting imports. The few explicit
import-order exceptions preserve the NumPy ABI setup or optional-dependency checks.

Each package's README has its exact commands. Pytest finds shared test helpers through `pyproject.toml`; for direct `launch_test` invocations, add `so_arm_control/test` to `PYTHONPATH` (using its path relative to your working directory). Run one test file per `pytest` invocation, as CI does: pinocchio and python-fcl need incompatible numpy ABIs, and each launch test owns the ROS graph while it runs. The `launch_testing` pytest plugin needs `pytest<8` (see `requirements-dev.txt`). The MoveIt tests skip themselves when MoveIt isn't installed.

## Design

Every teleop input reaches the arm along one path, and replay always takes priority over manual control while it is active ([details](so_arm_control/README.md#design)):

```mermaid
flowchart LR
    JOY["Joystick"] --> IK["teleop_ik_node<br/>Cartesian IK"]
    IK -->|"ik"| SW["joint_state_switch_node<br/>priority: replay, gui, ik"]
    GUI["GUI sliders"] -->|"gui"| SW
    REP["record_replay_node<br/>teach and repeat"] -->|"replay"| SW
    SW --> BR["joint_trajectory_bridge_node<br/>joint limits, self-collision check"]
    BR --> CTL["so_arm_controller"]
    CTL --> HW["sts_hardware_interface<br/>servos"]
```

CI (`.github/workflows/ci.yml`) runs `ruff` and then every package's tests inside the `ros:lyrical` container. Besides unit and config tests, `launch_testing` integration tests bring up the real stack on the mock STS hardware (`use_mock:=true`): the control stack in each [controller mode](so_arm_control/README.md#controller-modes), the composed `teleop.launch.py` with and without a `namespace`, `follower.launch.py`, the SO100 as well as the SO101, and `so_arm_moveit` end to end.

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.

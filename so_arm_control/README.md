# SO-ARM Control

The `ros2_control` setup for the SO-ARM100 family: the joint trajectory controller, Pinocchio-based Cartesian IK teleop with self-collision checking, gripper control, a gravity-droop compensator for the SO101, and the launch files that bring it all up on real hardware, mock hardware or the MuJoCo simulation.

```mermaid
flowchart LR
    SRC["Command sources<br/>teleop_ik_node, your node, leader arm"] --> SW["joint_state_switch_node<br/>picks one source"]
    SW --> BR["joint_trajectory_bridge_node<br/>joint limits, self-collision check"]
    BR --> SO["so_arm_controller"]
    SO --> DROOP["droop_compensator<br/>gravity offset, arm joints"]
    MI["arm_trajectory_controller<br/>MoveIt"] --> DROOP
    DROOP --> HW["sts_hardware_interface<br/>servos"]
    GR["gripper_controller<br/>MoveIt"] --> HW
```

## Contents

| Path | Purpose |
|------|---------|
| `launch/control.launch.py` | The control stack: `robot_state_publisher`, controller manager, `droop_compensator`, `so_arm_controller`, `joint_trajectory_bridge` |
| `launch/teleop.launch.py` | Joystick Cartesian IK teleop and gripper control for a running follower: `joy_teleop`, `teleop_ik_node` and `target_visualizer_node`, publishing on `joint_commands_joystick` |
| `config/control.yaml` | Controller manager (50 Hz), `so_arm_controller` (joint trajectory), the MoveIt-mode controllers (`arm_trajectory_controller`, `gripper_controller`), the `droop_compensator` controller |
| `config/controller_modes.yaml` | Which motion controllers are active in each [controller mode](#controller-modes) |
| `config/droop_compensator.yaml` | The arm-specific values of the [droop compensator](#droop-compensator): the file to edit for your own arm |
| `config/teleop.yaml` | Joystick buttons/axes, `teleop_ik_node` parameters and target-visualizer wiring |
| `config/joint_trajectory_bridge.yaml` | The collision-checked bridge all control paths route through |
| `src/`, `include/`, `droop_compensator_plugin.xml` | The C++ `droop_compensator` chainable controller |
| `so_arm_control/` | The Python nodes: `teleop_ik_node`, `joint_trajectory_bridge_node`, `joint_state_switch_node`, `bool_toggle_node`, `target_visualizer_node` |
| `so_arm_control/utilities/` | IK, collision checking/resolution, and shared ROS/joint-data helpers |
| `test/launch_test_support.py` | Test-only controller polling and node setup shared by the launch tests |
| `scripts/bootstrap_external_deps.sh` | Installs the collision checker's native/pip dependencies |

Controller startup uses ROS `OnProcessExit` events: joint-state broadcaster, active
motion controllers with droop compensation, telemetry broadcaster, then inactive
controllers. Each spawner waits for its controller manager and startup stops if
a stage fails. Spawners use explicit namespaces so parent launch groups work too.

## Requirements

- ROS 2 Lyrical with `ros2_control`, `ros2_controllers` (`joint_state_broadcaster`, `joint_trajectory_controller`), `joy` and `joy_teleop`.
- [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface), built separately anywhere in this workspace's `src/`.
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio) (`sudo apt install ros-lyrical-pinocchio`) for the IK solver and the droop compensator. The package is built with `ament_cmake` (it compiles the compensator), so it needs a C++ compiler and Pinocchio's headers.
- `python-fcl` and `numpy-stl` (pip) for self-collision checking — install with `./scripts/bootstrap_external_deps.sh`. If missing, `joint_trajectory_bridge` logs an error and disables the check instead of crashing.
- `so_arm_description` for the robot model.
- For `ros2_control_hardware_type:=mujoco`: `so_arm_mujoco`, [`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control) and `mujoco_ros2_control_plugins` (`sudo apt install ros-lyrical-mujoco-ros2-control ros-lyrical-mujoco-ros2-control-plugins`), and [`mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins) for the simulated `/emergency_stop` (not vendored — see the [repository README](../README.md#simulation-optional)).

## Running

```bash
ros2 launch so_arm_control control.launch.py                                        # so101, real hardware
ros2 launch so_arm_control control.launch.py model:=so100                           # so100
ros2 launch so_arm_control control.launch.py use_mock:=true                         # no hardware, simulated motors
ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco     # MuJoCo
ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true  # + cubes/tray
```

`teleop.launch.py` starts only the joystick IK nodes (`joy_teleop` always runs inside the follower). They publish on `joint_commands_joystick`, so run them next to a follower in teleop mode with the joystick as the source (`autonomous:=false debug:=false use_leader:=false`, or the `use_leader` toggle), which does the control and the writing to the hardware. For example, in two terminals:

```bash
ros2 launch so_arm_bringup follower.launch.py teleop:=true use_leader:=false
# in a separate terminal, once that's up:
ros2 launch so_arm_control teleop.launch.py
```

`so_arm_bringup`'s `teleop.launch.py` starts both in one command. The `joy` node is not started for you — run `ros2 run joy joy_node` on whichever machine has the controller plugged in.

### Launch arguments

| Argument | Default | Meaning |
|----------|---------|---------|
| `model` | `so101` | `so100` or `so101` |
| `6dof` | `false` | SO101 only: enable the additional wrist yaw joint throughout the model and controllers |
| `pgripper` | `false` | SO101 only: use the ElRobot parallel gripper (`gripper_joint` is its pinion, 0 = open, 2.17 rad = closed) instead of the stock claw. Independent of `6dof` |
| `allow_unverified_hardware` | `false` | Allow `pgripper:=true` on real hardware. Without it the launch refuses: the pinion range is not calibrated against the servo. Temporary gate |
| `serial_port` | `""` | Serial port; empty uses the xacro default (`/dev/ttySERVO`) |
| `use_mock` | `""` | `true`/`false`; empty uses the xacro default (`false`) |
| `use_sim_time` | hardware dependent | Defaults to `true` for MuJoCo, `false` for real/mock hardware |
| `ros2_control_hardware_type` | `real` | `real` or `mujoco` |
| `mujoco_headless` | `false` | `mujoco` only: suppress the viewer window |
| `mujoco_arena` | `false` | `mujoco` only: `true` adds a small tabletop workspace within reach - three graspable cubes and a tray - on top of the default flat skybox+floor scene |
| `namespace` | `""` | ROS namespace for every node (e.g. `leader`); empty for the single-arm default. Also sets `frame_prefix` to `<namespace>/` unless that is given explicitly |
| `frame_prefix` | `""` | Prefix for every published TF `frame_id` (e.g. `leader/`); empty derives it from `namespace`, or none |
| `wrist_camera_urdf` | `true` | SO101 only: `false` omits the wrist camera mount/links/joints from `robot_description` |
| `controller_mode` | `""` | Which motion controllers start active - `teleop` (the default) or `moveit`; see [Controller modes](#controller-modes) |

`teleop.launch.py` takes `model`, `6dof`, `pgripper`, `frame_prefix` and `namespace`, which must match whatever the follower was given. For example, a namespaced arm:

```bash
ros2 launch so_arm_bringup follower.launch.py teleop:=true use_leader:=false namespace:=arm1   # nodes under /arm1, tf frames "arm1/..."
ros2 launch so_arm_control teleop.launch.py namespace:=arm1
```

Every launch file in `so_arm_ros2` takes the same `namespace` option. `so_arm_bringup`'s `leader.launch.py` pushes its own fixed `/leader` namespace, so nothing is pushed twice.

### Optional SO101 six-DOF wrist

Pass `6dof:=true` to the follower and to teleop, or use the combined bringup launch:

```bash
ros2 launch so_arm_bringup teleop.launch.py 6dof:=true use_mock:=true wrist_camera:=false
```

Yaw is inserted before wrist roll in controller commands, the bridge, the IK solver,
and the droop compensator's pass-through interfaces. The gripper stays last. The arm
controllers then drive six joints and `so_arm_controller` drives seven including the
gripper. The three gravity-compensated joints remain shoulder lift, elbow flex and
wrist flex; the URDF supplies the added wrist's mass to their gravity calculation.
The shipped droop fit was measured on the original wrist and should be checked on the
modified hardware.

The launch flag is the authoritative variant switch; `urdf_config.yaml` remains the
place for servo IDs, PID, calibration bounds and start positions. The 6DOF wrist defaults
to yaw ID 5, roll ID 6 and gripper ID 7 (the xacro arguments `wrist_yaw_motor_id`,
`wrist_roll_6dof_motor_id`, `gripper_6dof_motor_id`; the 6DOF and pinion-gripper values are not in `urdf_config.yaml` yet). Bounds are clamped to the description's six-DOF envelope. MuJoCo receives the
same flag, wrist bounds and camera selection. `model:=so100 6dof:=true` is rejected.
The YAML files keep the stock-wrist values. What differs for the 6-DoF wrist (the joint lists of
the controllers, the droop compensator and the bridge, and the yaw tracking goal) is in
`config/six_dof.yaml`: `control.launch.py` merges the section named after each file over it when
`6dof:=true` (maps merge, lists are replaced). A test checks that the lists stay in step with the
stock ones. `so_arm_moveit` and `so_arm_bringup` have their own `config/six_dof.yaml` in the same
form.

### Controller modes

Two `ros2_control` controllers can't command the same joint at once, so `control.launch.py` loads every motion controller but activates only the ones in the selected mode (`config/controller_modes.yaml`); the rest start `--inactive`.

| Mode | Active motion controllers | Used by |
|------|---------------------------|---------|
| `teleop` (default) | `so_arm_controller` (arm + gripper) | teleop, record/replay, the bridge |
| `moveit` | `arm_trajectory_controller` (arm only) + `gripper_controller` (`gripper_cmd` action) | MoveIt planned execution |

```mermaid
flowchart LR
    T["controller_mode:=teleop"] --> T1["so_arm_controller"]
    M["controller_mode:=moveit"] --> M1["arm_trajectory_controller<br/>gripper_controller"]
    A["always active"] --> A1["joint_state_broadcaster<br/>state_interfaces_broadcaster<br/>droop_compensator"]
```

- `follower.launch.py` starts in `moveit`, and `teleop:=true` swaps to `teleop` (so `so_arm_bringup`'s `teleop.launch.py` runs in `teleop`);
  `move_group.launch.py launch_control:=true` starts in `moveit`.
- Only `follower.launch.py` switches modes at runtime: `teleop_manager_node` swaps `moveit`
  and `teleop` controllers when `teleop` changes. See the
  [bringup README](../so_arm_bringup/README.md#who-commands-the-follower-teleop).
- A standalone [`so_arm_moveit`](../so_arm_moveit/README.md) `move_group` needs a stack started
  with `controller_mode:=moveit`.

Which launch file starts which mode:

```mermaid
flowchart LR
    subgraph modes["Controller modes, one active at a time"]
        TM["Teleop mode, default<br/>so_arm_controller"]
        MM["MoveIt mode<br/>arm_trajectory_controller<br/>gripper_controller"]
    end
    T["so_arm_bringup teleop.launch.py"] -->|"teleop:=true"| TM
    F["follower.launch.py"] -->|"teleop:=true"| TM
    F -->|"teleop:=false"| MM
    S["move_group.launch.py"] -->|"launch_control:=true"| MM
```

## Configuration

**`urdf_config.yaml`** lives in [`so_arm_description/config`](../so_arm_description/README.md#configuration): serial port, baud rate, motor IDs, operating mode, PID coefficients, deadband, per-arm `so101:` and `so100:` sections (joint limits, start pose) and, for the SO101, speed caps. `serial_port` and `use_mock` can also be set on the launch command line; edit the file for the rest.

**Start pose.** By default the arm starts at zero. The SO101 section of `urdf_config.yaml` sets the `<joint>_initial_position` entries (rad); the SO100 section has them commented out, so it starts at zero. Set or uncomment them to send the arm to a pose instead (the mock arm starts there too). They hold the same values as MoveIt's `rest` named state, a separate copy in `so_arm_moveit`'s `so101_srdf_extras.xml`, so change both together. The IK teleop seeds its target from the arm's joint states, so it begins from whatever pose the arm starts in. **Untested on hardware:** the mock arm starting at the pose is verified, the real arm being sent there at startup is not.

**`control.yaml`** sets the controller manager (50 Hz) and `so_arm_controller` (a `JointTrajectoryController` driving six joints, or seven with the optional wrist, through position + velocity interfaces). It also declares the MoveIt-mode controllers - `arm_trajectory_controller` (the same controller, arm joints only), and `gripper_controller` (the stock gripper action controller, `allow_stalling` on) - and `droop_compensator`. **`controller_modes.yaml`** defines which of them each mode activates.

**`teleop.yaml`** maps the joystick (a Steam Deck; see [Joystick](#joystick) for the buttons), and configures `teleop_ik_node` (end effector link, publish rate, `max_acceleration`, `max_target_reach`, and the experimental `effort_gain` — see [Gripper compliance](#gripper-compliance-experimental-untested)).

**`joint_trajectory_bridge.yaml`** configures the bridge used by tracking and teleop:

- `enable_self_collision_check`, `collision_margin` and `intersection_margin` control the
  FCL-based check. A self-colliding target is clamped to a collision-free boundary, or dropped
  if no clamp resolves it.
- Joints omitted from a command hold their measured positions, for example when an external
  client's arm model has no gripper.
- The bridge adds a `joint_trajectory_bridge: adjustments` status to `/diagnostics`
  (`diagnostic_msgs/DiagnosticArray`, `hardware_id` is the namespace, else the model) for the
  processed commands: a change at once, an unchanged status twice a second:
  - `limit_clamped`, `collision_adjusted` and `collision_rejected` are `true`, `false` or `unknown`.
  - Collision results are unknown when the checker is unavailable. Limit clamping is unknown
    when a joint limit is missing and no clamp was applied.

### Joystick

Teleoperation is configured for a **Steam Deck** used as a generic joystick, not through Steam Input, so the button and axis numbers are specific to that interface.

| Control | Action |
|---------|--------|
| L1 (hold) | Deadman: teleop commands are only sent while it is held |
| Left stick | Linear X / Y |
| Right stick | Linear Z / wrist roll |
| Axis 5 | Gripper open/close (also needs L1) |
| B | Toggle emergency stop |

The record, replay and GUI-slider buttons are gone with the old teleop stack; recording and replay are `so_arm_bringup`'s `record_replay.launch.py`.

### Gripper compliance (experimental, untested)

`teleop_ik_node`'s `effort_gain` parameter (`so_arm_control/config/teleop.yaml`, default `0.0`) shifts the commanded gripper position away from the raw joystick target in proportion to `gripper_joint`'s sensed load, so closing on an object yields instead of driving through it — a software approximation of impedance control that stays entirely in Mode 0 (Position): the onboard servo PID remains the fast inner loop, so a stalled host still just holds position rather than pushing indefinitely. Sign and magnitude are uncalibrated — start at `0.0` and raise gradually.

### Droop compensator

The SO101's shoulder, elbow and wrist servos droop under the arm's weight and settle a little differently depending on the direction of the last move. `droop_compensator` is a chained controller in front of the hardware that adds the expected offset to every arm position command, so MoveIt, teleop and replay all benefit. The gripper is commanded directly.

`config/droop_compensator.yaml` holds the values that belong to one particular arm, keyed by model (`so101`, `so100`) and then by hardware type (`real`, `mujoco`, `mock`); `control.launch.py` picks the block for the running stack. Per joint (`shoulder_lift`, `elbow_flex`, `wrist_flex`, in that order):

| Key | Meaning |
|-----|---------|
| `enabled` | `false` passes every command through unchanged |
| `k_eff` | Effective servo stiffness (N·m/rad); the offset is `gravity torque / k_eff` |
| `friction_offset` | rad, applied in the direction of the last commanded motion (backlash/friction) |
| `bias` | rad, direction-independent offset |
| `command_min`, `command_max` | rad; the compensated command never leaves this range (default: the URDF limits) |

The shipped `so101.real` values were fitted on one SO101 (deadband 4, wrist camera off) and validated only between the `rest` and `ready` poses, which is what `command_min`/`command_max` restrict it to. Yours will differ: run the [automated fitting](#automated-fitting) first, with the arm fully set up, or set `enabled: false`. The `mujoco` block needs no fitting; `control.launch.py` derives the simulated stiffness from the `real` block (see [`so_arm_mujoco`](../so_arm_mujoco/README.md#configuration)). The `so100` blocks are disabled placeholders.

Switch it on and off on a running stack, for example to compare:

```bash
ros2 param set /droop_compensator enabled false
ros2 param set /droop_compensator enabled true
```

`k_eff`, `friction_offset`, `bias`, `command_min` and `command_max` can be changed on a running stack too (one value per compensated joint; a wrong count, a non-positive `k_eff` or a non-finite value is rejected and changes nothing). The read-only `live_reconfigure` parameter says the controller supports it. Such a change is not saved: edit the yaml for that.

```bash
ros2 param set /droop_compensator k_eff "[30.0, 10.0, 9.0]"
```

The config is installed, not linked, so rebuild after editing it: `colcon build --packages-select so_arm_control`.

If the arm buzzes under streamed teleop, set the three `friction_offset` values to `0` and keep the gravity and bias terms.

#### Automated fitting

**Run this first on a new arm, with the arm fully set up** (servos calibrated, serial port set, and the gripper, 6-DoF wrist or parallel gripper, wrist camera and payload mounted as you will use them), so that you can update your `droop_compensator.yaml`. The fit measures the weight on the arm: change the mechanics or the payload later, and you fit again. Mock hardware has no droop, so it cannot be calibrated (use `apply:=false` only to try the procedure).

One command fits the compensator to your arm, writes the result into its config and checks it worked. The launch file lives in `so_arm_bringup` (it starts the MoveIt stack); the node (`droop_calibration_node`) and its numeric half (`utilities/droop_fit.py`) live here:

```mermaid
flowchart LR
    S["Start<br/>teleop:=false"] --> MS["Measure<br/>rounds:=N"]
    MS --> F["Fit<br/>k_eff, friction_offset, bias"]
    F --> W["Write<br/>source and installed yaml, backups"]
    W --> VF["Verify<br/>verify_rounds:=N"]
    VF -->|"below min_improvement"| RB["Roll back<br/>rollback_on_failure:=true"]
```

```bash
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4 rounds:=5 verify_rounds:=2
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4 apply:=false   # measure and fit only
```

It starts the MoveIt stack (`follower.launch.py`), then `droop_calibration_node`:

1. switches the compensator off and moves the arm to `rest`;
2. sweeps `rest → ready → rest` in steps, `rounds` times, so every interior pose is reached from both directions, and records where the arm settles against where it was commanded;
3. fits `k_eff`, `friction_offset` and `bias` per joint by least squares against the URDF's gravity torque, and refuses to go on if the fit is not plausible (a negative stiffness, no measurable droop, data that cannot separate the three terms, and so on);
4. writes the fit into `droop_compensator.yaml` (the workspace source and the installed copy, with the old files saved in the output folder), retunes the **running** compensator with it, no restart, and switches it on;
5. sweeps `verify_rounds` more times with the compensator on, and compares the error at the interior poses with step 2. If it did not fall by `min_improvement` (2×) on every joint, the config and the controller are put back as they were;
6. ends at `rest` and shuts the stack down.

| Argument | Default | Meaning |
|----------|---------|---------|
| `serial_port`, `model`, `use_mock`, `wrist_camera`, `wrist_camera_urdf` | as `follower.launch.py`, but `wrist_camera:=false`; it always starts the follower with `teleop:=false` (the sweep runs through MoveIt) | The stack. Keep `wrist_camera_urdf` as it is on the arm: the gravity model the fit uses must match what is mounted |
| `rounds`, `verify_rounds` | `3`, `1` | Sweeps to measure, and to verify |
| `fractions` | `0.25,0.5,0.75,1.0` | Poses on the way out, as fractions of `rest → ready`: strictly increasing, ending at `1.0`. The way back retraces them |
| `rest`, `ready` | `""` | Five comma-separated joint values; empty uses MoveIt's `rest` and `ready` named states |
| `settle_time`, `average_time`, `max_joint_speed` | `3.0`, `1.0`, `0.35` | Seconds to wait and to average at each pose, and rad/s of the sweep |
| `apply` | `true` | `false` measures and fits only, changing nothing |
| `min_improvement`, `rollback_on_failure` | `2.0`, `true` | The verification threshold, and whether to restore on failure |
| `config_source`, `profile` | found from the install tree, `real` | The workspace `droop_compensator.yaml`, and the block of it to update |
| `output_dir` | `./droop_calibration/<time>` | Where the CSVs, the saved old configs and `report.json` go |

Things to know:

- **The stack starts the arm at the `rest` pose** (the [startup pose](../so_arm_bringup/README.md#startup-pose) set in `urdf_config.yaml`; at zero, straight out, if you comment that out, in which case the node moves it to `rest` first). Start with the arm folded and the area clear, and use a power supply rated for all six servos moving at once: an undersized one drops the servos off the bus partway through, and the stack then shuts the hardware down.
- **It moves the arm** only between your `rest` and `ready`, slowly, and only along paths MoveIt's collision check accepts. `shoulder_pan` and `wrist_roll` never move, and `rest` and `ready` must agree on them.
- **The two end poses are left out of the verification.** The compensator never pushes a command outside its `command_min`/`command_max` (set here to the swept range), so at `rest` and `ready` it has nothing to correct.
- **Mock hardware does not droop.** `use_mock:=true` is refused unless `apply:=false`, and then the fit is rejected as "no droop to fit": useful only for trying the procedure.
- **Needs** MoveIt (like `follower.launch.py`'s moveit mode; this package cannot declare it, as `so_arm_moveit` depends on it) and a build with runtime retuning, which the node checks for. After a calibration the new values are in both the installed config and the workspace copy, so later launches use them without a rebuild, and a rebuild keeps them. If the workspace copy cannot be found the node says so, and only the installed copy changes.
- Single arm, no namespace.

## Using it with another payload or robot

`teleop.yaml` and `control.yaml` assume a single SO-ARM; a host robot embedding this arm (as `so_arm_bringup`'s `leader.launch.py` does for the leader arm) launches `control.launch.py` per arm with a distinct `frame_prefix`, and composes teleop separately. There is no payload macro here — `so_arm_description`'s URDF is the whole robot, not a module meant to mount on something else.

## Tests

```bash
cd so_arm_control/test
for f in test_*.py; do pytest "$f" -q; done      # one file at a time, as CI does
```

The C++ `droop_compensator` has a gtest (`test/test_droop_compensator.cpp`), built when testing is on: `colcon build --packages-select so_arm_control --cmake-args -DBUILD_TESTING=ON`, then `colcon test --packages-select so_arm_control`.

The `launch_testing` tests start the real stack on the mock STS hardware (`use_mock:=true`, so `sts_hardware_interface` must be built), and need `pytest<8` (see `requirements-dev.txt`).

## Design

**Command path:** every teleop input reaches the arm along the follower's teleop path:

```mermaid
flowchart LR
    JOY["Joystick"] --> IK["teleop_ik_node<br/>Cartesian IK"]
    IK -->|"ext (joint_commands_ext)"| SW["joint_state_switch_node<br/>priority: rest, leader, ext"]
    SW --> BR["joint_trajectory_bridge_node<br/>joint limits, self-collision check"]
    BR --> CTL["so_arm_controller"]
    CTL --> HW["sts_hardware_interface<br/>servos"]
```

- `teleop_ik_node` (joystick Cartesian IK) publishes to `joint_commands_joystick`, the
  follower's joystick source.
- `joint_state_switch_node` forwards the source that the `autonomous`, `debug` and `use_leader` switches choose (`rest` outranks them while the watchdog's fallback is active) and ramps to it:
  - Joint velocity limits apply; `<input>.max_velocity` can cap an input lower.
  - `joint_states_topic` makes a newly selected input ramp from the measured pose.
- `joint_trajectory_bridge_node` checks self-collision against the SRDF exclusions before
  publishing a `JointTrajectory` to `so_arm_controller`.

The small support nodes:

| Node | What it does |
|------|--------------|
| `bool_toggle_node` | Turns a joystick button press into a toggle: `/emergency_stop` and `/joint_state_switch` flip on each press, and stay in sync when the services are called from elsewhere |
| `joint_state_switch_node` | Forwards the one source that three SetBool switches choose (`autonomous`: `ext`; else `debug`: `debug`; else `use_leader`: `leader` or `joystick`), with a `rest` override, and republishes it speed-limited. `so_arm_bringup`'s `follower.launch.py` uses it, and it only outputs while `teleop_manager_node`'s `teleop_active` topic is true |
| `target_visualizer_node` | Publishes an RViz marker for the IK target, colour-coded by state (e-stop, IK teleop driving) |

While e-stopped, `teleop_ik_node` tracks the arm's live pose as its target, so releasing e-stop holds the arm where it was left by hand instead of snapping back. In `mujoco` mode, `mujoco_ros2_control`'s own control node runs the simulation instead of `ros2_control_node`, and loads `so_arm_mujoco`'s `config/mujoco_ros2_control_plugins*.yaml` for the simulated `/emergency_stop` and wrist camera.

**Why a chained controller for droop.** Compensating inside the controller chain, in front of the hardware, lets every command path share one mechanism instead of each path correcting itself: `so_arm_controller` and `arm_trajectory_controller` list `droop_compensator/<joint>` as their command interfaces. It is C++ because it runs in the real-time update loop, which is why this package builds with `ament_cmake` and installs the Python nodes alongside. The offset is `tau(q) / k_eff + dir * friction_offset - bias`, with `tau(q)` the gravity torque from the URDF (Pinocchio), slew-limited and capped so a bad fit can't throw the arm. The direction term flips with the sign of the commanded motion, which is why streamed teleop can buzz with it on.

**Start-pose margin.** The `rest` values are commanded, not where the arm settles: the elbow overshoots a command by about 0.018 rad, so it is commanded to -1.55 to land near -1.57, where the collision model has clearance.

**Tests.** Unit and config tests cover the collision-checked bridge and the FCL self-collision checker (both models), the IK solver and motion limits, the toggle and mode-colour logic, launch arguments, namespace and TF-prefix behavior in the launch files, and that the yaml configs agree with each other (joint names, topics, every controller mode naming declared, non-conflicting controllers). One file per `pytest` invocation because pinocchio and python-fcl need incompatible numpy ABIs. `launch_testing` tests (`test_control_launch.py`, `test_control_so100_launch.py`, `test_teleop_launch.py`, `test_controller_mode_moveit_launch.py`) check which controllers are active in each mode.


Teleop waits for complete joint feedback and holds the seeded joint command until a nonzero
Twist requests arm motion. Zero joystick messages do not align the wrist to the configured IK
orientation. E-stop and input handover reset this motion gate. This prevents startup IK from
rotating the wrist before operator input; it does not replace hardware calibration or the
controller's droop-compensation commissioning.

# SO-ARM Bringup

Top-level orchestration for the SO-ARM100 family. `teleop.launch.py` starts the follower in teleop mode plus joystick IK teleop for a single arm; `follower.launch.py` starts control, MoveIt and the camera for a single arm, and `viz.launch.py` opens RViz and Foxglove for it; that arm can also be driven by a read-only leader arm or by your own node (see [Who commands the follower](#who-commands-the-follower-teleop)). The two are separate: teleop has no leader option. This package also holds the wrist camera driver and record/replay nodes — neither controls nor calibrates the robot, so they live here instead of `so_arm_control`.

```mermaid
flowchart TB
    T["teleop.launch.py"]
    F["follower.launch.py"]
    V["viz.launch.py"]

    T -->|"teleop:=true use_leader:=false"| F
    T --> T2["Teleop IK<br/>joystick, publishes joint_commands_joystick"]

    F --> F1["Control<br/>ros2_control, droop compensator"]
    F -->|"in control when teleop:=false"| F2["MoveIt<br/>move_group"]
    F -->|"in control when teleop:=true"| F3["Teleop<br/>switch, bridge, e-stop<br/>source: autonomous, debug, use_leader"]
    F -->|"wrist_camera:=true"| F4["Wrist camera<br/>SO101, real hardware"]
    L["leader.launch.py<br/>started separately"] -.->|"/leader/joint_states"| F

    V -->|"rviz:=true"| V1["RViz<br/>MotionPlanning panel"]
    V -->|"foxglove:=true"| V2["Foxglove<br/>foxglove_bridge"]
```

## Contents

| Path | Purpose |
|------|---------|
| `launch/teleop.launch.py` | Single-arm teleop bringup: `follower.launch.py` in teleop mode (`teleop:=true use_leader:=false`) plus `so_arm_control`'s `teleop.launch.py`, which publishes the joystick IK on `joint_commands_joystick` |
| `launch/follower.launch.py` | Single-arm bringup: control + `so_arm_moveit`'s `move_group`, the wrist camera, and the teleop path that lets a leader arm or your own node drive the arm instead of MoveIt (`teleop`, `use_leader`) |
| `launch/viz.launch.py` | RViz with the MoveIt MotionPlanning panel and `foxglove_bridge`, for a running follower (`rviz:=false` / `foxglove:=false` leave one out) |
| `launch/leader.launch.py` | A read-only leader arm under `/leader` (torque off, moved by hand). Always started separately; `follower.launch.py` follows it while `use_leader` is on |
| `launch/record_replay.launch.py` | `record_replay_node` alone |
| `launch/wrist_camera.launch.py` | The wrist camera driver alone |
| `launch/droop_calibration.launch.py` | The MoveIt stack plus `so_arm_control`'s `droop_calibration_node`: fits, writes and verifies the droop compensator for your arm, then shuts down |
| `config/record_replay.yaml` | Recordings directory, topics, replay loop count |
| `config/follower.yaml` | Teleop inputs' speed caps, the external input's topic, and the teleop manager's service timeout |
| `config/source_watchdog.yaml` | When a silent input (the leader or your own node) counts as lost, how long it must publish before the follower follows it again, and what to do when your own node goes silent (`ext_on_stale`) |
| `config/diagnostic_aggregator.yaml` | Groups the teleop diagnostics under `SO-ARM/Teleop` for `diagnostic_aggregator` (`diagnostic_aggregator:=true`) |
| `config/wrist_camera.yaml`, `wrist_camera_calibration.yaml` | Camera device settings and a placeholder (FOV-derived, not measured) calibration |
| `so_arm_bringup/record_replay_node.py` | Records `/joint_states` + `/state_interfaces_broadcaster/{names,values}` + `/tf` to mcap; replays the latest as joint commands |
| `so_arm_bringup/teleop_manager_node.py` | The `teleop` service: swaps between MoveIt's controllers and the tracking controller |
| `so_arm_bringup/source_watchdog_node.py` | Guards the chosen source: rest or hold while it is silent, as each source's `on_stale` says; teleop diagnostics |
| `so_arm_bringup/opencv_camera_node.py` | Generic OpenCV camera driver; this repo's one deployment is the wrist camera |
| `recordings/` | Where `record_replay_node` writes and reads mcap bags |

## Requirements

The other SO-ARM packages (`colcon build --packages-up-to so_arm_bringup` brings in `so_arm_control`, `so_arm_description` and `sts_hardware_interface`), plus `rosbag2` with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`) for record/replay, `cv_bridge` + `python3-opencv` for the wrist camera, and `diagnostic_aggregator` (`ros-lyrical-diagnostic-aggregator`) for `diagnostic_aggregator:=true`. See `so_arm_control`'s [Requirements](../so_arm_control/README.md#requirements) for the IK/collision-checking dependencies.

## Running

```bash
ros2 launch so_arm_bringup teleop.launch.py                                    # follower in teleop mode + joystick IK teleop, real hardware
ros2 launch so_arm_bringup teleop.launch.py model:=so100 wrist_camera:=false   # so100, no camera
ros2 launch so_arm_bringup teleop.launch.py use_mock:=true                     # no hardware, simulated motors
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco # MuJoCo
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true  # + cubes/tray
ros2 launch so_arm_bringup follower.launch.py                                 # MoveIt, real hardware (teleop:=true hands the arm to the chosen source)
ros2 launch so_arm_bringup follower.launch.py teleop:=true autonomous:=true   # your autonomous node on joint_commands_ext writes
ros2 launch so_arm_bringup leader.launch.py serial_port:=COM5                  # the leader arm (this computer or another one)
ros2 launch so_arm_bringup follower.launch.py teleop:=true                    # the leader arm drives the follower (use_leader defaults to true)
ros2 launch so_arm_bringup viz.launch.py                                       # RViz (MotionPlanning panel) + Foxglove for a running follower
ros2 launch so_arm_bringup leader.launch.py serial_port:=COM5                  # ... the leader arm's own launch
ros2 launch so_arm_bringup follower.launch.py follower_config:=/path/my.yaml   # your own tracking parameters
ros2 launch so_arm_bringup record_replay.launch.py                             # record/replay alone
ros2 launch so_arm_bringup wrist_camera.launch.py                              # wrist camera alone
```

No wrist camera fitted? Leave `wrist_camera` at its `true` default — the driver detects the missing camera, logs a warning, and exits cleanly instead of crashing; set `wrist_camera:=false` to skip it entirely.

### Optional SO101 six-DOF wrist

Add `6dof:=true` to `teleop.launch.py` or `follower.launch.py`. The flag defaults to false and
is supported only for SO101. Bringup passes it to control, MoveIt and teleop IK. The leader's joint list is the five-joint arm, so do not choose the leader source with
`6dof:=true`; your autonomous node, the joystick and the debug sliders work with it.

```bash
ros2 launch so_arm_bringup teleop.launch.py 6dof:=true use_mock:=true wrist_camera:=false
ros2 launch so_arm_bringup follower.launch.py 6dof:=true use_mock:=true wrist_camera:=false
```

`pgripper:=true` (SO101 only) selects the ElRobot parallel gripper in `teleop.launch.py`, `follower.launch.py` and `viz.launch.py`. It works with mock and MuJoCo hardware. On real hardware it is refused unless you add `allow_unverified_hardware:=true`, because its range is not calibrated. The follower refuses it with a leader arm. In teleop the gripper input is mapped across the pinion range, and `gripper_open_fraction` (default 0.5) sets where the gripper rests open. See [`so_arm_description`](../so_arm_description/README.md#optional-so101-parallel-gripper).

Standalone `record_replay.launch.py` also accepts `model` and `6dof`; use values that
match the arm. Replay requires the complete configured joint set, so a five-DOF
recording does not implicitly supply a command for the new yaw servo.

### Launch arguments

Both `teleop.launch.py` and `follower.launch.py` share `model`, `serial_port`, `use_mock`, `use_sim_time`, `ros2_control_hardware_type`, `mujoco_headless`, `mujoco_arena`, `namespace` and `frame_prefix` with `so_arm_control control.launch.py` — see its [Launch arguments](../so_arm_control/README.md#launch-arguments). Both also take `wrist_camera` (default `true`: launch `wrist_camera_node`, real hardware only; forced off when `wrist_camera_urdf` is `false`) and `wrist_camera_urdf` (default `true`; SO101 only: `false` omits the wrist camera mount/links/joints from `robot_description`, which also disables the camera node — no mount means no camera to talk to). `teleop.launch.py` adds:

| Argument | Default | Meaning |
|----------|---------|---------|
| `replay_loops` | `""` | Override `record_replay_node`'s `replay_loops` (`0` = loop forever, `N>0` = exactly `N` passes); empty uses the yaml default |

`follower.launch.py` adds:

| Argument | Default | Meaning |
|----------|---------|---------|
| `kinematics_solver` | `pick_ik` | `pick_ik`, or `kdl` as the fallback |
| `teleop` | `false` | `false` starts with MoveIt in control; `true` starts with `so_arm_controller` writing the joint positions. The `teleop` service changes it while running |
| `autonomous` | `false` | Start-up value of the `autonomous` switch: `true` = your autonomous node on `joint_commands_ext` writes; `false` = a person drives. The `autonomous` service changes it while running |
| `debug` | `false` | Start-up value of the `debug` switch (a person drives): `true` = only `joint_commands_debug` (the GUI sliders) writes. The `debug` service changes it while running |
| `use_leader` | `true` | Start-up value of the `use_leader` switch (a person drives, `debug` off): `true` = the leader arm (start `leader.launch.py` separately), `false` = the joystick IK. The `use_leader` service changes it while running |
| `follower_config` | `""` | Path of a parameters YAML for the teleop stack (the external input, the teleop manager, the leader watchdog), loaded after the shipped defaults — see [Who commands the follower](#who-commands-the-follower-teleop) |
| `diagnostic_aggregator` | `false` | `true` also starts `diagnostic_aggregator` for the teleop diagnostics — see [Who commands the follower](#who-commands-the-follower-teleop) |

`leader.launch.py` takes `model`, `serial_port` and `use_sim_time`. `wrist_camera.launch.py` takes `index_or_path` and `camera_info_url` (both empty by default, falling back to yaml).

### Startup pose

Teleop waits for complete joint feedback and a nonzero motion input before solving IK.
MuJoCo automatically selects simulation time throughout control, teleop, MoveIt and record/replay.
Native SO100 simulation starts at its existing `ready` pose, away from joint-limit boundaries;
real hardware reads its measured position, and mock mode retains its zero start.

Every launch starts the SO101 at the rest pose (the SO100 starts at zero unless you set its start pose): the `so101:` section of `so_arm_description/config/urdf_config.yaml` sets a `<joint>_initial_position` for each arm joint, which `sts_hardware_interface` sends to the servos when the control stack starts (and the simulated arm starts there with `use_mock:=true`). They hold the same values as MoveIt's `rest` named state, which is a separate copy in `so_arm_moveit`, so change both together; comment them out to start at zero instead. The IK teleop seeds its target from the arm's joint states, so it begins from the rest pose too. The SO100 has none. A real arm is sent there at the servos' full speed and without a collision check on the way, so keep its workspace clear.

### MoveIt

`teleop.launch.py` is this launch in teleop mode plus the joystick IK nodes. `follower.launch.py` on its own starts the control stack in the `moveit` [controller mode](../so_arm_control/README.md#controller-modes) and `so_arm_moveit`'s `move_group.launch.py` alongside it, plus the wrist camera, and no teleop nodes. Switching between MoveIt, the leader, your own node and the joystick IK does not need a relaunch (see below). The joystick IK is an external client of the follower: start `follower.launch.py` yourself and run `so_arm_control`'s `teleop.launch.py` next to it, or let `teleop.launch.py` of this package do both.

`6dof` and `wrist_camera_urdf` reach both the control stack and MoveIt's planning model, so they can't disagree. It needs MoveIt installed (`teleop.launch.py` starts it too); `so_arm_bringup` doesn't depend on it. See [`so_arm_moveit`](../so_arm_moveit/README.md) for what to do once it is up.

### Namespacing

`namespace:=arm1` on `teleop.launch.py` puts control, MoveIt, tracking, teleop and the wrist camera all under `/arm1`, with TF frames prefixed `arm1/` (set `frame_prefix` to override that). `record_replay.launch.py` and `wrist_camera.launch.py` take `namespace` too, for launching them on their own. The leader always sits under `/leader` (frames `leader/`), whatever `namespace` the follower gets.

```bash
ros2 launch so_arm_bringup teleop.launch.py namespace:=arm1 use_mock:=true
```

## Configuration

| File | What it sets |
|------|--------------|
| `config/record_replay.yaml` | Recordings directory (`recordings/`, resolved via `ament_index`), topics, joint names, publish rate, `replay_loops` |
| `config/wrist_camera.yaml` | Device index/path, resolution, framerate, compressed-stream settings |
| `config/wrist_camera_calibration.yaml` | Placeholder camera intrinsics (FOV-derived, not measured) — pass a real one with `camera_info_url` once you have it |

The rest of the system is configured in the packages that own it — see `so_arm_control`'s [Configuration](../so_arm_control/README.md#configuration).

## Teach-and-repeat

`record_replay_node` records the arm's realized joint states (not the commanded targets) plus TF to an mcap bag under `recordings/`, and replays the most recent one as joint commands on `joint_commands_ext`, the follower's external input, so the follower must be in teleop mode with the autonomous source chosen (`teleop:=true autonomous:=true`). The joystick IK has its own topic, so the two do not collide, but only the chosen source writes to the arm. Start and stop recording and replay by calling the node's services (`/record`, `/replay`); the joystick buttons for them were removed.

## Leader arm

- `leader.launch.py` starts a second, read-only arm. It is always started separately, on this
  computer or another one on the same network; `follower.launch.py` follows it while `use_leader` is on. The
  leader is always real hardware: `use_mock` applies to the follower only.
- The leader's URDF has no `<command_interface>` entries. `sts_hardware_interface` reads the
  joints with torque off, so the leader can be moved by hand.
- The leader runs `robot_state_publisher`, `controller_manager` and `joint_state_broadcaster`
  under `/leader`. It has no motion controllers, `droop_compensator` or
  `joint_trajectory_bridge`, since nothing is commanded.
- Joystick teleop (`teleop.launch.py`) starts the follower without a leader. The follower can be
  real or mocked; the leader is always real.

## Who commands the follower (teleop)

`follower.launch.py` starts at the rest pose and always runs the teleop path. Who commands the arm
is a tree of four switches. Each is a `std_srvs/SetBool` service, has a launch argument of the same
name for its start-up value, and reports its state on a latched `<name>_active` topic
(`std_msgs/Bool`). Each also has a `std_srvs/Trigger` toggle, `<name>_toggle`, which the joystick
and Foxglove's one-click buttons call.

```mermaid
flowchart TB
    T{"teleop"} -->|"false (default)"| M["MoveIt<br/>Plan and Execute in RViz or from your own code"]
    T -->|"true: so_arm_controller writes"| A{"autonomous"}
    A -->|"true"| E["ext<br/>joint_commands_ext<br/>your autonomous node"]
    A -->|"false: a person drives"| D{"debug"}
    D -->|"true"| G["debug<br/>joint_commands_debug<br/>GUI sliders"]
    D -->|"false"| U{"use_leader"}
    U -->|"true (default)"| L["leader<br/>/leader/joint_states"]
    U -->|"false"| J["joystick<br/>joint_commands_joystick<br/>teleop_ik_node"]
```

| Switch (service, launch argument, topic) | Default | Meaning |
|---|---|---|
| `teleop` (`teleop_toggle`, `teleop_active`) | `false` | `false`: MoveIt is in control. `true`: `so_arm_controller` writes the joint positions, from the source below |
| `autonomous` (`autonomous_toggle`, `autonomous_active`) | `false` | `true`: your autonomous node on `joint_commands_ext`. `false`: a person drives |
| `debug` (`debug_toggle`, `debug_active`) | `false` | With `autonomous` false: `true` = only `joint_commands_debug` (the GUI sliders) writes |
| `use_leader` (`use_leader_toggle`, `use_leader_active`) | `true` | With `autonomous` and `debug` false: `true` = the leader arm, `false` = the joystick IK |

- Any number of sources can publish at once. Only the chosen one is forwarded. The latched
  `teleop_source` topic (`std_msgs/String`: `leader`, `joystick`, `ext` or `debug`) says which.
- A chosen source that has not published leaves the arm where it is. It does not fall back to
  another source.
- `autonomous`, `debug` and `use_leader` are remembered whatever the arm is doing, so they can be
  set while MoveIt is in control or in another mode. They take effect when they apply.
- Switching sources is immediate: every source stays subscribed, and the ramp starts from the
  measured pose, so the arm never jumps.

```bash
ros2 service call /teleop std_srvs/srv/SetBool "{data: true}"        # so_arm_controller writes
ros2 service call /autonomous std_srvs/srv/SetBool "{data: true}"    # your autonomous node writes
ros2 service call /use_leader_toggle std_srvs/srv/Trigger            # flip leader <-> joystick
ros2 service call /teleop std_srvs/srv/SetBool "{data: false}"       # back to MoveIt
```

**Command path:** each source goes through the watchdog's fallback, the speed cap, the joint limits
and the self-collision check before it reaches `so_arm_controller`:

```mermaid
flowchart LR
    M["MoveIt<br/>teleop:=false"] --> C1["MoveIt controllers<br/>arm_trajectory_controller<br/>gripper_controller"]
    L["leader<br/>/leader/joint_states"] --> S
    J["joystick<br/>joint_commands_joystick"] --> S
    E["ext<br/>joint_commands_ext"] --> S
    D["debug<br/>joint_commands_debug"] --> S
    W["Watchdog<br/>chosen source lost"] --> S
    S["joint_state_switch_node<br/>teleop:=true<br/>speed limit, joint limits, self-collision check"] --> C2["so_arm_controller"]
```

- **Switching modes:**
  - Starting teleop stops MoveIt's controllers and starts `so_arm_controller`; stopping teleop
    reverses this, since the controllers claim the same joints.
  - Starting teleop is refused while the e-stop is active or MoveIt is executing a trajectory.
- **Command path details:**
  - `joint_state_switch_node` ramps from the measured pose and freezes while the e-stop is on.
    Each source is capped at 1.5 rad/s per joint by default, on top of joint limits.
    `<source>.max_velocity` applies throughout teleop, not just during handovers. These caps
    limit the command ramp, not the arm's physical speed.
  - `joint_trajectory_bridge` applies joint limits and, when available, model-based
    self-collision checks. These do not cover the environment or replace independent physical
    safeguards.

The four sources:

- **leader:** `/leader/joint_states`, from `leader.launch.py`, always started separately (this
  computer or another one on the same Zenoh network).
- **joystick:** `teleop_ik_node` (`so_arm_control`'s `teleop.launch.py`) integrates the stick twist
  from the always-running `joy_teleop` and publishes `joint_commands_joystick`.
- **ext:** your autonomous node. Publish `sensor_msgs/JointState` names and positions on
  `joint_commands_ext` at about 10-60 Hz. Send any subset of joints; the rest hold their position.
  `record_replay_node` publishes here too.
- **debug:** the GUI sliders, on `joint_commands_debug`.

| Name (relative to the follower's namespace) | Type | Use |
|---|---|---|
| `teleop`, `autonomous`, `debug`, `use_leader` | `std_srvs/SetBool` | The four switches |
| `<switch>_toggle`, `emergency_stop_toggle` | `std_srvs/Trigger` | Flip a switch, for the joystick and one-click buttons |
| `teleop_active`, `autonomous_active`, `debug_active`, `use_leader_active` | `std_msgs/Bool`, latched | The state of each switch |
| `teleop_source` | `std_msgs/String`, latched | The chosen source: `leader`, `joystick`, `ext` or `debug` |
| `active_joint_input` | `std_msgs/String`, latched | The input the switch forwards: the chosen source, or `rest` while the watchdog's fallback is active |
| `joint_commands_joystick`, `joint_commands_ext`, `joint_commands_debug` | `sensor_msgs/JointState` | Source commands (names + positions, any subset) |
| `/diagnostics` (absolute) | `diagnostic_msgs/DiagnosticArray` | Status `source_watchdog_node: teleop`: the chosen source and stale/e-stop state. `hardware_id` is the namespace, else the model |
| `fallback_active` | `std_msgs/Bool`, latched | Whether the stale-source fallback controls the switch |
| `joint_states` | `sensor_msgs/JointState` | The measured state |
| `robot_description` | `std_msgs/String`, transient-local | The URDF of the running model |
| `emergency_stop` | `std_srvs/SetBool` | The hardware e-stop (`emergency_stop_toggle` is a `Trigger` that flips it); `emergency_stop_active` is the latched `Bool` status |

- Read the measured state from `joint_states` and the URDF from `robot_description`. The URDF
  provides the joint names for pinocchio and works with each model and `6dof:=true`.
- Dataset recording can use `joint_states` for observations, the source topics or
  `joint_commands` for actions, and `teleop_active` and `teleop_source`.

**Joystick (`joy_teleop`, always running):** `follower.launch.py` starts `joy_teleop` in every
mode, with `config/joystick.yaml`. The sticks publish `target_teleop` and `gripper_teleop` for the
joystick IK; the buttons call the Trigger toggles, so the joystick switches modes and sources. The
`joy` node itself is not started: run `ros2 run joy joy_node` on the machine with the controller
plugged in. The button numbers are for a Steam Deck used as a generic joystick; check them with
`ros2 topic echo /joy` and change them in `config/joystick.yaml`. Held buttons fire once, on the
press. The sticks need `joy_node` to repeat its state (`autorepeat_rate` above 0, for example
20 Hz): the IK target moves by twist times the time between messages.

`follower_config:=<yaml>` passes your own parameter file for the switch node, the teleop manager and the source watchdog; it is loaded after `config/follower.yaml` and `config/source_watchdog.yaml`, so it only needs the keys it changes, for example:

```yaml
/**/joint_state_switch_node:
  ros__parameters:
    ext.max_velocity: 0.0          # no additional cap on your node's commands
    leader.max_velocity: 0.0       # no additional cap on leader commands
    ext.topic: my_joint_targets    # where your node publishes
/**/source_watchdog_node:
  ros__parameters:
    ext_topic: my_joint_targets    # watch the same input
    ext_on_stale: rest             # hold (default), rest or none
```

- `move_group` keeps running while teleop is on, but cannot execute until `teleop` is false.
- The follower can be real or mocked (`use_mock:=true`); the leader is always real.
  Joystick teleop (`teleop.launch.py`) starts the follower with the joystick as the source.

**E-stop:**

- `/emergency_stop` (`SetBool`) works in every mode. The launch also provides
  `/emergency_stop_toggle` (`Trigger`) to flip it.
- While `emergency_stop_active` is true, the switch freezes, the bridge drops commands and
  starting teleop is refused. On release, teleop goes to wherever its source is.

**Start-up:**

- The follower starts at the rest pose (`urdf_config.yaml`'s start pose), with MoveIt in control
  by default.
- With `teleop:=true` and the leader chosen (the default), it follows the leader as soon as the
  leader publishes. The move from rest goes through the speed cap and the bridge's joint limits
  and self-collision check. If there is no leader, the arm holds.

**If the chosen source stops:**

- While teleop is on, `source_watchdog_node` watches the chosen source (`teleop_source`); it
  does not guard sources that are not chosen, or any source while MoveIt is in control. A source
  that never published is not lost: the arm just holds.
- After `timeout` seconds of silence (default 1), it sets `fallback_active` and the switch's
  higher-priority `rest` input takes over, as the source's `<source>_on_stale` says:

  | Source | Default | Effect |
  |---|---|---|
  | `leader` | `rest` | go to the rest pose through the bridge's limits; the gripper keeps the last leader value |
  | `ext` | `hold` | stay at the pose measured at the loss |
  | `joystick` | `hold` | stay at the pose measured at the loss |
  | `debug` | `none` | nothing: the switch keeps the last value (right for sliders that publish only when moved) |

  `rest` uses the bridge's configured joints, including wrist yaw with `6dof:=true`. The gripper
  is never moved on purpose.
- The follower follows the source again after `resume_after` seconds of steady messages
  (default 2). Timings, topics and modes are in `config/source_watchdog.yaml`, and
  `follower_config:=<yaml>` overrides them under `/**/source_watchdog_node`.
- A stopped leader, lost network link, unplugged or powered-off arm, or crashed leader stack
  appears as silence. After an unplug or power loss, restart `leader.launch.py`: its hardware
  remains in error even after the arm is back.
- After the first valid message, malformed or non-finite messages do not refresh a source.
- The watchdog never calls `/emergency_stop`. To stop the arm when a node dies, call the
  service from that node (or from your own supervisor).

**Diagnostics:**

- The `source_watchdog_node: teleop` status on `/diagnostics` reports the chosen source, stale
  and e-stop state (read from `emergency_stop_active`); the latched `fallback_active` says
  whether the fallback input is in control.
- The bridge adds its own `joint_trajectory_bridge: adjustments` status. See
  [so_arm_control](../so_arm_control/README.md) for `limit_clamped`, `collision_adjusted` and
  `collision_rejected`.
- `diagnostic_aggregator:=true` starts `diagnostic_aggregator` with
  `config/diagnostic_aggregator.yaml`. It groups the diagnostics under `SO-ARM/Teleop` on
  `/diagnostics_agg`. The ROS package `diagnostic_aggregator` (`ros-lyrical-diagnostic-aggregator`,
  in this workspace's pixi environment) must be installed. The arm runs without it.
- `/diagnostics` is global: with several arms, start one aggregator and set a different
  `hardware_id` for each arm (the namespace is used by default).

## Wrist camera

SO101 only, and only with `wrist_camera_urdf:=true` (the URDF mount must exist for the driver to have somewhere physical to point at). `opencv_camera_node` publishes `image_raw` (and a compressed stream) in the `wrist_camera_optical_frame` published by `robot_state_publisher`. `wrist_camera_calibration.yaml` is a placeholder derived from the camera's FOV, not a real calibration — replace it with `camera_info_url:=<path>` once you've calibrated your unit.

## Droop compensator calibration

**Run this first on a new SO101, before you use the arm for anything else, so that you can update your `droop_compensator.yaml`.** The shipped values were fitted on one arm. Calibrate when the arm is fully set up:

- servo calibration and motor IDs are done, and the serial port is set in `urdf_config.yaml` (or passed as `serial_port:=`);
- the gripper, the optional 6-DoF wrist or parallel gripper, the wrist camera and any payload are mounted as you will use them, because the fit measures the weight it sees. Keep `wrist_camera_urdf` as it is on the arm;
- the servo power supply is on and steady, and nothing is in the way of the `rest` to `ready` sweep.

Run it again after you change the mechanics or the payload (a different gripper, camera or wrist). It does not work on mock hardware, which has no droop.

`droop_calibration.launch.py` starts the MoveIt stack and `so_arm_control`'s `droop_calibration_node`, which fits the droop compensator to your arm, writes the result into its config and verifies it:

```bash
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4
ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4 apply:=false   # measure and fit only
```

It moves the arm. The procedure, every argument and the caveats are in [`so_arm_control`](../so_arm_control/README.md#automated-fitting).

## Tests

```bash
cd so_arm_bringup/test
for f in test_*.py; do pytest "$f" -q; done      # one file at a time, as CI does (the camera tests pull in cv2's numpy)
```

The `launch_testing` tests start the real stack on the mock STS hardware (`use_mock:=true`) and need `pytest<8` (see `requirements-dev.txt`). The MoveIt one is skipped without MoveIt.

`test_six_dof_launch.py` exercises both normal and 6DOF SO101 in teleop and MoveIt
modes, including motor IDs, controller selection, wrist motion and namespaced
emergency-stop services. With the native MuJoCo ROS packages
installed, run the full 12-case matrix headlessly using
`PYTHONPATH=../../so_arm_control/test:$PYTHONPATH SO_ARM_TEST_MUJOCO=1 launch_test test_six_dof_launch.py` from the test directory.
It uses mock or simulated hardware only. The known MoveIt shutdown segfault is
reported as a skipped process-exit check; motion checks still run.

### Repository-wide style checks and CI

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

CI (`.github/workflows/ci.yml`) runs `ruff` and then every package's tests inside the `ros:lyrical` container. Besides unit and config tests, `launch_testing` integration tests bring up the real stack on the mock STS hardware (`use_mock:=true`): the control stack in each [controller mode](../so_arm_control/README.md#controller-modes), the composed `teleop.launch.py` with and without a `namespace`, `follower.launch.py`, the SO100 as well as the SO101, and `so_arm_moveit` end to end.

## Design

`teleop.launch.py` includes `follower.launch.py` (with `teleop:=true autonomous:=false debug:=false use_leader:=false`) and `so_arm_control`'s `teleop.launch.py`. The follower includes `wrist_camera.launch.py` (real hardware, `wrist_camera:=true`, `wrist_camera_urdf:=true`, and mock mode disabled). `follower.launch.py` starts `control.launch.py` directly in the `moveit` mode and `so_arm_moveit`'s `move_group.launch.py` alongside it; each controller manager sequences its own spawners, and MoveIt waits for the action servers.

- The teleop nodes (`joint_state_switch_node`, `teleop_manager_node`, `bool_toggle_node`,
  `source_watchdog_node` and `joy_teleop`) always start.
- `teleop_manager_node` starts tracking according to the `teleop` argument once the
  control stack is up.

Teach-and-repeat records the realized joint states rather than the commanded targets, so a replay reproduces what the arm actually did.

**Tests.** Unit and config tests cover the bag recorder/player round trip, the camera node's graceful no-device handling, and that every launch file's arguments (including `namespace`) and yaml configs are consistent. The integration tests cover the composed teleop stack (the follower in teleop mode, the teleop nodes and the IK output on `joint_commands_ext`), `follower.launch.py` (stack in `moveit` mode, `move_group` serving `/move_action`, no teleop nodes), and a `namespace:=arm1` teleop launch that checks nodes sit under `/arm1` exactly once, controllers and joint states are there, and every TF frame carries the `arm1/` prefix.

For the expanded launch audit, set `SO_ARM_TEST_MATRIX=full` when running
`test_six_dof_launch.py`. It covers SO100, normal SO101 and 6DOF SO101; teleop and MoveIt;
both MoveIt IK solvers; camera-model variants; and native flat/arena scenes.
`SO_ARM_TEST_MUJOCO=1` enables native simulation cases. Nodes' clock parameters, idle
startup, Cartesian teleop and gripper motion, planned execution and e-stop
service recovery are checked. Real serial devices, physical cameras and RViz stay disabled.
Native camera cases require the upstream CameraPlugin; a bridge built without it cannot
validate those combinations. These checks complement the longer package-specific planning,
collision, cancellation and record/replay tests.

# SO-ARM Bringup

Top-level orchestration for the SO-ARM100 family. The workflow is three launches, each from any computer on the same Zenoh network (they can all be one computer): `follower.launch.py` starts control, MoveIt, the camera, `joy_teleop` and the target marker for a single arm; `leader.launch.py` starts a read-only leader arm; `teleop.launch.py` starts the joystick IK, which publishes `joint_commands_ext`. `viz.launch.py` opens RViz and Foxglove for the follower. The follower starts in MoveIt mode; `moveit:=false` hands the arm to the leader, or to `joint_commands_ext` with `use_leader:=false` (see [Who commands the follower](#who-commands-the-follower-teleop)). An external autonomous node can publish on `joint_commands_ext` instead of `teleop.launch.py`. This package also holds the wrist camera driver and record/replay nodes — neither controls nor calibrates the robot, so they live here, not in `so_arm_control`.

```mermaid
flowchart TB
    T["teleop.launch.py"]
    F["follower.launch.py"]
    V["viz.launch.py"]

    T -->|"joint_commands_ext"| F
    T --> T2["Teleop IK<br/>joystick, moves the target"]

    F --> F1["Control<br/>ros2_control, droop compensator"]
    F -->|"in control when moveit:=true"| F2["MoveIt<br/>move_group"]
    F -->|"in control when moveit:=false"| F3["Teleop<br/>switch, bridge, e-stop<br/>source: use_leader:=true or false"]
    F -->|"wrist_camera:=true"| F4["Wrist camera<br/>SO101, real hardware"]
    L["leader.launch.py<br/>started separately"] -.->|"/leader/joint_states"| F

    V -->|"rviz:=true"| V1["RViz<br/>MotionPlanning panel"]
    V -->|"foxglove:=true"| V2["Foxglove<br/>foxglove_bridge"]
```

## Contents

| Path | Purpose |
|------|---------|
| `launch/teleop.launch.py` | The joystick IK for a running follower: starts only `teleop_ik_node`, which turns the stick twist from `joy_teleop` into joint positions on `joint_commands_ext`. An external autonomous node can publish there instead |
| `launch/follower.launch.py` | Single-arm bringup: control + `so_arm_moveit`'s `move_group`, the wrist camera, and the teleop path that lets a leader arm or your own node drive the arm instead of MoveIt (`moveit`, `use_leader`) |
| `launch/viz.launch.py` | RViz with the MoveIt MotionPlanning panel and `foxglove_bridge`, for a running follower (`rviz:=false` / `foxglove:=false` leave one out) |
| `launch/leader.launch.py` | A read-only leader arm under `/leader` (torque off, moved by hand). Always started separately; `follower.launch.py` follows it while `use_leader` is on |
| `launch/record_replay.launch.py` | `record_replay_node` alone: record episodes into a dataset and replay them |
| `launch/wrist_camera.launch.py` | The wrist camera driver alone |
| `launch/droop_calibration.launch.py` | The MoveIt stack plus `so_arm_control`'s `droop_calibration_node`: fits, writes and verifies the droop compensator for your arm, then shuts down |
| `config/record_replay.yaml` | Datasets directory, fps, the source profiles (which topic is the action), cameras, extra topics, replay timing |
| `config/follower.yaml` | Teleop inputs' speed caps, the external input's topic, and the teleop manager's service timeout |
| `config/joy_teleop.yaml` | The `joy_node` settings and the `joy_teleop` button and stick mapping (Steam Deck) |
| `config/teleop.yaml` | `teleop_ik_node`'s settings for `teleop.launch.py` |
| `config/target_visualizer.yaml` | The target marker's size, frames and the colour of each mode |
| `config/leader_watchdog.yaml` | When a silent input (the leader or your own node) counts as lost, how long it must publish before the follower follows it again, and what to do when your own node goes silent (`ext_on_stale`) |
| `config/diagnostic_aggregator.yaml` | Groups the teleop diagnostics under `SO-ARM/Teleop` for `diagnostic_aggregator` (`diagnostic_aggregator:=true`) |
| `config/wrist_camera.yaml`, `wrist_camera_calibration.yaml` | Camera device settings and a placeholder (FOV-derived, not measured) calibration |
| `so_arm_bringup/record_replay_node.py` | Records sessions of episodes (one mcap each, plus a manifest) and replays an episode on `joint_commands_ext` |
| `so_arm_bringup/teleop_manager_node.py` | The `moveit` service: swaps between MoveIt's controllers and `so_arm_controller`; on an e-stop it also stops the commands (see "E-stop") |
| `so_arm_bringup/target_visualizer_node.py` | The `ik_target_marker` sphere: at the IK target while `teleop_ik_node` runs, else on the end effector; coloured by mode |
| `so_arm_bringup/leader_watchdog_node.py` | Guards the teleop input: rest pose while the tracked leader is silent; hold or rest while your own node is silent; teleop diagnostics |
| `so_arm_bringup/opencv_camera_node.py` | Generic OpenCV camera driver; this repo's one deployment is the wrist camera |
| `recordings/` | Default datasets directory of `record_replay_node` |

## Requirements

The other SO-ARM packages (`colcon build --packages-up-to so_arm_bringup` brings in `so_arm_control`, `so_arm_description` and `sts_hardware_interface`), plus `rosbag2` with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`) for record/replay, `cv_bridge` + `python3-opencv` for the wrist camera, and `diagnostic_aggregator` (`ros-lyrical-diagnostic-aggregator`) for `diagnostic_aggregator:=true`. See `so_arm_control`'s [Requirements](../so_arm_control/README.md#requirements) for the IK/collision-checking dependencies.

## Running

```bash
ros2 launch so_arm_bringup follower.launch.py                                 # MoveIt, real hardware (moveit:=false hands the arm to a leader or your node)
ros2 launch so_arm_bringup follower.launch.py use_mock:=true                  # no hardware, simulated motors
ros2 launch so_arm_bringup follower.launch.py ros2_control_hardware_type:=mujoco  # MuJoCo (add mujoco_arena:=true for cubes and a tray)
ros2 launch so_arm_bringup follower.launch.py model:=so100 wrist_camera:=false   # so100, no camera
ros2 launch so_arm_bringup teleop.launch.py                                    # the joystick IK, publishing joint_commands_ext (MuJoCo: add use_sim_time:=true)
ros2 launch so_arm_bringup follower.launch.py moveit:=false use_leader:=false  # your own node on joint_commands_ext writes
ros2 launch so_arm_bringup leader.launch.py serial_port:=COM5                  # the leader arm (this computer or another one)
ros2 launch so_arm_bringup follower.launch.py moveit:=false                  # the leader arm drives the follower
ros2 launch so_arm_bringup viz.launch.py                                       # RViz (MotionPlanning panel) + Foxglove for a running follower
ros2 launch so_arm_bringup follower.launch.py follower_config:=/path/my.yaml   # your own teleop parameters
ros2 launch so_arm_bringup record_replay.launch.py                             # record/replay alone
ros2 launch so_arm_bringup wrist_camera.launch.py                              # wrist camera alone
```

No wrist camera fitted? Leave `wrist_camera` at its `true` default — the driver detects the missing camera, logs a warning, and exits cleanly instead of crashing; set `wrist_camera:=false` to skip it entirely.

One stack per serial port: the driver takes an exclusive lock on the port. If another process holds it (a stack you forgot to stop, an orphan `ros2_control_node`), the follower stops at start-up with `Serial port not available: <port> is in use by another process`. Stop that process and start again. A tool that does not take the lock (a serial terminal, STSLab) can still open the port, so close it before you start the stack.

### Optional SO101 six-DOF wrist

Add `6dof:=true` to `follower.launch.py` and `teleop.launch.py`. The flag defaults to false and
is supported only for SO101. Bringup passes it to control, MoveIt and teleop IK. The leader's joint
list is the five-joint arm, so do not use the leader as the source with `6dof:=true`; your own
node's commands work with it.

```bash
ros2 launch so_arm_bringup follower.launch.py 6dof:=true use_mock:=true wrist_camera:=false
ros2 launch so_arm_bringup follower.launch.py 6dof:=true use_mock:=true wrist_camera:=false
```

`pgripper:=true` (SO101 only) selects the ElRobot parallel gripper in `follower.launch.py`, `teleop.launch.py` and `viz.launch.py`. It works with mock and MuJoCo hardware. On real hardware it is refused unless you add `allow_unverified_hardware:=true`, because its range is not calibrated. The follower refuses it with a leader arm. In teleop the gripper input is mapped across the pinion range, and `gripper_open_fraction` (default 0.5) sets where the gripper rests open. See [`so_arm_description`](../so_arm_description/README.md#optional-so101-parallel-gripper).

Standalone `record_replay.launch.py` also accepts `model` and `6dof`; use values that
match the arm. Replay requires the complete configured joint set, so a five-DOF
recording does not implicitly supply a command for the new yaw servo.

### Launch arguments

`follower.launch.py` shares `model`, `serial_port`, `use_mock`, `use_sim_time`, `ros2_control_hardware_type`, `mujoco_headless`, `mujoco_arena`, `namespace` and `frame_prefix` with `so_arm_control control.launch.py` — see its [Launch arguments](../so_arm_control/README.md#launch-arguments). `teleop.launch.py` takes only `model`, `6dof`, `pgripper`, `frame_prefix`, `namespace` and `use_sim_time` (set it to `true` for MuJoCo), which must match what the follower was given. `follower.launch.py` also takes `wrist_camera` (default `true`: launch `wrist_camera_node`, real hardware only; forced off when `wrist_camera_urdf` is `false`) and `wrist_camera_urdf` (default `true`; SO101 only: `false` omits the wrist camera mount/links/joints from `robot_description`, which also disables the camera node — no mount means no camera to talk to).

`record_replay.launch.py` takes `model`, `6dof`, `namespace`, `use_sim_time`, `source` (`leader`, `ext` or `moveit`: which stream is the action), `dataset` (open a session on it at start-up), `datasets_dir`, `fps` and `episode_time_s` (end every episode after this many seconds; `0` = until `episode/end`); empty values use the yaml defaults.

`follower.launch.py` adds:

| Argument | Default | Meaning |
|----------|---------|---------|
| `kinematics_solver` | `pick_ik` | `pick_ik`, or `kdl` as the fallback |
| `moveit` | `true` | `true` starts with MoveIt in control; `false` starts with `so_arm_controller` writing the joint positions. The `moveit` service changes it while running |
| `use_leader` | `true` | Teleop source at start-up: the leader (start `leader.launch.py` separately; the arm goes to the rest pose while it is not running) or, when `false`, your node on `joint_commands_ext`. The `use_leader` service changes it while teleop is on |
| `joy` | `false` | `true` also starts `joy_node` (the controller driver, with the deadzone and autorepeat in `config/joy_teleop.yaml`) on this computer. Otherwise run `ros2 run joy joy_node` where the controller is plugged in |
| `joy_teleop_config` | `""` | Path of a parameters YAML for `joy_teleop` and `joy_node`, loaded after `config/joy_teleop.yaml` (the Steam Deck mapping): another controller, other buttons |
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

`follower.launch.py` starts the control stack in the `moveit` [controller mode](../so_arm_control/README.md#controller-modes) and `so_arm_moveit`'s `move_group.launch.py` alongside it, plus the wrist camera, `joy_teleop` and the target marker. Switching between MoveIt, the leader and your own node does not need a relaunch (see below). The joystick IK (`teleop.launch.py`) is an external client of the follower: start it from any computer on the network, or leave it out and publish `joint_commands_ext` from your own node.

`6dof` and `wrist_camera_urdf` reach both the control stack and MoveIt's planning model, so they can't disagree. It needs MoveIt installed; `so_arm_bringup` doesn't depend on it. See [`so_arm_moveit`](../so_arm_moveit/README.md) for what to do once it is up.

### Namespacing

`namespace:=arm1` on `follower.launch.py` puts control, MoveIt, the switches, the joystick, the target marker and the wrist camera all under `/arm1`, with TF frames prefixed `arm1/` (set `frame_prefix` to override that). `record_replay.launch.py` and `wrist_camera.launch.py` take `namespace` too, for launching them on their own. The leader always sits under `/leader` (frames `leader/`), whatever `namespace` the follower gets.

```bash
ros2 launch so_arm_bringup follower.launch.py namespace:=arm1 use_mock:=true
ros2 launch so_arm_bringup teleop.launch.py namespace:=arm1       # the joystick IK for that arm
```

## Configuration

| File | What it sets |
|------|--------------|
| `config/record_replay.yaml` | Datasets directory (`recordings/`), fps, the `leader`, `ext` and `moveit` source profiles, joint names, camera and extra topics, replay timing |
| `config/wrist_camera.yaml` | Device index/path, resolution, framerate, compressed-stream settings |
| `config/wrist_camera_calibration.yaml` | Placeholder camera intrinsics (FOV-derived, not measured) — pass a real one with `camera_info_url` once you have it |

The rest of the system is configured in the packages that own it — see `so_arm_control`'s [Configuration](../so_arm_control/README.md#configuration).

## Record and replay

`record_replay_node` records demonstrations as a LeRobot-style dataset: one folder per dataset under `recordings/`, one folder per episode with its own mcap bag and an `episode.json` manifest. Start it next to a running follower and leave it running:

```bash
ros2 launch so_arm_bringup record_replay.launch.py              # leader arm as the action (default)
ros2 launch so_arm_bringup record_replay.launch.py source:=ext  # teleop IK or your own node
```

Open a session once, then record as many episodes as you like. Start the leader first: the follower follows it only after 2 s of steady messages, and until then nothing useful is recorded.

```bash
ros2 service call /session/start so_arm_interfaces/srv/StartSession "{dataset: pick_cube}"
ros2 service call /episode/start so_arm_interfaces/srv/StartEpisode "{task: pick up the cube}"
ros2 service call /episode/end so_arm_interfaces/srv/EndEpisode "{outcome: success}"   # success, failure or discarded
ros2 service call /session/stop std_srvs/srv/Trigger
```

The same controls exist as `std_srvs/srv/SetBool` services for buttons (a Foxglove panel, a joystick): the dataset, the task and the replay episode are node parameters, not request fields.

| Parameter | Meaning |
|---|---|
| `dataset` | Dataset name; also used by `/session` and `/replay` (set at launch with `dataset:=`) |
| `task` | Task text of the next episode |
| `replay_episode` | Episode to replay; `-1` = the newest |

| Service (`SetBool`) | `true` | `false` |
|---|---|---|
| `/session` | opens a session on `dataset` | closes it |
| `/episode` | starts an episode with `task` | ends it as success |
| `/episode/accept`, `/episode/fail`, `/episode/discard` | ends the episode as success, failure or discarded | refused |
| `/replay` | replays `dataset` / `replay_episode` | stops the replay |

```bash
ros2 param set /record_replay_node dataset pick_cube
ros2 param set /record_replay_node task "pick up the cube"
ros2 service call /session std_srvs/srv/SetBool "{data: true}"
ros2 service call /episode std_srvs/srv/SetBool "{data: true}"
ros2 service call /episode/accept std_srvs/srv/SetBool "{data: true}"
```

A discarded episode is moved aside (`episode_000003.discarded-<time>`) and its index is used again. Reopening a dataset adds to it; the fps must match. Each episode stores the follower's `joint_states` (the observation), the action stream of the chosen source (`/leader/joint_states` for `leader`), `joint_commands`, the wrist camera's `image_raw/compressed` and `camera_info`, and the follower's status topics, all with receive times. The manifest lists the streams, the cameras, the task, the outcome and the message count of each topic, and names any stream that stayed empty. `recorder_status` (a `DiagnosticStatus`) and the latched `session_active` and `episode_active` topics show the state. Converting an episode to a LeRobot dataset (parquet and mp4) is not part of this package yet.

Replay plays an episode's action stream on `joint_commands_ext`, the follower's external input:

```bash
ros2 service call /replay/start so_arm_interfaces/srv/ReplayEpisode "{dataset: pick_cube, episode: -1}"   # -1 = newest
ros2 service call /replay/stop std_srvs/srv/Trigger
```

The node publishes the first sample for 2.5 s (so the leader watchdog accepts the input), switches the follower to `ext` (`moveit` and `use_leader` off), waits until the arm is at the first sample, plays at the recorded timing and then gives the previous source back. It stops on an e-stop, on `replay/stop` and if the follower stops following the replay input. While it runs, the joystick IK (`teleop_ik_node`) publishes nothing on `joint_commands_ext` (it yields on the latched `replay_active` topic). The follower stack must be running, and an episode cannot be replayed while another is recorded.

## Leader arm

- `leader.launch.py` starts a second, read-only arm. It is always started separately, on this
  computer or another one on the same network; `follower.launch.py` follows it while `use_leader` is on. The
  leader is always real hardware: `use_mock` applies to the follower only.
- The leader's URDF has no `<command_interface>` entries. `sts_hardware_interface` reads the
  joints with torque off, so the leader can be moved by hand.
- The leader runs `robot_state_publisher`, `controller_manager` and `joint_state_broadcaster`
  under `/leader`. It has no motion controllers, `droop_compensator` or
  `joint_trajectory_bridge`, since nothing is commanded.
- The follower can be
  real or mocked; the leader is always real.

## Who commands the follower (teleop)

`follower.launch.py` starts at the rest pose and always runs the teleop path. Who commands the arm
is set by two switches. Each is a `std_srvs/SetBool` service, has a launch argument of the same
name for its start-up value, and reports its state on a latched `<name>_active` topic
(`std_msgs/Bool`). Each also has a `std_srvs/Trigger` toggle, `<name>_toggle`, made by
`bool_toggle_node`, which the joystick buttons and one-click buttons in Foxglove call.

```mermaid
flowchart TB
    M{"moveit"} -->|"true (default)"| P["MoveIt<br/>Plan and Execute in RViz or from your own code"]
    M -->|"false: so_arm_controller writes"| U{"use_leader"}
    U -->|"true (default)"| L["leader<br/>/leader/joint_states"]
    U -->|"false"| E["ext<br/>joint_commands_ext<br/>the joystick IK, your own node"]
```

| Switch (service, launch argument, toggle, topic) | Default | Meaning |
|---|---|---|
| `moveit` (`moveit_toggle`, `moveit_active`) | `true` | `true`: MoveIt plans and executes. `false`: `so_arm_controller` writes the joint positions, from the source below |
| `use_leader` (`use_leader_toggle`, `use_leader_active`) | `true` | With `moveit` false: `true` = the leader arm, `false` = `joint_commands_ext` |

- Both sources stay subscribed, so a switch is immediate and the ramp starts from the measured
  pose. The arm never jumps.
- `use_leader` is refused while MoveIt is in control, so the source cannot change behind your
  back. Teleop resumes with the last selected source.
- A source that has not published, or has stopped, sends the arm to the rest pose (see the
  watchdog sections below). It does not fall back to the other source.
- The latched `moveit_active` topic is the only mode topic. The switch, the watchdog and the
  target visualizer read it with an `invert` parameter.

```bash
ros2 service call /moveit std_srvs/srv/SetBool "{data: false}"     # so_arm_controller writes
ros2 service call /use_leader std_srvs/srv/SetBool "{data: false}" # while in teleop: follow your node instead of the leader
ros2 service call /use_leader_toggle std_srvs/srv/Trigger          # flip leader <-> your node
ros2 service call /moveit std_srvs/srv/SetBool "{data: true}"      # back to MoveIt
```

**Command path:** each source goes through the watchdog's fallback, the speed cap, the joint
limits and the self-collision check before it reaches `so_arm_controller`:

```mermaid
flowchart LR
    M["MoveIt<br/>moveit:=true"] --> C1["MoveIt controllers<br/>arm_trajectory_controller<br/>gripper_controller"]
    L["Leader arm<br/>/leader/joint_states"] -->|"use_leader:=true"| S
    E["joint_commands_ext<br/>the joystick IK, your node"] -->|"use_leader:=false"| S
    W["Watchdog<br/>leader loss / external input stale"] --> S
    S["Teleop<br/>moveit:=false<br/>speed limit, joint limits, self-collision check"] --> C2["so_arm_controller"]
```

The two sources:

- **Leader:** `/leader/joint_states`, from `leader.launch.py`, always started separately (this
  computer or another one on the same Zenoh network). It is the default source. If it is not
  running, the arm goes to the rest pose.
- **`joint_commands_ext`:** publish `sensor_msgs/JointState` names and positions at about
  10-60 Hz. Send any subset of joints; the rest hold their position. The joystick IK
  (`teleop.launch.py`), `record_replay_node`, a visual-servoing or policy node
  and the debug sliders all publish here. Only one should publish at a time. While the IK
  is not the forwarded input, it publishes the measured pose here, so the watchdog counts it as
  alive and the handover starts from where the arm is.

- **Switching modes:**
  - Starting teleop (`moveit` false) stops MoveIt's controllers and starts `so_arm_controller`;
    returning to MoveIt reverses this, since the controllers claim the same joints.
  - Starting teleop is refused while the e-stop is active or MoveIt is executing a trajectory.
  - While the e-stop has the controllers switched off, every switch is refused until you release it (see "E-stop").
  - A controller switch that the controller manager does not finish in time (5 s, the
    `teleop_manager_node` parameter `service_timeout`) is refused with a message. The node keeps
    running and you can try again.
- **Teleop command path:**
  - `joint_state_switch_node` ramps from the measured pose and freezes while the e-stop is on.
    The leader and external inputs are each capped at 1.5 rad/s per joint by default, on top of
    joint limits. `leader.max_velocity` and `ext.max_velocity` apply throughout teleop, not
    just during handovers. These caps limit the command ramp, not the arm's physical speed.
  - `joint_trajectory_bridge` applies joint limits and, when available, model-based
    self-collision checks. These do not cover the environment or replace independent physical
    safeguards.

| Name (relative to the follower's namespace) | Type | Use |
|---|---|---|
| `moveit` | `std_srvs/SetBool` | `true` returns control to MoveIt, `false` hands the arm to the teleop source |
| `moveit_active` | `std_msgs/Bool`, latched | Whether MoveIt is in control (true) or `so_arm_controller` is (false) |
| `use_leader` | `std_srvs/SetBool` | `true` follows the leader, `false` your node. Refused while MoveIt is in control; `use_leader_active` is its latched state |
| `active_joint_input` | `std_msgs/String`, latched | The input the switch forwards: `leader`, `ext` or `rest`, or `none` while MoveIt is in control |
| `moveit_toggle`, `use_leader_toggle`, `emergency_stop_toggle` | `std_srvs/Trigger` | Flip the switch, for the joystick and one-click buttons |
| `joint_commands_ext` | `sensor_msgs/JointState` | Your joint position commands (names + positions, any subset) |
| `/diagnostics` (absolute) | `diagnostic_msgs/DiagnosticArray` | Status `leader_watchdog_node: teleop`: the source and stale/e-stop state. `hardware_id` is the namespace, else the model |
| `fallback_active` | `std_msgs/Bool`, latched | Whether the stale-input fallback controls the switch |
| `joint_states` | `sensor_msgs/JointState` | The measured state |
| `robot_description` | `std_msgs/String`, transient-local | The URDF of the running model |
| `emergency_stop` | `std_srvs/SetBool` | The hardware e-stop (`emergency_stop_toggle` is a `Trigger` that flips it); `emergency_stop_active` is the latched `Bool` status |

- `moveit`, `use_leader` and `emergency_stop` also publish every call and its result as service
  introspection events (`std_srvs/SetBool_Event`, transient-local, so a client that connects late
  gets the last call) on `moveit/service_event`, `use_leader/service_event` and
  `emergency_stop/service_event`. A client that follows a switch through its events, such as a
  Foxglove button, can read these and needs no `include_hidden:=true` on the `foxglove_bridge`:
  ROS names the topics `<service>/_service_event`, and the launch files remap them to a name
  without the underscore. The remap is in `follower.launch.py` and in `control.launch.py` (for the
  e-stop, which the hardware interface serves). If you start one of these nodes yourself, add
  `-r moveit/_service_event:=moveit/service_event` (the same for `use_leader`), or read the hidden
  name. The latched `<name>_active` topics report the same state.
- Read the measured state from `joint_states` and the URDF from `robot_description`. The URDF
  provides the joint names for pinocchio and works with each model and `6dof:=true`.
- Dataset recording can use `joint_states` for observations, `/leader/joint_states` or
  `joint_commands` for actions, and `moveit_active`.

**Joystick (`joy_teleop`, always running):** `follower.launch.py` starts `joy_teleop` in every
mode, with `config/joy_teleop.yaml`. The sticks publish `target_teleop` and `gripper_teleop` for the
joystick IK (hold L1, the deadman button, while you move them); the buttons call the Trigger
toggles, so the joystick switches modes and sources: B = e-stop, Y = `moveit_toggle`,
A = `use_leader_toggle`. The `joy` node itself starts with
`joy:=true`; otherwise run `ros2 run joy joy_node` on the machine with the controller plugged in
(for example a Steam Deck), with `config/joy_teleop.yaml` as its parameter file. The button numbers
are for a Steam Deck used as a generic joystick; check them with `ros2 topic echo /joy` and change
them in the file, or pass your own file as `joy_teleop_config:=<yaml>` for another controller. A held
button fires once, on the press. The sticks need `joy_node` to repeat its state (`autorepeat_rate`
above 0, set to 20 Hz in the file): the IK target moves by twist times the time between messages.

`follower_config:=<yaml>` passes your own parameter file for the switch node, the teleop manager and the leader watchdog; it is loaded after `config/follower.yaml` and `config/leader_watchdog.yaml`, so it only needs the keys it changes, for example:

```yaml
/**/joint_state_switch_node:
  ros__parameters:
    ext.max_velocity: 0.0          # no additional cap on your node's commands
    leader.max_velocity: 0.0       # no additional cap on leader commands
    ext.topic: my_joint_targets    # where your node publishes
/**/leader_watchdog_node:
  ros__parameters:
    ext_topic: my_joint_targets    # watch the same input
```

- `move_group` keeps running while teleop is on, but cannot execute until `moveit` is true.
- The follower can be real or mocked (`use_mock:=true`); the leader is always real.
  The joystick IK (`teleop.launch.py`) publishes `joint_commands_ext`: use `use_leader:=false`.

**Target marker:** `target_visualizer_node` always runs and publishes the sphere `ik_target_marker`
(RViz's `Target` display and Foxglove show it). It sits at the joystick IK's target while
`teleop.launch.py` runs, and on the end effector otherwise. Its colour shows the mode
(`config/target_visualizer.yaml`): orange = MoveIt, yellow = teleop with the leader, cyan =
teleop with `ext`, red = e-stop.

**E-stop:**

- `/emergency_stop` (`SetBool`) works in every mode. The launch also provides
  `/emergency_stop_toggle` (`Trigger`) to flip it. On the real arm it turns the torque off, so
  the arm goes limp: support it.
- The e-stop also stops the commands, so that nothing resumes at the release. A MoveIt move that
  is running is stopped and its goal is cancelled, the running controllers are switched off, the
  switch freezes, the bridge drops commands, and every mode switch is refused.
- On the release the controllers are switched on again and start from the present pose. The
  driver holds each joint at its present position until the command is within about 2° of it, so
  the arm does not jump, also when it sagged or you moved it by hand.
- If a controller stays inactive after the release (`ros2 control list_controllers`; the
  `teleop_manager_node` log says "would not switch on"), press and release the e-stop again.
- The mock arm has no torque and no servo goal, so there is no jump to prevent, but the
  controllers are still switched off and on.

**Start-up:**

- The follower starts at the rest pose (`urdf_config.yaml`'s start pose), with MoveIt in control
  by default.
- With `moveit:=false` and the leader chosen (the default), it follows the leader as soon as the
  leader publishes. The move from rest goes through the leader speed cap and the bridge's joint
  limits and self-collision check. If there is no leader, the arm goes to the rest pose.

**If the leader stops:**

- While teleop is on and the leader is the source, `leader_watchdog_node` watches
  `/leader/joint_states`; it does not watch the leader while MoveIt is in control.
- After `timeout` seconds of silence (default 1), it sets `fallback_active` and the switch's
  higher-priority `rest` input takes over:
  - The arm returns to rest through the bridge's collision and joint limits, as fast as the
    servos. The gripper command stays unchanged.
  - The watchdog uses the bridge's configured joints for rest, including wrist yaw with
    `6dof:=true`.
- The follower follows again after `resume_after` seconds of steady messages (default 2).
  Both timings and topic names are in `config/leader_watchdog.yaml`.
- A leader that never published counts as lost after `timeout` seconds: the arm goes to the
  rest pose.
- A stopped leader, lost network link, unplugged or powered-off arm, or crashed leader stack
  appears as silence. After an unplug or power loss, restart `leader.launch.py`: its hardware
  remains in error even after the arm is back.

**If your own node stops:**

- While your node is the source (`use_leader` off), the watchdog monitors
  `joint_commands_ext`. After the first valid command, malformed or non-finite messages do not
  refresh it.
- After `timeout` seconds of silence (default 1, the same as for the leader), `ext_on_stale`
  selects:
  - `rest` (default): go to rest.
  - `hold`: hold the measured pose at loss.
  - `none`: do nothing.
- `hold` and `rest` end after `resume_after` seconds of steady messages (default 2).
  The guard does not intentionally move the gripper. If no gripper position is available, the
  fallback omits it; the bridge uses feedback or waits for it.
- Set these parameters in `follower_config:=<yaml>` under `/**/leader_watchdog_node`.
- The watchdog never calls `/emergency_stop`. To stop the arm when your node dies, call the
  service from your node (or from your own supervisor).

**Diagnostics:**

- The `leader_watchdog_node: teleop` status on `/diagnostics` reports the source, stale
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

SO101 only, and only with `wrist_camera_urdf:=true` (the URDF mount must exist for the driver to have somewhere physical to point at). `opencv_camera_node` publishes `image_raw` and `image_raw/compressed` (`publish_raw: false` in `wrist_camera.yaml` turns the raw one off) in the `wrist_camera_optical_frame` published by `robot_state_publisher`. `wrist_camera_calibration.yaml` is a placeholder derived from the camera's FOV, not a real calibration — replace it with `camera_info_url:=<path>` once you've calibrated your unit.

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
installed, run the full matrix of mock and MuJoCo cases headlessly using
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

CI (`.github/workflows/ci.yml`) runs `ruff` and then every package's tests inside the `ros:lyrical` container. Besides unit and config tests, `launch_testing` integration tests bring up the real stack on the mock STS hardware (`use_mock:=true`): the control stack in each [controller mode](../so_arm_control/README.md#controller-modes), `follower.launch.py` with `teleop.launch.py` (with and without a `namespace`), the follower's sources (no leader or no `joint_commands_ext` means rest), and `so_arm_moveit` end to end. The tests run as four parallel jobs, each in its own container: `unit` (every test file that is not a launch test) and the `*_launch.py` files of `so_arm_control`, `so_arm_bringup` and `so_arm_moveit`. Keep logic in unit tests; a launch test takes 10 to 60 seconds.

## Design

`follower.launch.py` includes `wrist_camera.launch.py` (real hardware, `wrist_camera:=true`, `wrist_camera_urdf:=true`, and mock mode disabled). `follower.launch.py` starts `control.launch.py` directly in the `moveit` mode and `so_arm_moveit`'s `move_group.launch.py` alongside it; each controller manager sequences its own spawners, and MoveIt waits for the action servers.

- The teleop nodes (`joint_state_switch_node`, `teleop_manager_node`, `bool_toggle_node`
  `leader_watchdog_node` and `joy_teleop`) always start.
- `teleop_manager_node` starts teleop when `moveit:=false`, once the
  control stack is up.
- **E-stop and the controllers.** `teleop_manager_node` watches the latched `emergency_stop_active`
  status (parameter `estop_status_topic`). On a new e-stop it publishes `stop` on
  `trajectory_execution_event` (parameter `moveit_event_topic`; MoveIt ends its execution), sends an
  empty cancel request to every service in `cancel_goal_services` (default
  `arm_trajectory_controller/follow_joint_trajectory/_action/cancel_goal`), and switches the running
  controller set off with a best-effort switch. It remembers that set even when the switch timed out,
  because switching an active controller on again is harmless. On the release it switches the same
  set on again, up to 3 tries 1 s apart; after that it logs an error and the controllers stay off until
  the next press and release. While the set is off, `TeleopState.check` refuses every mode switch.
  The controllers are restarted because a trajectory controller keeps its old trajectory during the
  stop and would pull the arm toward it at the release. The driver covers the servo side: it resets the
  servo goal to the present position before the torque comes back (see the design document of
  `sts_hardware_interface`).

**Tests.** Unit and config tests cover the dataset store and episode manifests, the recorder's sessions and episodes with real mcap files, the replay run,  the camera node's graceful no-device handling, and that every launch file's arguments (including `namespace`) and yaml configs are consistent. The integration tests cover the composed teleop stack (the follower in teleop mode, the teleop nodes and the IK output on `joint_commands_ext`), `follower.launch.py` (stack in `moveit` mode, `move_group` serving `/move_action`, no teleop nodes), and a `namespace:=arm1` teleop launch that checks nodes sit under `/arm1` exactly once, controllers and joint states are there, and every TF frame carries the `arm1/` prefix.

For the expanded launch audit, set `SO_ARM_TEST_MATRIX=full` when running
`test_six_dof_launch.py`. It covers SO100, normal SO101 and 6DOF SO101; teleop and MoveIt;
both MoveIt IK solvers; camera-model variants; and native flat/arena scenes.
`SO_ARM_TEST_MUJOCO=1` enables native simulation cases. Nodes' clock parameters, idle
startup, Cartesian teleop and gripper motion, planned execution and e-stop
service recovery are checked. Real serial devices, physical cameras and RViz stay disabled.
Native camera cases require the upstream CameraPlugin; a bridge built without it cannot
validate those combinations. These checks complement the longer package-specific planning,
collision, cancellation and record/replay tests.

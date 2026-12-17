# SO-ARM Bringup

Top-level orchestration for the SO-ARM100 family. `teleop.launch.py` starts control, joystick/GUI teleop, teach-and-repeat record/replay and the optional wrist camera for a single arm; `follower.launch.py` starts control, MoveIt and the camera for a single arm, and `viz.launch.py` opens RViz and Foxglove for it; that arm can also be driven by a read-only leader arm or by your own node (see [Who commands the follower](#who-commands-the-follower-tracking)). The two are separate: teleop has no leader option. This package also holds the wrist camera driver and record/replay nodes — neither controls nor calibrates the robot, so they live here instead of `so_arm_control`.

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

## Contents

| Path | Purpose |
|------|---------|
| `launch/teleop.launch.py` | Single-arm teleop bringup: composes `so_arm_control`'s control + teleop with record/replay and the wrist camera |
| `launch/follower.launch.py` | Single-arm bringup: control + `so_arm_moveit`'s `move_group`, the wrist camera, and the tracking path that lets a leader arm or your own node drive the arm instead of MoveIt (`tracking`, `use_leader`) |
| `launch/viz.launch.py` | RViz with the MoveIt MotionPlanning panel and `foxglove_bridge`, for a running follower (`rviz:=false` / `foxglove:=false` leave one out) |
| `launch/leader.launch.py` | A read-only leader arm under `/leader` (torque off, moved by hand); `follower.launch.py leader:=local` starts it for you |
| `launch/record_replay.launch.py` | `record_replay_node` alone |
| `launch/wrist_camera.launch.py` | The wrist camera driver alone |
| `launch/droop_calibration.launch.py` | The MoveIt stack plus `so_arm_control`'s `droop_calibration_node`: fits, writes and verifies the droop compensator for your arm, then shuts down |
| `config/record_replay.yaml` | Recordings directory, topics, replay loop count |
| `config/tracking.yaml` | Tracking inputs' speed caps, the external input's topic, and the tracking manager's service timeout |
| `config/leader_watchdog.yaml` | When a silent input (the leader or your own node) counts as lost, how long it must publish before the follower follows it again, and what to do when your own node goes silent (`ext_on_stale`) |
| `config/diagnostic_aggregator.yaml` | Groups the tracking diagnostics under `SO-ARM/Tracking` for `diagnostic_aggregator` (`diagnostic_aggregator:=true`) |
| `config/wrist_camera.yaml`, `wrist_camera_calibration.yaml` | Camera device settings and a placeholder (FOV-derived, not measured) calibration |
| `so_arm_bringup/record_replay_node.py` | Records `/joint_states` + `/state_interfaces_broadcaster/{names,values}` + `/tf` to mcap; replays the latest as joint commands |
| `so_arm_bringup/tracking_manager_node.py` | The `tracking` service: swaps between MoveIt's controllers and the tracking controller |
| `so_arm_bringup/leader_watchdog_node.py` | Guards the tracking input: rest pose while the tracked leader is silent; hold or rest while your own node is silent; tracking diagnostics |
| `so_arm_bringup/opencv_camera_node.py` | Generic OpenCV camera driver; this repo's one deployment is the wrist camera |
| `recordings/` | Where `record_replay_node` writes and reads mcap bags |

## Requirements

The other SO-ARM packages (`colcon build --packages-up-to so_arm_bringup` brings in `so_arm_control`, `so_arm_description` and `sts_hardware_interface`), plus `rosbag2` with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`) for record/replay, `cv_bridge` + `python3-opencv` for the wrist camera, and `diagnostic_aggregator` (`ros-lyrical-diagnostic-aggregator`) for `diagnostic_aggregator:=true`. See `so_arm_control`'s [Requirements](../so_arm_control/README.md#requirements) for the IK/collision-checking dependencies.

## Running

```bash
ros2 launch so_arm_bringup teleop.launch.py                                    # joystick/GUI IK teleop + record/replay, real hardware
ros2 launch so_arm_bringup teleop.launch.py model:=so100 wrist_camera:=false   # so100, no camera
ros2 launch so_arm_bringup teleop.launch.py use_mock:=true                     # no hardware, simulated motors
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco # MuJoCo
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true  # + cubes/tray
ros2 launch so_arm_bringup follower.launch.py                                 # MoveIt, real hardware (tracking:=true hands the arm to a leader or your node)
ros2 launch so_arm_bringup follower.launch.py tracking:=true use_leader:=false  # tracking your own node on joint_commands_ext
ros2 launch so_arm_bringup follower.launch.py leader:=local leader_serial_port:=COM5 tracking:=true   # a leader arm on COM5 drives the follower
ros2 launch so_arm_bringup follower.launch.py leader:=remote tracking:=true     # the leader runs elsewhere (leader.launch.py)
ros2 launch so_arm_bringup viz.launch.py                                       # RViz (MotionPlanning panel) + Foxglove for a running follower
ros2 launch so_arm_bringup leader.launch.py serial_port:=COM5                  # ... the leader arm's own launch
ros2 launch so_arm_bringup follower.launch.py tracking_config:=/path/my.yaml   # your own tracking parameters
ros2 launch so_arm_bringup record_replay.launch.py                             # record/replay alone
ros2 launch so_arm_bringup wrist_camera.launch.py                              # wrist camera alone
```

No wrist camera fitted? Leave `wrist_camera` at its `true` default — the driver detects the missing camera, logs a warning, and exits cleanly instead of crashing; set `wrist_camera:=false` to skip it entirely.

### Optional SO101 six-DOF wrist

Add `6dof:=true` to `teleop.launch.py` or `follower.launch.py`. The flag defaults to false and
is supported only for SO101. Bringup passes it to control, teleop IK and record/replay, or to
control and MoveIt. `follower.launch.py` refuses it together with a leader arm (`leader:=local|remote`):
the leader's joint list is the five-joint arm. Tracking your own node's commands works with `6dof:=true`.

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
| `tracking` | `false` | `false` starts with MoveIt in control; `true` starts with the arm tracking joint positions. The `tracking` service changes it while running |
| `use_leader` | `true` | Tracking source at start-up: the leader (with `leader:=local\|remote`; ignored without one) or, when `false`, your node on `joint_commands_ext`. The `use_leader` service changes it while tracking |
| `leader` | `false` | `local` also starts `leader.launch.py`; `remote` expects it to be started separately, on this computer or another one on the same network — see [Leader arm](#leader-arm) |
| `skills` | `false` | Start the skill server (pick, place, move_to_pose, gripper) — see [Skill server](#skill-server) |
| `tracking_config` | `""` | Path of a parameters YAML for the tracking stack (the external input, the tracking manager, the leader watchdog), loaded after the shipped defaults — see [Who commands the follower](#who-commands-the-follower-tracking) |
| `diagnostic_aggregator` | `false` | `true` also starts `diagnostic_aggregator` for the tracking diagnostics — see [Who commands the follower](#who-commands-the-follower-tracking) |
| `leader_serial_port` | `""` | `leader:=local` only: the leader's serial port; empty uses the xacro default. The leader is always real hardware — `use_mock` applies to the follower only |

`leader.launch.py` takes `model`, `serial_port` and `use_sim_time`. `wrist_camera.launch.py` takes `index_or_path` and `camera_info_url` (both empty by default, falling back to yaml).

### Startup pose

Teleop waits for complete joint feedback and a nonzero motion input before solving IK.
MuJoCo automatically selects simulation time throughout control, teleop, MoveIt and record/replay.
Native SO100 simulation starts at its existing `ready` pose, away from joint-limit boundaries;
real hardware reads its measured position, and mock mode retains its zero start.

Every launch starts the SO101 at the rest pose: `so_arm_description/config/urdf_config.yaml` sets a `<joint>_initial_position` for each arm joint, which `sts_hardware_interface` sends to the servos when the control stack starts (and the simulated arm starts there with `use_mock:=true`). They hold the same values as MoveIt's `rest` named state, which is a separate copy in `so_arm_moveit`, so change both together; comment them out to start at zero instead. The IK teleop seeds its target from the arm's joint states, so it begins from the rest pose too. The SO100 has none. A real arm is sent there at the servos' full speed and without a collision check on the way, so keep its workspace clear.

### MoveIt

`follower.launch.py` is `teleop.launch.py`'s MoveIt counterpart, not an add-on to it: one launch is teleop or MoveIt, and this one has no teleop or record/replay. It starts the control stack in the `moveit` [controller mode](../so_arm_control/README.md#controller-modes) and `so_arm_moveit`'s `move_group.launch.py` alongside it, plus the wrist camera as in `teleop.launch.py`. Switching between teleop and this launch needs a relaunch; switching between MoveIt, the leader and an external client does not (see below).

`6dof` and `wrist_camera_urdf` reach both the control stack and MoveIt's planning model, so they can't disagree. It needs MoveIt installed; `so_arm_bringup` doesn't depend on it, so `teleop.launch.py` runs without it. See [`so_arm_moveit`](../so_arm_moveit/README.md) for what to do once it is up.

### Namespacing

`namespace:=arm1` on `teleop.launch.py` puts control, teleop, record/replay and the wrist camera all under `/arm1`, with TF frames prefixed `arm1/` (set `frame_prefix` to override that). `record_replay.launch.py` and `wrist_camera.launch.py` take `namespace` too, for launching them on their own. The leader always sits under `/leader` (frames `leader/`), whatever `namespace` the follower gets.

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

`record_replay_node` records the arm's realized joint states (not the commanded targets) plus TF to an mcap bag under `recordings/`, and replays the most recent one as joint commands through `joint_state_switch_node`'s `replay` input — which, on a single arm, outranks live teleop while active. Toggle recording and replay from the joystick (Y / A — see the [repository README](../so_arm_control/README.md#joystick)) or by calling the node's services directly.

## Leader arm

- `follower.launch.py leader:=local` starts a second, read-only arm; `leader:=remote` expects
  `leader.launch.py` to run elsewhere.
- The leader's URDF has no `<command_interface>` entries. `sts_hardware_interface` reads the
  joints with torque off, so the leader can be moved by hand.
- The leader runs `robot_state_publisher`, `controller_manager` and `joint_state_broadcaster`
  under `/leader`. It has no motion controllers, `droop_compensator` or
  `joint_trajectory_bridge`, since nothing is commanded.
- Joystick teleop (`teleop.launch.py`) is separate and has no leader option. The follower can be
  real or mocked; the leader is always real.

## Who commands the follower (tracking)

`follower.launch.py` starts at the rest pose and always runs the tracking path:

- The `std_srvs/SetBool` services `tracking` and `use_leader` choose the mode and tracking
  source. Launch arguments of the same names set the start-up choices.
- The latched `tracking_active` and `use_leader_active` topics (`std_msgs/Bool`) report the
  current state.

```mermaid
flowchart LR
    M["MoveIt<br/>tracking:=false"] <-->|"tracking"| TR
    subgraph TR["Tracking<br/>tracking:=true, so_arm_controller"]
        direction TB
        L["Leader arm<br/>use_leader:=true"] <-->|"use_leader"| O["Your node<br/>use_leader:=false"]
    end
```

| `tracking` | Who commands the arm |
|---|---|
| `false` (default) | MoveIt: Plan & Execute in RViz or from your own code |
| `true` | Tracking: follows the leader or your node, as described below |

Command path while tracking: each source goes through the watchdog's fallback, the speed cap, the joint limits and the self-collision check before it reaches `so_arm_controller`:

```mermaid
flowchart LR
    M["MoveIt<br/>tracking:=false"] --> C1["MoveIt controllers<br/>arm_trajectory_controller<br/>gripper_controller"]
    L["Leader arm<br/>/leader/joint_states"] -->|"use_leader:=true"| S
    E["Your node<br/>joint_commands_ext"] -->|"use_leader:=false"| S
    W["Watchdog<br/>leader loss / external input stale"] --> S
    S["Tracking<br/>tracking:=true<br/>speed limit, joint limits, self-collision check"] --> C2["so_arm_controller"]
```

Tracking sources:

- **Your node:** publish `sensor_msgs/JointState` names and positions on `joint_commands_ext`
  at about 10-60 Hz. Send any subset of joints; the rest hold their position.
- **Leader:** with `leader:=local|remote`, follow `/leader/joint_states`. The leader is selected
  by default (`use_leader:=true`); the `use_leader` service switches sources while tracking.

```bash
ros2 service call /tracking std_srvs/srv/SetBool "{data: true}"     # start tracking
ros2 service call /use_leader std_srvs/srv/SetBool "{data: false}" # while tracking: follow your node instead of the leader
ros2 service call /tracking std_srvs/srv/SetBool "{data: false}"    # back to MoveIt
```

- **Switching sources:** both remain subscribed, so selection is immediate and the ramp starts
  from the measured pose. Source changes are refused while MoveIt is in control; tracking
  resumes with the last selected source.
- **Switching modes:**
  - Starting tracking stops MoveIt's controllers and starts `so_arm_controller`; stopping
    tracking reverses this, since the controllers claim the same joints.
  - Starting tracking is refused while the e-stop is active or MoveIt is executing a trajectory.
- **Tracking command path:**
  - `joint_state_switch_node` ramps from the measured pose and freezes while the e-stop is on.
    The leader and external inputs are each capped at 1.5 rad/s per joint by default, on top of
    joint limits. `leader.max_velocity` and `ext.max_velocity` apply throughout tracking, not
    just during handovers. These caps limit the command ramp, not the arm's physical speed.
  - `joint_trajectory_bridge` applies joint limits and, when available, model-based
    self-collision checks. These do not cover the environment or replace independent physical
    safeguards.

| Name (relative to the follower's namespace) | Type | Use |
|---|---|---|
| `tracking` | `std_srvs/SetBool` | `true` tracks the input, `false` returns control to MoveIt |
| `tracking_active` | `std_msgs/Bool`, latched | Whether the arm is tracking (true) or MoveIt is in control (false) |
| `use_leader` | `std_srvs/SetBool` | With a leader: `true` tracks the leader, `false` your node (the leader at start-up). Refused while MoveIt is in control, so the source can't change behind your back; `use_leader_active` is its latched state |
| `joint_commands_ext` | `sensor_msgs/JointState` | Your joint position commands (names + positions, any subset) |
| `/diagnostics` (absolute) | `diagnostic_msgs/DiagnosticArray` | Status `leader_watchdog_node: tracking`: tracking source and stale/e-stop state. `hardware_id` is the namespace, else the model |
| `fallback_active` | `std_msgs/Bool`, latched | Whether the stale-input fallback controls the switch |
| `joint_states` | `sensor_msgs/JointState` | The measured state |
| `robot_description` | `std_msgs/String`, transient-local | The URDF of the running model |
| `emergency_stop` | `std_srvs/SetBool` | The hardware e-stop (`emergency_stop_toggle` is a `Trigger` that flips it); `emergency_stop_active` is the latched `Bool` status |

- Read the measured state from `joint_states` and the URDF from `robot_description`. The URDF
  provides the joint names for pinocchio and works with each model and `6dof:=true`.
- Dataset recording can use `joint_states` for observations, `/leader/joint_states` or
  `joint_commands` for actions, and `tracking_active`.

`tracking_config:=<yaml>` passes your own parameter file for the switch node, the tracking manager and the leader watchdog; it is loaded after `config/tracking.yaml` and `config/leader_watchdog.yaml`, so it only needs the keys it changes, for example:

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

- `move_group` keeps running while tracking, but cannot execute until `tracking` is false.
- The follower can be real or mocked (`use_mock:=true`); the leader is always real.
  Joystick teleop (`teleop.launch.py`) is separate and has no leader option.

**E-stop:**

- `/emergency_stop` (`SetBool`) works in every mode. The launch also provides
  `/emergency_stop_toggle` (`Trigger`) to flip it.
- While `emergency_stop_active` is true, the switch freezes, the bridge drops commands and
  starting tracking is refused. On release, tracking goes to wherever its input is.

**Start-up:**

- The follower starts at the rest pose (`urdf_config.yaml`'s start pose), with MoveIt in control
  by default.
- With `tracking:=true` and a leader, it follows the leader as soon as the leader publishes.
  The move from rest goes through the leader speed cap and the bridge's joint limits and
  self-collision check.

**If the leader stops:**

- While tracking, `leader_watchdog_node` watches `/leader/joint_states`; it does not watch
  the leader while MoveIt is in control.
- After `timeout` seconds of silence (default 1), it sets `fallback_active` and the switch's
  higher-priority `rest` input takes over:
  - The arm returns to rest through the bridge's collision and joint limits, as fast as the
    servos. The gripper command stays unchanged.
  - The watchdog uses the bridge's configured joints for rest, including wrist yaw with
    `6dof:=true`.
- The follower follows again after `resume_after` seconds of steady messages (default 2).
  Both timings and topic names are in `config/leader_watchdog.yaml`.
- A stopped leader, lost network link, unplugged or powered-off arm, or crashed leader stack
  appears as silence. After an unplug or power loss, restart `leader.launch.py`: its hardware
  remains in error even after the arm is back.

**If your own node stops:**

- While your node is selected (no leader, or `use_leader` off), the watchdog monitors
  `joint_commands_ext`. After the first valid command, malformed or non-finite messages do not
  refresh it.
- After `timeout` seconds of silence (default 1, the same as for the leader), `ext_on_stale`
  selects:
  - `hold` (default): hold the measured pose at loss.
  - `rest`: go to rest.
  - `none`: do nothing.
- `hold` and `rest` end after `resume_after` seconds of steady messages (default 2).
  The guard does not intentionally move the gripper. If no gripper position is available, the
  fallback omits it; the bridge uses feedback or waits for it.
- Set these parameters in `tracking_config:=<yaml>` under `/**/leader_watchdog_node`.
- The watchdog never calls `/emergency_stop`. To stop the arm when your node dies, call the
  service from your node (or from your own supervisor).

**Diagnostics:**

- The `leader_watchdog_node: tracking` status on `/diagnostics` reports tracking, source, stale
  and e-stop state (read from `emergency_stop_active`); the latched `fallback_active` says
  whether the fallback input is in control.
- The bridge adds its own `joint_trajectory_bridge: adjustments` status. See
  [so_arm_control](../so_arm_control/README.md) for `limit_clamped`, `collision_adjusted` and
  `collision_rejected`.
- `diagnostic_aggregator:=true` starts `diagnostic_aggregator` with
  `config/diagnostic_aggregator.yaml`. It groups the diagnostics under `SO-ARM/Tracking` on
  `/diagnostics_agg`. The ROS package `diagnostic_aggregator` (`ros-lyrical-diagnostic-aggregator`,
  in this workspace's pixi environment) must be installed. The arm runs without it.
- `/diagnostics` is global: with several arms, start one aggregator and set a different
  `hardware_id` for each arm (the namespace is used by default).

## Skill server

`follower.launch.py skills:=true` starts `skill_server_node`, for a vision or AI client that knows where the object is. The poses you send are runtime data in any TF frame (they are transformed to `base_link`). The node switches `tracking` off while it runs a request and puts it back afterwards; one request runs at a time, cancelling stops the arm where it is, and the e-stop always wins. Interfaces are in `so_arm_interfaces`:

| Name | Type | Does |
|---|---|---|
| `pick` | action | Open the gripper, go to the pre-grasp pose, straight line to the grasp pose, close, check the jaw, straight-line retreat |
| `place` | action | Pre-place pose, straight line to the place pose, open (unless `release` is false), retreat |
| `move_to_pose` | action | Plan and execute to a pose (`position_only` ignores the orientation) |
| `gripper` | action | `open`, `close` or `position` |
| `check_pose` | service | Whether MoveIt can plan to a pose from here; nothing moves |
| `add_object`, `remove_object` | services | A box or cylinder in the planning scene (the table, an obstacle) |

`approach` is the direction the gripper moves towards the object (default straight down); the pre-grasp pose is `pre_grasp_distance` back along it. The arm has five joints, so it cannot reach every orientation: by default only the position is planned and the straight lines keep the orientation reached at the pre-grasp pose; `constrain_orientation` also constrains it (to `orientation_tolerance`). If `object_id` and `object_size` are given to `pick`, the object is attached to the gripper after a good grasp and removed from the scene by `place`. Every result has a `code` (`ResultCode`: `OK`, `UNREACHABLE`, `PLANNING_FAILED`, `COLLISION`, `EXECUTION_FAILED`, `GRASP_FAILED`, `ESTOP`, `CANCELED`, `INVALID_REQUEST`, `BUSY`) and a `message`. A grasp counts as held when the jaw stops at least `grasp_min_gap` short of fully closed. Parameters (jaw positions, distances, scaling) are in `config/skills.yaml`; check `gripper_open` and `gripper_closed` on your gripper first.

```
ros2 action send_goal /pick so_arm_interfaces/action/Pick "{grasp_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.2, y: 0.0, z: 0.03}, orientation: {w: 1.0}}}}"
ros2 action send_goal /place so_arm_interfaces/action/Place "{place_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.0, y: 0.2, z: 0.05}, orientation: {w: 1.0}}}, release: true}"
```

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

`teleop.launch.py` includes `so_arm_control`'s `control.launch.py` and `teleop.launch.py`, then adds `record_replay.launch.py` (always) and `wrist_camera.launch.py` (real hardware, `wrist_camera:=true`, `wrist_camera_urdf:=true`, and mock mode disabled). `follower.launch.py` starts `control.launch.py` directly in the `moveit` mode and `so_arm_moveit`'s `move_group.launch.py` alongside it; each controller manager sequences its own spawners, and MoveIt waits for the action servers.

- With `leader:=local`, `follower.launch.py` includes `leader.launch.py`.
- The tracking nodes (`joint_state_switch_node`, `tracking_manager_node`, `bool_toggle_node`
  and `leader_watchdog_node`) always start, including with `leader:=false`.
- `tracking_manager_node` starts tracking according to the `tracking` argument once the
  control stack is up.

Teach-and-repeat records the realized joint states rather than the commanded targets, so a replay reproduces what the arm actually did.

**Tests.** Unit and config tests cover the bag recorder/player round trip, the camera node's graceful no-device handling, and that every launch file's arguments (including `namespace`) and yaml configs are consistent. The integration tests cover the composed teleop stack and the record/replay round trip, `follower.launch.py` (stack in `moveit` mode, `move_group` serving `/move_action`, no teleop nodes), and a `namespace:=arm1` teleop launch that checks nodes sit under `/arm1` exactly once, controllers and joint states are there, and every TF frame carries the `arm1/` prefix.

For the expanded launch audit, set `SO_ARM_TEST_MATRIX=full` when running
`test_six_dof_launch.py`. It covers SO100, normal SO101 and 6DOF SO101; teleop and MoveIt;
both MoveIt IK solvers; camera-model variants; and native flat/arena scenes.
`SO_ARM_TEST_MUJOCO=1` enables native simulation cases. Nodes' clock parameters, idle
startup, Cartesian teleop and gripper motion, planned execution and e-stop
service recovery are checked. Real serial devices, physical cameras and RViz stay disabled.
Native camera cases require the upstream CameraPlugin; a bridge built without it cannot
validate those combinations. These checks complement the longer package-specific planning,
collision, cancellation and record/replay tests.

# SO-ARM Bringup

Top-level orchestration for the SO-ARM100 family. One launch file starts control, teleop, teach-and-repeat record/replay and the optional wrist camera for a single arm; another composes two arms into a leader-follower rig. This package also holds the wrist camera driver and record/replay nodes — neither controls nor calibrates the robot, so they live here instead of `so_arm_control`.

## Contents

| Path | Purpose |
|------|---------|
| `launch/teleop.launch.py` | Single-arm teleop bringup: composes `so_arm_control`'s control + teleop with record/replay and the wrist camera |
| `launch/moveit.launch.py` | Single-arm MoveIt bringup: control in the `moveit` controller mode + `so_arm_moveit`'s `move_group` and RViz, and the wrist camera |
| `launch/leader_follower.launch.py` | Two arms under `/leader` and `/follower` namespaces; the follower tracks the leader's realized joint states |
| `launch/record_replay.launch.py` | `record_replay_node` alone |
| `launch/wrist_camera.launch.py` | The wrist camera driver alone |
| `config/record_replay.yaml` | Recordings directory, topics, replay loop count |
| `config/leader_record_replay.yaml`, `leader_teleop.yaml`, `follower_teleop.yaml` | Leader-follower launch-argument overrides |
| `config/wrist_camera.yaml`, `wrist_camera_calibration.yaml` | Camera device settings and a placeholder (FOV-derived, not measured) calibration |
| `so_arm_bringup/record_replay_node.py` | Records `/joint_states` + `/state_interfaces_broadcaster/{names,values}` + `/tf` to mcap; replays the latest as joint commands |
| `so_arm_bringup/opencv_camera_node.py` | Generic OpenCV camera driver; this repo's one deployment is the wrist camera |
| `recordings/` | Where `record_replay_node` writes and reads mcap bags |

## Requirements

The other SO-ARM packages (`colcon build --packages-up-to so_arm_bringup` brings in `so_arm_control`, `so_arm_description` and `sts_hardware_interface`), plus `rosbag2` with the mcap storage plugin (`ros-lyrical-rosbag2-storage-mcap`) for record/replay, and `cv_bridge` + `python3-opencv` for the wrist camera. See `so_arm_control`'s [Requirements](../so_arm_control/README.md#requirements) for the IK/collision-checking dependencies.

## Running

```bash
ros2 launch so_arm_bringup teleop.launch.py                                    # single arm, real hardware
ros2 launch so_arm_bringup teleop.launch.py model:=so100 wrist_camera:=false   # so100, no camera
ros2 launch so_arm_bringup teleop.launch.py use_mock:=true                     # no hardware, simulated motors
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco # MuJoCo
ros2 launch so_arm_bringup teleop.launch.py ros2_control_hardware_type:=mujoco mujoco_arena:=true  # + cubes/tray
ros2 launch so_arm_bringup moveit.launch.py                                    # MoveIt instead of teleop, real hardware
ros2 launch so_arm_bringup moveit.launch.py use_mock:=true servo:=true         # no hardware, MoveIt Servo (joint jog)
ros2 launch so_arm_bringup leader_follower.launch.py                           # two arms, leader-follower
ros2 launch so_arm_bringup record_replay.launch.py                             # record/replay alone
ros2 launch so_arm_bringup wrist_camera.launch.py                              # wrist camera alone
```

No wrist camera fitted? Leave `wrist_camera` at its `true` default — the driver detects the missing camera, logs a warning, and exits cleanly instead of crashing; set `wrist_camera:=false` to skip it entirely.

### Optional SO101 six-DOF wrist

Add `6dof:=true` to `teleop.launch.py`, `moveit.launch.py` or
`leader_follower.launch.py`. The flag defaults to false and is supported only for SO101.
Single-arm bringup passes it to control, teleop IK and record/replay, or to control
and MoveIt, including Servo. Leader/follower uses the selected wrist on both arms.

```bash
ros2 launch so_arm_bringup teleop.launch.py 6dof:=true use_mock:=true wrist_camera:=false
ros2 launch so_arm_bringup moveit.launch.py 6dof:=true use_mock:=true wrist_camera:=false
ros2 launch so_arm_bringup moveit.launch.py 6dof:=true use_mock:=true wrist_camera:=false servo:=true
```

Standalone `record_replay.launch.py` also accepts `model` and `6dof`; use values that
match the arm. Replay requires the complete configured joint set, so a five-DOF
recording does not implicitly supply a command for the new yaw servo.

### Launch arguments

`teleop.launch.py` shares `model`, `serial_port`, `use_mock`, `use_sim_time`, `ros2_control_hardware_type`, `mujoco_headless`, `mujoco_arena`, `namespace` and `frame_prefix` with `so_arm_control control.launch.py` — see its [Launch arguments](../so_arm_control/README.md#launch-arguments). This adds:

| Argument | Default | Meaning |
|----------|---------|---------|
| `replay_loops` | `""` | Override `record_replay_node`'s `replay_loops` (`0` = loop forever, `N>0` = exactly `N` passes); empty uses the yaml default |
| `wrist_camera` | `true` | Launch `wrist_camera_node` (real hardware only). Forced off when `wrist_camera_urdf` is `false` |
| `wrist_camera_urdf` | `true` | SO101 only: `false` omits the wrist camera mount/links/joints from `robot_description`, which also disables the camera node — no mount means no camera to talk to |

`leader_follower.launch.py` takes `model`, `use_sim_time`, `replay_loops`, and `leader_`/`follower_`-prefixed versions of `serial_port`, `use_mock`, `ros2_control_hardware_type`, `mujoco_headless` and `mujoco_arena` for each arm independently. `wrist_camera.launch.py` takes `index_or_path` and `camera_info_url` (both empty by default, falling back to yaml).

### Startup pose

Teleop waits for complete joint feedback and a nonzero motion input before solving IK.
MuJoCo automatically selects simulation time throughout control, teleop, MoveIt and record/replay.
Native SO100 simulation starts at its existing `ready` pose, away from joint-limit boundaries;
real hardware reads its measured position, and mock mode retains its zero start.

By default every joint starts at zero. To start the SO101 at the rest pose instead (and the simulated arm with `use_mock:=true`), uncomment the `<joint>_initial_position` entries in `so_arm_description/config/urdf_config.yaml`; they hold the same values as MoveIt's `rest` named state, which is a separate copy in `so_arm_moveit`, so change both together. The IK teleop seeds its target from the arm's joint states, so it begins from that pose too. The SO100 has none. **Untested on hardware:** the mock arm starting at the pose is verified, the real arm being sent there at startup is not yet.

### MoveIt

`moveit.launch.py` is `teleop.launch.py`'s MoveIt counterpart, not an add-on to it: one launch is teleop or MoveIt, and this one has no teleop or record/replay. It starts the control stack in the `moveit` [controller mode](../so_arm_control/README.md#controller-modes) (`servo` with `servo:=true`) and `so_arm_moveit`'s `move_group.launch.py`, plus the wrist camera as in `teleop.launch.py`. Switching between teleop and MoveIt needs a relaunch.

It takes the control launch's arguments (`model`, `6dof`, `serial_port`, `use_mock`, `use_sim_time`, `ros2_control_hardware_type`, `mujoco_*`, `namespace`, `frame_prefix`, `wrist_camera`, `wrist_camera_urdf`) plus `servo` (default `false`: planned execution; `true`: MoveIt Servo joint jog instead), `rviz` (default `true`) and `kinematics_solver` (`pick_ik`, the default, or `kdl`). `6dof` and `wrist_camera_urdf` reach both the control stack and MoveIt's planning model, so they can't disagree. It needs MoveIt installed; `so_arm_bringup` doesn't depend on it, so `teleop.launch.py` runs without it. See [`so_arm_moveit`](../so_arm_moveit/README.md) for what to do once it is up.

### Namespacing

`namespace:=arm1` on `teleop.launch.py` puts control, teleop, record/replay and the wrist camera all under `/arm1`, with TF frames prefixed `arm1/` (set `frame_prefix` to override that). `record_replay.launch.py` and `wrist_camera.launch.py` take `namespace` too, for launching them on their own. `leader_follower.launch.py` is the same idea with two fixed namespaces, `/leader` and `/follower`, and doesn't take `namespace`.

```bash
ros2 launch so_arm_bringup teleop.launch.py namespace:=arm1 use_mock:=true
```

## Configuration

| File | What it sets |
|------|--------------|
| `config/record_replay.yaml` | Recordings directory (`recordings/`, resolved via `ament_index`), topics, joint names, publish rate, `replay_loops` |
| `config/wrist_camera.yaml` | Device index/path, resolution, framerate, compressed-stream settings |
| `config/wrist_camera_calibration.yaml` | Placeholder camera intrinsics (FOV-derived, not measured) — pass a real one with `camera_info_url` once you have it |
| `config/leader_teleop.yaml`, `leader_record_replay.yaml`, `follower_teleop.yaml` | Leader-follower wiring: which topics each namespace's nodes read and write |

The rest of the system is configured in the packages that own it — see `so_arm_control`'s [Configuration](../so_arm_control/README.md#configuration).

## Teach-and-repeat

`record_replay_node` records the arm's realized joint states (not the commanded targets) plus TF to an mcap bag under `recordings/`, and replays the most recent one as joint commands through `joint_state_switch_node`'s `replay` input — which, on a single arm, outranks live teleop while active. Toggle recording and replay from the joystick (Y / A — see the [repository README](../README.md#joystick)) or by calling the node's services directly.

## Wrist camera

SO101 only, and only with `wrist_camera_urdf:=true` (the URDF mount must exist for the driver to have somewhere physical to point at). `opencv_camera_node` publishes `image_raw` (and a compressed stream) in the `wrist_camera_optical_frame` published by `robot_state_publisher`. `wrist_camera_calibration.yaml` is a placeholder derived from the camera's FOV, not a real calibration — replace it with `camera_info_url:=<path>` once you've calibrated your unit.

## Tests

```bash
cd so_arm_bringup/test
for f in test_*.py; do pytest "$f" -q; done      # one file at a time, as CI does (the camera tests pull in cv2's numpy)
```

The `launch_testing` tests start the real stack on the mock STS hardware (`use_mock:=true`) and need `pytest<8` (see `requirements-dev.txt`). The MoveIt one is skipped without MoveIt.

`test_six_dof_launch.py` exercises both normal and 6DOF SO101 in teleop, MoveIt and
Servo modes, including motor IDs, controller selection, wrist motion, stale Servo
commands and namespaced emergency-stop services. With the native MuJoCo ROS packages
installed, run the full 12-case matrix headlessly using
`PYTHONPATH=../../so_arm_control/test:$PYTHONPATH SO_ARM_TEST_MUJOCO=1 launch_test test_six_dof_launch.py` from the test directory.
It uses mock or simulated hardware only. The known MoveIt shutdown segfault is
reported as a skipped process-exit check; motion checks still run.
Near zero, the added wrist can sit inside Servo's 10 mm proximity threshold:
slow yaw jogging with `DECELERATE_FOR_COLLISION` is expected. The matrix checks
that feedback explicitly and keeps the collision threshold and monitored pairs enabled.

## Design

`teleop.launch.py` includes `so_arm_control`'s `control.launch.py` and `teleop.launch.py`, then adds `record_replay.launch.py` (always) and `wrist_camera.launch.py` (real hardware, `wrist_camera:=true`, `wrist_camera_urdf:=true`, and mock mode disabled). `moveit.launch.py` starts `control.launch.py` directly in the `moveit` mode (`servo` with `servo:=true`), and `so_arm_moveit`'s `move_group.launch.py` alongside it. Controller spawners wait for their manager and run in sequence; MoveIt waits for its action servers.

`leader_follower.launch.py` pushes the leader's control, teleop and record/replay into a `/leader` namespace and the follower's control into `/follower`. Each controller manager sequences its own spawners using ROS launch process-exit events. The follower gets its own `bool_toggle_node`/`joint_state_switch_node` instead of the full teleop stack: `joint_state_switch_node` arbitrates between the leader's replayed recording (redirected across the namespace boundary) and live tracking of `/leader/joint_states`, so the follower mirrors the leader by default and can independently replay a recording made from it.

Teach-and-repeat records the realized joint states rather than the commanded targets, so a replay reproduces what the arm actually did.

**Tests.** The dual-arm integration test checks concurrent controller startup and live leader tracking with normal and 6DOF mock arms. Unit and config tests cover the bag recorder/player round trip, the camera node's graceful no-device handling, the leader-follower wiring, and that every launch file's arguments (including `namespace`) and yaml configs are consistent. The integration tests cover the composed teleop stack and the record/replay round trip, `moveit.launch.py` (stack in the `moveit` mode, `move_group` serving `/move_action`, no teleop nodes), and a `namespace:=arm1` teleop launch that checks nodes sit under `/arm1` exactly once, controllers and joint states are there, and every TF frame carries the `arm1/` prefix.


For the expanded launch audit, set `SO_ARM_TEST_MATRIX=full` when running
`test_six_dof_launch.py`. It covers SO100, normal SO101 and 6DOF SO101; teleop, MoveIt
and Servo; both MoveIt IK solvers; camera-model variants; and native flat/arena scenes.
`SO_ARM_TEST_MUJOCO=1` enables native simulation cases. Nodes' clock parameters, idle
startup, Cartesian teleop and gripper motion, planned execution, joint jogging and e-stop
service recovery are checked. Real serial devices, physical cameras and RViz stay disabled.
Native camera cases require the upstream CameraPlugin; a bridge built without it cannot
validate those combinations. These checks complement the longer package-specific planning,
Servo collision, cancellation and record/replay tests.

# SO-ARM MoveIt

[MoveIt 2](https://moveit.ai) planning and execution for the SO-ARM100 and SO-ARM101, using the controllers in [`so_arm_control`](../so_arm_control/README.md).

## Requirements

Install ROS 2 with the dependencies for `so_arm_control` and these MoveIt packages for your ROS distribution:

- `moveit_ros_move_group`, `moveit_ros_visualization`, `moveit_kinematics`, `moveit_planners_ompl` and `moveit_simple_controller_manager`
- `pick_ik`, the default IK solver (`kinematics_solver:=kdl` needs only `moveit_kinematics`)
- `rviz2`, `controller_manager_msgs`, `xacro` and `python3-yaml`

Build the workspace and source its `install/setup.bash` before running the commands below. The package is configuration and launch files; the control package builds the controller used by the arm.

```mermaid
flowchart LR
    RV["RViz or your own code<br/>MotionPlanning panel"] -->|"plan and execute"| MG["move_group"]
    MG -->|"FollowJointTrajectory"| AT["arm_trajectory_controller<br/>gripper_controller"]
    AT --> HW["droop_compensator<br/>sts_hardware_interface"]
    HW -.->|"joint_states"| MG
```

## Run with mock hardware

```bash
ros2 launch so_arm_bringup follower.launch.py model:=so101 use_mock:=true wrist_camera:=false
```

In RViz's MotionPlanning panel, select the `manipulator` group and a goal state, such as `ready`, then click **Plan & Execute**. SO101 arm states are `zero`, `ready` and `rest`; SO100 has `zero` and `ready`. Select the `gripper` group for `open` and `closed`.

**Your own arm.** The named states are in `config/so101_srdf_extras.xml` (`so100_srdf_extras.xml` for the SO100); edit `rest` and `ready` there. The values are what is commanded, not where the arm settles: the elbow lands slightly past its command, so `rest` is commanded a little short of where it should end up. After changing a pose, command it from RViz and check that the next plan is not refused with `START_STATE_IN_COLLISION`; if it is, move the commanded value a little. The wrist camera mount sits close to the moving jaw and the wrist link without touching them; if you mount a different camera, check that those pairs still never touch (see the tests below).

For SO100, use `model:=so100`. For SO101 without the wrist camera mount, add `wrist_camera_urdf:=false`. The bringup passes the same geometry setting to control and MoveIt. If launching them separately, use matching `model`, `6dof`, `namespace`, `frame_prefix` and `wrist_camera_urdf` values.

### Optional SO101 six-DOF wrist

```bash
ros2 launch so_arm_bringup follower.launch.py 6dof:=true use_mock:=true wrist_camera:=false
```

The `manipulator` chain includes wrist yaw before wrist roll. The controller mappings,
planning limits and every named arm state include yaw (zero in the named states).
The six-DOF variant gives `pick_ik` equal position/orientation weights; KDL remains
available. Its arm acceleration bounds use a chosen commissioning cap of 20 rad/s²,
rather than reusing the original wrist's sampled acceleration fit. Position caps come
from the shared URDF envelope. These differences are in `config/six_dof.yaml`, which
`move_group.launch.py` merges over `joint_limits.yaml`, `kinematics_pick_ik.yaml` and
`moveit_controllers.yaml` when `6dof:=true` (see
[`so_arm_control`](../so_arm_control/README.md#optional-so101-six-dof-wrist)).

The collision matrix is regenerated for the selected geometry. Harmful whole-arm collision
pairs remain enabled.

## Run on the arm

```bash
ros2 launch so_arm_bringup follower.launch.py model:=so101 serial_port:=/dev/ttySERVO
```

Replace the serial port with the arm's device path. Add `wrist_camera:=false` to omit the camera node, and `wrist_camera_urdf:=false` if the camera mount is absent. The default control configuration commands the arm to zero at startup; see [`so_arm_control`](../so_arm_control/README.md) for the hardware configuration and optional SO101 initial position.

On the SO101 the control stack's [droop compensator](../so_arm_control/README.md#droop-compensator) corrects every planned trajectory, so poses land closer to their goals. Its shipped values were fitted on one arm and only apply between the `rest` and `ready` poses; refit them for yours or set `enabled: false`.

The configured MoveIt velocity and acceleration limits are model-derived. The default planning scaling factors are 0.1; change them in RViz or in a planning request as appropriate for the move.

## Run next to a control stack you started yourself

```bash
ros2 launch so_arm_control control.launch.py use_mock:=true controller_mode:=moveit
ros2 launch so_arm_moveit move_group.launch.py
```

- Pose goals are solved by `pick_ik` by default; add `kinematics_solver:=kdl` to the command to fall back to KDL.
- Start the control stack in the mode that matches: MoveIt needs different controllers than teleop, and two controllers can't command the same joint (see [controller modes](../so_arm_control/README.md#controller-modes), which also shows which launch file starts which mode).
- Set the same `namespace` on both launches, for example `namespace:=arm1`.
- `ros2 launch so_arm_bringup droop_calibration.launch.py serial_port:=COM4` fits the droop compensator to your arm; see [`so_arm_bringup`](../so_arm_bringup/README.md#droop-compensator-calibration).

## MoveIt with a leader arm or your own node

`follower.launch.py` supports both MoveIt and tracking:

- `teleop:=false` (default): MoveIt can plan and execute.
- `teleop:=true` at launch, or the `teleop` service: `so_arm_controller` writes the joint
  positions from the leader, the joystick, your autonomous node or the debug sliders (see the
  `autonomous`, `debug` and `use_leader` switches in the bringup README).
  - MoveIt's controllers stop, so plans cannot execute until `teleop` is set to false
    (`{data: false}`).
  - `move_group` and RViz keep running and plan from the measured pose.
  - Starting tracking is refused while MoveIt is executing a trajectory.
- Open RViz with `ros2 launch so_arm_bringup viz.launch.py`.

See [`so_arm_bringup`'s README](../so_arm_bringup/README.md#who-commands-the-follower-teleop).

```mermaid
flowchart LR
    F["follower.launch.py"] --> TR1["teleop:=false<br/>MoveIt in control"]
    F --> TR2["teleop:=true<br/>so_arm_controller in control"]
    TR1 -->|"plan and execute"| MG["move_group"]
    TR2 -.->|"plans can't execute"| MG
```

## Namespaces and frames

```bash
ros2 launch so_arm_bringup follower.launch.py model:=so101 use_mock:=true \
  wrist_camera:=false namespace:=leader frame_prefix:=leader/
```

The launch file configures its RViz MotionPlanning display for the namespace. If using a different RViz configuration, set **Move Group Namespace** to `/leader`, **Planning Scene Topic** to `/leader/monitored_planning_scene`, and **Trajectory Topic** to `/leader/display_planned_path`. The fixed frame must match the prefixed base frame, for example `leader/base_link`.

## Launch options

These options apply to `so_arm_moveit/launch/move_group.launch.py`. The combined `so_arm_bringup` `follower.launch.py` also accepts the model, namespace, frame and camera options; RViz is `so_arm_bringup`'s `viz.launch.py`.

| Argument | Default | Use |
|----------|---------|-----|
| `model` | `so101` | `so100` or `so101` |
| `6dof` | `false` | SO101 only: use the wrist yaw/roll assembly; match the control stack |
| `pgripper` | `false` | SO101 only: use the ElRobot parallel gripper. `open` and `closed` are the pinion's lower and upper limits; the jaws follow the pinion. Match the control stack |
| `allow_unverified_hardware` | `false` | With `launch_control:=true` only: allow `pgripper:=true` on real hardware. Temporary gate until the pinion limits are calibrated |
| `namespace` | empty | ROS namespace for the arm and MoveIt |
| `frame_prefix` | empty | TF frame prefix; defaults to `<namespace>/` when namespaced |
| `wrist_camera_urdf` | `true` | Include SO101 camera-mount geometry; match the control stack |
| `rviz` | `false` | Start RViz |
| `move_group` | `true` | `false` starts only the other parts (RViz); `viz.launch.py` uses this |
| `kinematics_solver` | `pick_ik` | IK solver for pose goals: `pick_ik`, or `kdl` as the fallback |
| `use_sim_time` | `false` | Use simulator time |
| `launch_control` | `false` | Also launch `so_arm_control` |
| `use_mock` | empty | Select mock hardware when `launch_control:=true` |

See the [bringup README](../so_arm_bringup/README.md#moveit) for serial-port, mock and MuJoCo options.

## Tests

From the package directory, run each file separately:

```bash
cd src/so_arm_ros2/so_arm_moveit/test
for f in test_*.py; do pytest "$f" -q; done
```

MoveIt is packaged for Lyrical, and its launch tests run in CI. The integration tests launch control with mock hardware and skip when MoveIt is unavailable. The static geometry tests also need `python-fcl`; and the `launch_testing` plugin needs `pytest<8`.

To print the SO101 planning benchmark, run from the package directory:

```bash
pytest -s test/test_moveit_launch.py
```

Look for `PLANNING_BENCHMARK` in the output: planning and execution times, joint-space path length and settled error per trial.

## Limitations

- The default arm has five joints, so a pose goal is only reachable if its orientation matches what the arm can do at that position; unreachable poses fail to plan. The optional SO101 wrist adds a sixth arm joint. Joint goals and named states are available for both variants.
- Position-only goals (no orientation constraint) are unreliable with the default `pick_ik` settings. In `config/kinematics_pick_ik.yaml`, set `rotation_scale: 0.0` and `orientation_threshold: 3.2` for position-only targets; full-pose goals then stop honouring orientation.
- `move_group` can segfault while shutting down (in `MoveItCpp`'s destructor, an upstream MoveIt teardown bug), on macOS and Linux. It happens after the motion is finished, so planning and execution are unaffected, but the process exits with code -11. The SO100 process-exit test reports it as a known skip, and the namespaced shutdown test still checks that the teleop controllers are restored.
- On macOS RViz does not play the planned-path animation, with or without a namespace; planning and execution still work.
- MuJoCo and `use_sim_time` execution with MoveIt have not been verified.

## Design

The launch file builds the planning URDF using the same description helper as the control stack and generates the collision SRDF from that URDF, then adds the model's named states and gripper group. MoveIt uses the `moveit` controller mode for planned execution. Pose goals are solved by `pick_ik` (`config/kinematics_pick_ik.yaml`), which minimizes a weighted pose error and so accepts the closest pose a five-joint arm can reach; `kinematics_solver:=kdl` selects KDL (`config/kinematics_kdl.yaml`), which only solves exactly reachable poses. OMPL uses RRTConnect by default; time parameterization and Ruckig smoothing are configured in `config/ompl_planning.yaml`.

**Tests.** The static tests check the generated SRDF against the URDF (names, named states within joint limits, no enabled link pair touching in any start or goal pose, audited collision exceptions). The launch tests bring up control and `move_group` on mock hardware for the SO101 (with and without the wrist camera) and the SO100, and check mode switching, joint and named-state goals through `/move_action`, planning with an obstacle, rejected and stalled executions, cancel and emergency stop mid-move, and a namespaced stack.


The launch file builds the SRDF directly with Python's XML parser, combining the runtime
collision checker's exclusions, model-specific extras and adjacent pairs once. Xacro remains
the source of the URDF. ROS namespaces use `launch_ros` composition, including the enclosing
namespace when configuring RViz's planning topics; TF frame prefixes remain explicit.

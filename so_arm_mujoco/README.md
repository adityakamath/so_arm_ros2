# SO-ARM MuJoCo

MuJoCo models of the SO-ARM100 family (SO100, SO101), generated from `so_arm_description`'s URDF — the only source of truth for geometry and actuator tuning, so this never drifts from the ROS-in-the-loop simulation. The package gives you three ways to use them:

- **Standalone:** a native viewer (plain preview and Cartesian IK teleop), a model builder and a benchmark, with no ROS needed.
- **ROS simulation:** `ros2_control_hardware_type:=mujoco` runs the same launch files as the real robot against the model in `mujoco_ros2_control`.
- **Gymnasium:** single-arm and vectorized training environments.

```mermaid
flowchart LR
    URDF["so_arm_description<br/>URDF"] --> GEN["MJCF generator<br/>simulation.py"]
    GEN --> STAND["Standalone<br/>viewer, IK teleop"]
    GEN --> ROSSIM["ROS simulation<br/>mujoco_ros2_control"]
    GEN --> GYM["Gymnasium<br/>environments"]
```

## Contents

| Path | Purpose |
|------|---------|
| `so_arm_mujoco/simulation.py` | The reusable physics core (`reset()`/`step()`/`joint_state()`/`ee_pose()`) and the xacro→MJCF compiler |
| `so_arm_mujoco/cli.py` | `build` and `preview` commands |
| `so_arm_mujoco/teleop_ik.py` | Cartesian IK teleop via a MuJoCo equality constraint, plus its `joint` mode |
| `so_arm_mujoco/keyboard.py` | Shared held-key tracking and e-stop, used by both viewers |
| `so_arm_mujoco/benchmark_mujoco.py` | Per-joint step-response measurement |
| `so_arm_mujoco/mujoco_env.py` | `SoArmEnv` / `SoArmVecEnv` Gymnasium environments |
| `mjcf/so_arm.mjcf.xacro`, `sts3215.mjcf.xacro` | MJCF sources: model geometry, and the servo actuator/joint defaults (scaled per arm for the SO101, see [Configuration](#configuration)) |
| `mjcf/scenes/flat.mjcf.xacro`, `arena.mjcf.xacro` | Named scenes (`--scene`, see [Configuration](#configuration)) - bare skybox+floor, and a tabletop workspace with graspable cubes/tray |
| `mjcf/so100.xml`, `so101.xml` | Pre-built models (scene=flat), read directly for default arguments — see [Maintaining](#maintaining-the-committed-models) |
| `config/mujoco_ros2_control_plugins.yaml` | `mujoco_ros2_control` plugin config: the simulated `/emergency_stop`, loaded by `so_arm_control` in ROS mode |
| `config/mujoco_ros2_control_plugins_so101_camera.yaml` | Same, for the simulated wrist camera — SO101 + `wrist_camera_urdf:=true` only |

## Requirements

- Python packages, installed into the interpreter that ROS and colcon use: `./scripts/bootstrap_external_deps.sh` (`mujoco`, `glfw`; add `--gym` for the Gymnasium extra).
- For the ROS simulation only: [`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control) and `mujoco_ros2_control_plugins` (`sudo apt install ros-lyrical-mujoco-ros2-control ros-lyrical-mujoco-ros2-control-plugins`), plus [`mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins) for the simulated `/emergency_stop` (not vendored — see the [repository README](../README.md#simulation-optional)). This package's own `config/` files are consumed by `so_arm_control`'s launch file, not by anything here — the standalone tools above never touch ROS or these plugins.

## Running

### Standalone

Run these from this directory. `preview` and `teleop_ik` open a GUI window, so on macOS run them with `mjpython`; everything else runs with plain `python3`.

```bash
# macOS
mjpython -m so_arm_mujoco.cli preview --model so101      # plain viewer
mjpython -m so_arm_mujoco.teleop_ik --model so101         # Cartesian IK teleop
mjpython -m so_arm_mujoco.teleop_ik --model so101 --scene arena   # + graspable cubes/tray, try picking one up

# Linux
python3 -m so_arm_mujoco.cli preview --model so101
python3 -m so_arm_mujoco.teleop_ik --model so101

# Any platform
python3 -m so_arm_mujoco.cli preview --model so101 --headless          # scripted/CI use
python3 -m so_arm_mujoco.cli build --model so101 --output /tmp/so101.xml
python3 -m so_arm_mujoco.benchmark_mujoco --output /tmp/motion.json
```

The same tools are also installed as commands (`ros2 run so_arm_mujoco <tool>`, or `pip install -e .`) — `build_mujoco_models` and `benchmark_mujoco` work fine that way on any platform; the installed `mujoco_preview` only works on Linux, so on macOS always launch it as `mjpython -m so_arm_mujoco.cli preview`.

**Plain preview** (`cli.py preview`): `Space` trips an e-stop (releases torque/damping so the arm falls, like real power cut). Individual joints are driven by the viewer's own **Control** sidebar (per-actuator ctrl sliders) — this code deliberately never writes to the joints itself outside of e-stop, so those sliders always take effect.

**Cartesian IK teleop** (`teleop_ik.py`): arrow keys move a mocap target the end effector tracks via MuJoCo's own equality-constraint solver (Shift+Up/Down for height, Shift+Left/Right to rotate the wrist), `Z` (hold) closes the gripper, `Space` toggles the same e-stop. `M` switches to a `joint` mode that hands every actuator to the Control sidebar instead — for poses the IK tracker can't reach cleanly, or to move one joint precisely. Switching back, and releasing e-stop, is always jerk-free: the tracker stays glued to the end effector's actual position the whole time it isn't driving, and residual velocity is zeroed the instant IK tracking resumes.

From Python:

```python
import mujoco
from so_arm_mujoco.simulation import Simulation, build_model_xml

sim = Simulation(mujoco.MjModel.from_xml_string(build_model_xml('so101')))
sim.reset()
sim.step(count=200, targets={'shoulder_pan_joint': 0.3})
```

### Optional SO101 parallel gripper

`pgripper:=true` (CLI: `--pgripper`; Python: `build_model_xml('so101', pgripper=True)`) swaps the stock claw
and its camera mount for the ElRobot rack-and-pinion gripper, with the same geometry as the URDF's
`pgripper.module.xacro`. `gripper_joint` is the pinion (0 = open, 2.15 rad = closed). The two jaws are slide
joints tied to it by equality constraints at 11.5 mm per radian, like the URDF's mimic joints, so only the
pinion has an actuator. The jaw meshes overlap by about 3 mm when open, so that pair has no contact; the
pinion limit stops the fingertips before they touch. There is no committed pre-built model: it always
compiles from the xacro. `test_urdf_agreement.py` checks the bodies, axes, ranges, coupling, camera and tool
frame against the URDF. Verify the pinion's servo centre and limits on each real gripper separately.

### Optional SO101 six-DOF wrist

The MJCF xacro accepts the same `6dof:=true` argument as the SO101 URDF. It replaces
the original wrist with the rear bracket, yaw body and roll joint, retaining the
stock gripper, camera and TCP. SO100 keeps its original model.

```bash
python3 -m so_arm_mujoco.cli build --model so101 --6dof --output /tmp/so101_6dof.xml
python3 -m so_arm_mujoco.cli preview --model so101 --6dof --headless --steps 500
# Native viewer on macOS:
mjpython -m so_arm_mujoco.cli preview --model so101 --6dof
```

From Python, use `build_model_xml('so101', six_dof=True)`. The default scene/camera
combination has a portable pre-built `mjcf/so101_6dof.xml`; the commit build command
regenerates it alongside the two original models. Other combinations compile live.
The new yaw actuator uses the existing STS3215 defaults; its dynamics have not been
identified on the modified hardware.

URDF and MJCF share the wrist envelope in `so101.common.xacro`: yaw ±70°, roll ±150°,
and wrist flex −1.65806 to +80°. The MJCF's optional `wrist_yaw_lower`/`upper`,
`wrist_roll_lower`/`upper` and `wrist_flex_6dof_lower`/`upper` arguments can narrow these bounds.
See the [mesh clearance notes](../so_arm_description/meshes/so101/6dof/README.md)
for the sampled geometry checks and their scope. MuJoCo uses convex mesh hulls for
contact response, with the two adjacent wrist interfaces excluded as mechanical mates.
ROS control/bringup/MoveIt launches also accept `6dof:=true`, and pass it to the MJCF
along with the camera selection and wrist calibration bounds. The standalone Cartesian
teleop and Gymnasium entry points do not yet expose the new joint option.

### ROS simulation

```mermaid
flowchart LR
    L["control.launch.py<br/>ros2_control_hardware_type:=mujoco"] --> CM["controller_manager<br/>same controllers as the real arm"]
    CM --> MR["mujoco_ros2_control<br/>MuJoCo model of the arm"]
    MR -.->|"joint_states"| CM
    PL["mujoco_ros2_control_plugins.yaml<br/>/emergency_stop, wrist camera"] --> MR
```

```bash
colcon build --packages-up-to so_arm_bringup && . install/setup.bash
ros2 launch so_arm_bringup follower.launch.py ros2_control_hardware_type:=mujoco
ros2 launch so_arm_control control.launch.py ros2_control_hardware_type:=mujoco mujoco_headless:=true
```

SO100 native ROS simulation starts at its SRDF `ready` pose (lift 1.5 rad, elbow -1.5 rad) to avoid joint-limit boundary startup. This affects the simulated hardware initial state, not the standalone models or real/mock hardware.

`ros2_control_hardware_type:=mujoco` runs the same launch files against a MuJoCo model instead of the hardware. The model is generated at launch from the URDF by this package, which is also usable standalone with no ROS. The dynamics are approximate (see [Limitations](#limitations)): use this mode for integration and graph testing, not for validating precise hardware dynamics. `mujoco_ros2_plugins` and `mujoco_ros2_control_plugins` add a simulated `/emergency_stop` and, for SO101, the wrist camera on `/image_raw`/`/camera_info`, matching the real driver's topics.

`mujoco_headless:=false` (the default) opens the MuJoCo viewer; `true` needs no display. To watch a headless run from another machine, start `foxglove_bridge` and connect [Foxglove](https://foxglove.dev/) to `ws://<host>:8765`.

`so_arm_control`'s `control.launch.py` loads this package's `config/mujoco_ros2_control_plugins.yaml` into `mujoco_ros2_control`'s node, adding a simulated `/emergency_stop` (`mujoco_ros2_plugins/EmergencyStopPlugin`) and, for SO101 with `wrist_camera_urdf:=true`, the wrist camera (`mujoco_ros2_control_plugins/CameraPlugin`, `config/mujoco_ros2_control_plugins_so101_camera.yaml`) on the same `/image_raw`/`/camera_info` topics the real driver uses. The simulated e-stop **cuts actuation for every actuator**, so the arm falls under gravity, like the real arm on a power cut. The dynamics are approximate (see [Limitations](#limitations)): use this for integration testing of the ROS graph and failure modes, not as a precise physics match.

### Gymnasium (`--gym` extra)

```python
from so_arm_mujoco.mujoco_env import SoArmEnv, SoArmVecEnv

env = SoArmEnv(model='so101', six_dof=True)  # optional wrist yaw; default is False
obs, info = env.reset()

fleet = SoArmVecEnv(num_envs=100, six_dof=True)  # same variant and spaces
obs, infos = fleet.reset()
```

The normal arm has 6 actuator commands and 19 observation values; the 6DOF variant has 7 and 21. Actions follow actuator order. Invalid action shapes or nonfinite values are rejected before stepping any environment.

No reward, task or termination logic is defined here on purpose — this provides the environment, not the RL problem. A policy trained against `SoArmVecEnv` runs unmodified against `SoArmEnv` (same obs/action space) for sim validation before deploying to real hardware via `so_arm_control`.

## Configuration

| Argument | Default | Meaning |
|----------|---------|---------|
| `--model` | `so101` | `so100` or `so101` |
| `--6dof` | off | SO101 wrist yaw option; supported by build, preview, teleop and benchmark |
| `--no-wrist-camera` | off | Drops the SO101 wrist camera bodies from the compiled model |
| `--scene` | `flat` | `flat` (skybox+floor), `arena` (flat + three graspable cubes and a tray, all within SO101's reach - `teleop_ik --scene arena` is the natural way to try it), or `none` (compose into an external scene) |
| `--headless` | off | `cli.py preview` only: step and exit, no GUI |

Timestep, integrator and the STS3215 servo's actuator gain, damping and friction (identified via [Rhoban's BAM project](https://github.com/Rhoban/bam)) are set in `mjcf/so_arm.mjcf.xacro` and `sts3215.mjcf.xacro`.

**Per-arm stiffness (SO101, ROS simulation).** The shoulder, elbow and wrist servos' stiffness follows the `k_eff` values in `so_arm_control`'s [`config/droop_compensator.yaml`](../so_arm_control/README.md#droop-compensator) `so101.real` block, so the simulated arm droops like yours. `control.launch.py` passes them to the model's xacro as `k_eff_shoulder_lift`, `k_eff_elbow_flex` and `k_eff_wrist_flex` and compiles the model at launch; there is nothing to enter here and nothing to regenerate when you refit. The standalone tools and the committed `mjcf/so101.xml` use the defaults (25.74, 7.73, 9.64).

## Limitations

Contact, friction, servo dynamics and inertias are uncalibrated approximations beyond the identified servo gains, with no torque-speed curves, backlash or sensor noise. A simulated servo is never softer than 30% of the identified STS3215 stiffness, because a softer one is slower than the real servo, so a very soft elbow or wrist droops less in simulation than on the real arm.

## Tests

```bash
pytest test -q
```

## Maintaining the committed models

`mjcf/so100.xml` and `mjcf/so101.xml` are pre-compiled from `mjcf/so_arm.mjcf.xacro` and read back directly by `build_model_xml()` for default arguments, so **an edit to the xacro (or to `so_arm_description`'s URDF) does nothing until they're regenerated**:

```bash
python3 -m so_arm_mujoco.cli build --commit     # rewrites every committed mjcf/<model>.xml
```

## Design

The model is compiled from `so_arm_description`'s URDF at launch, so geometry and actuator tuning have one source and the simulation can't drift from the ROS description. There is no separate `config/mujoco.yaml`: one servo class and no wheel/payload kinematics leaves little to externalize.

**Servo model.** The STS3215 defaults are the identified values for one servo. For the SO101's three load-carrying joints, the xacro scales stiffness to the fitted `k_eff`, and scales damping, armature, friction and force limit by the same factor so the step response stays about as fast as the default (speed matching the real arm matters more here than matching its PID gains). Two floors keep it usable: stiffness never goes below 30% of the default, and passive joint friction never below half the identified value, so a limp arm settles quickly after an e-stop.

**Tests.** `test_generated_assets.py` fails if either committed file drifts from the xacro, and checks they keep mesh paths relative, resolve every `$(find ...)`/`xacro:include`, and still load. `test_urdf_agreement.py` is the check in the other direction: it reimplements the URDF's kinematics independently and verifies the MJCF agrees on link poses, joint limits, joint rotation axes, full forward kinematics, the wrist camera's optical frame, and the `end_effector_link` site.

**Joint sign convention.** Sim joint values match `so_arm_description`'s URDF — and so the real servos through `sts_hardware_interface` — for both models. This is **not** a copy of the URDF's `axis` attributes: some MJCF bodies don't share their URDF link's frame (SO101's `shoulder_link` is turned 180°), so an axis written in this file's frame can need the opposite sign to produce the same physical rotation. `test_joint_axes_reproduce_urdf_world_axes` enforces the frame-agnostic rule directly (`axis_mjcf = R_body_mjcf^T · (R_link_urdf · axis_urdf)`) — don't "tidy" the axes to match the URDF text. Teleop directions are unaffected: the compensation lives in `teleop_ik.py` (`_wrist_rotation_delta`, and closing the gripper toward its upper limit, matching `so_arm_control`'s `_compute_gripper_target` on the real arm), not in the model.


The native camera plugin uses relative image/info topics so ROS namespaces apply normally.
Its optical frame is prefixed by `control.launch.py` to match robot_state_publisher. Camera
configuration is checked without a renderer; actual native camera images require CameraPlugin
and a supported graphics backend.

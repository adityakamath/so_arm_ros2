# SO-ARM Description

URDF/xacro models of the SO-ARM100 family: SO100 and SO101, 5-DOF + gripper arms. The MuJoCo model (`so_arm_mujoco`) and the controllers and launch files (`so_arm_control`) are all generated from these files.

## Contents

| Path | Purpose |
|------|---------|
| `urdf/so100/so100.urdf.xacro`, `urdf/so101/so101.urdf.xacro` | Links, joints and the `<ros2_control>` block, plus the xacro arguments below |
| `config/urdf_config.yaml` | The values for the arguments below for your arm: serial port, motor IDs, PID coefficients, deadband, SO101 joint limits, optional start pose. The one file to edit for a different arm |
| `urdf/*/*.control.xacro` | Hardware parameter defaults: serial port, motor IDs, PID coefficients, joint limits (what the arguments below fall back to) |
| `urdf/*/*.common.xacro` | Geometry constants: colours and joint origins (from onshape-to-robot calibration) |
| `urdf/so100/so100.urdf`, `urdf/so101/so101.urdf` | Pre-built plain URDFs (default arguments, wrist camera included) with mesh paths relative to the file, for tools that don't resolve `package://`; kept in sync by a test |
| `meshes/so100/`, `meshes/so101/` | STL files for each model, including the SO101 wrist camera mount |

## Requirements

ROS 2 Kilted, Jazzy or Lyrical with `xacro`, and [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) (the `<ros2_control>` block references its plugin name; only needed for the actual hardware interface at runtime, not to expand the xacro).

## Running

There is no launch file here. Expand the xacro yourself, for example to check the model in RViz, or let `so_arm_control` do it at launch:

```bash
cd urdf
xacro so101/so101.urdf.xacro > /tmp/so101.urdf
xacro so100/so100.urdf.xacro > /tmp/so100.urdf
```

## Configuration

Pass these to `xacro` as `name:=value`. The launch files fill most of them in from this package's `config/urdf_config.yaml`; edit that file for your own arm. Rebuild the package after changing it, since the config is installed rather than linked.

| Argument | Default | Meaning |
|----------|---------|---------|
| `serial_port` | `/dev/ttySERVO` | Servo bus serial port |
| `baud_rate` | `1000000` | Servo bus baud rate |
| `use_mock` | `false` | Simulated motor responses instead of hardware (`sts_hardware_interface`'s own mock mode) |
| `use_sync_write` | `true` | Send all servo commands in one bus write |
| `shoulder_pan_motor_id` … `gripper_motor_id` | `1`–`6` | Per-joint servo IDs, in kinematic order |
| `arm_operating_mode`, `gripper_operating_mode` | `0`, `0` | Servo mode: `0` Position, `1` Velocity, `2` PWM/Effort |
| `<joint>_p_coefficient`, `_d_coefficient`, `_i_coefficient` | `14`, `24`, `0` | Per-joint Mode 0 PID, written to EEPROM on activate |
| `deadband` | `10` | Position insensitive-area (steps, one step is 0.088°); `urdf_config.yaml` sets 4, which held the SO101 without hunting. Raise it if a joint wobbles at rest |
| `shoulder_pan_lower`, `_upper`, `shoulder_lift_…`, `elbow_flex_…`, `wrist_flex_…`, `wrist_roll_…`, `gripper_…` (SO101) | the calibrated limits in `*.control.xacro` | Joint limits in rad: the URDF's own and, through `sts_hardware_interface`, the angle limits written to each servo's EEPROM at startup. Set them to what your calibration allows; a limit that is too tight stops a joint short of its target |
| `shoulder_pan_initial_position`, `shoulder_lift_…`, `elbow_flex_…`, `wrist_flex_…`, `wrist_roll_…` (SO101) | *(empty: omitted)* | Start pose in rad: the arm is sent there at startup instead of to zero (position mode only). Supplied by this package's `config/urdf_config.yaml` when its entries are uncommented; empty means zero |
| `ros2_control_hardware_type` | `real` | Hardware plugin: `real`, `mujoco` or `mock_components` |
| `mujoco_model`, `mujoco_headless` | `""`, `false` | `mujoco` only: the generated MJCF and whether to skip the viewer |
| `wrist_camera_urdf` | `true` | SO101 only: `false` omits the wrist camera mount/links/joints entirely |

Joint origins and colours are not arguments; they live in `*.common.xacro`. Edit that file to change them.

## Frames

```text
base_footprint
└── base_link
    └── shoulder_link ─ shoulder_pan_joint
        └── upper_arm_link ─ shoulder_lift_joint
            └── lower_arm_link ─ elbow_flex_joint
                └── wrist_link ─ wrist_flex_joint
                    └── gripper_link ─ wrist_roll_joint
                        ├── end_effector_link          ← fixed, teleop/IK target frame
                        ├── moving_jaw_link ─ gripper_joint
                        ├── wrist_camera_mount_link     ← SO101 + wrist_camera_urdf:=true only
                        │   └── wrist_camera_body_link
                        └── wrist_camera_frame          ← same condition, separate fixed joint off gripper_link
                            └── wrist_camera_optical_frame  ← REP-103 optical frame, used as the camera's frame_id
```

## Regenerating the pre-built URDFs

The checked-in `.urdf` files are the xacro's output with default arguments, with the `package://so_arm_description/` mesh URIs rewritten to paths relative to the file (`../../meshes/...`) so they open without a ROS install. After any xacro change, regenerate and commit them:

```bash
cd urdf
for m in so100 so101; do
  xacro $m/$m.urdf.xacro | sed 's|package://so_arm_description/|../../|g' > $m/$m.urdf
done
```

## Tests

```bash
pytest test -q
```

## Design

For both models the tests expand the xacro with its defaults and check the output is valid XML, every movable joint has valid limits, the `<ros2_control>` block covers exactly those joints, and every referenced mesh exists. They also check that `ros2_control_hardware_type` selects the right hardware plugin, that `arm_operating_mode`/`gripper_operating_mode:=2` (PWM) switches to an `effort` command interface, and that the checked-in `.urdf` files have not fallen behind the xacro (or contain a `package://` path).

The per-arm values (`config/urdf_config.yaml`) are kept out of the xacro so one file is all you edit for a different SO101 or SO100; the xacro's own defaults are the calibrated values of the arm this was built on.

# SO-ARM Description

URDF/xacro models of the SO-ARM100 family: SO100 and SO101, 5-DOF + gripper arms. The MuJoCo model (`so_arm_mujoco`) and the controllers and launch files (`so_arm_control`) are all generated from these files.

```mermaid
flowchart LR
    CFG["urdf_config.yaml<br/>your arm's values"] --> XACRO["xacro<br/>so101 or so100"]
    GEO["urdf, meshes<br/>geometry"] --> XACRO
    WR["Six-DOF wrist<br/>6dof:=true, so101 only"] -.-> XACRO
    XACRO --> URDF["robot_description<br/>URDF"]
    URDF --> CTRL["so_arm_control<br/>ros2_control, TF"]
    URDF --> MV["so_arm_moveit<br/>planning model"]
    URDF --> MJ["so_arm_mujoco<br/>simulation model"]
```

## Contents

| Path | Purpose |
|------|---------|
| `urdf/so100/so100.urdf.xacro`, `urdf/so101/so101.urdf.xacro` | Links, joints and the `<ros2_control>` block (built from the shared macros), plus the xacro arguments below |
| `urdf/common/so_arm.macros.xacro` | Macros shared by both models and the SO101 modules: mesh visual/collision, revolute joint, the STS `<hardware>` block and one STS `<ros2_control>` joint, and the two materials |
| `urdf/common/sts.args.xacro` | The xacro arguments both models share (serial port, motor IDs, PID, deadband, hardware type, MuJoCo options) |
| `config/urdf_config.yaml` | The values for the arguments below for your arm: serial port, motor IDs, PID coefficients, deadband, per-arm sections `so101:` and `so100:` (joint limits, start pose, SO101 speed caps). The one file to edit for a different arm |
| `urdf/*/*.control.xacro` | Hardware parameter defaults: serial port, motor IDs, PID coefficients, joint limits (what the arguments below fall back to) |
| `urdf/*/*.common.xacro` | Geometry constants: colours and joint origins (from onshape-to-robot calibration) |
| `urdf/so100/so100.urdf`, `urdf/so101/so101.urdf` | Pre-built plain URDFs (default arguments, wrist camera included) with mesh paths relative to the file, for tools that don't resolve `package://`; kept in sync by a test |
| `meshes/so100/`, `meshes/so101/` | STL files for each model, including the SO101 wrist camera mount |
| `meshes/so101/pgripper/` | STL files of the optional parallel gripper, with its licence and provenance |

## Requirements

ROS 2 Lyrical with `xacro`, and [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) (the `<ros2_control>` block references its plugin name; only needed for the actual hardware interface at runtime, not to expand the xacro).

## Running

There is no launch file here. Expand the xacro yourself, for example to check the model in RViz, or let `so_arm_control` do it at launch:

```bash
cd urdf
xacro so101/so101.urdf.xacro > /tmp/so101.urdf
xacro so100/so100.urdf.xacro > /tmp/so100.urdf
```

## Configuration

Pass these to `xacro` as `name:=value`. The launch files fill most of them in from this package's `config/urdf_config.yaml`; edit that file for your own arm. Keys at the top level apply to both arms; the `so101:` and `so100:` sections at the end hold what is specific to one arm (joint limits, start pose, and for the SO101 the speed caps), and the launch files merge the section of the chosen `model:=` over them (`so_arm_control.utilities.load_urdf_config`). Rebuild the package after changing it, since the config is installed rather than linked.

| Argument | Default | Meaning |
|----------|---------|---------|
| `serial_port` | `/dev/ttySERVO` | Servo bus serial port |
| `baud_rate` | `1000000` | Servo bus baud rate |
| `use_mock` | `false` | Simulated motor responses instead of hardware (`sts_hardware_interface`'s own mock mode) |
| `use_sync_write` | `true` | Send all servo commands in one bus write |
| `shoulder_pan_motor_id` … `gripper_motor_id` | `1`–`6` | Per-joint servo IDs, in kinematic order |
| `arm_operating_mode`, `gripper_operating_mode` | `0`, `0` | Servo mode: `0` Position, `1` Velocity, `2` PWM/Effort |
| `<joint>_p_coefficient`, `_d_coefficient`, `_i_coefficient` | `14`, `24`, `0` | Per-joint Mode 0 PID, written to EEPROM on activate |
| `<joint>_max_velocity_steps` (`shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`, `wrist_roll`, `gripper`, both arms; SO101 also `wrist_yaw` with `6dof`) | `65535` | Speed cap for the motor on that joint in steps/s (rpm × 4096 / 60). 65535 is the protocol maximum, so by default nothing is capped and the servo runs at its own speed. Type a lower value (for example 3072 = 45 rpm, the STS3215 at 12 V) only to cap a joint; it then caps every speed command to the servo, in position mode too. See [Speed cap per joint](#speed-cap-per-joint) |
| `<joint>_position_center_steps` (same joints; SO101 also `wrist_yaw` with `6dof`) | `2048` | The raw encoder step (0–4095) that is 0 rad on that joint, set per joint. Joint states and the joint limits are relative to it, and `sts_hardware_interface` writes the limits to each servo relative to it. See [Calibrating the joint centres](#calibrating-the-joint-centres) |
| `deadband` | `10` | Position insensitive-area (steps, one step is 0.088°); `urdf_config.yaml` sets 4, which held the SO101 without hunting. Raise it if a joint wobbles at rest |
| `shoulder_pan_lower`, `_upper`, `shoulder_lift_…`, `elbow_flex_…`, `wrist_flex_…`, `wrist_roll_…`, `gripper_…` (both arms; each has its own values in `urdf_config.yaml`) | the calibrated limits in `*.control.xacro` | Joint limits in rad: the URDF's own and, through `sts_hardware_interface`, the angle limits written to each servo's EEPROM at startup. Set them to what your calibration allows; a limit that is too tight stops a joint short of its target |
| `shoulder_pan_initial_position`, `shoulder_lift_…`, `elbow_flex_…`, `wrist_flex_…`, `wrist_roll_…` (both arms) | *(empty: omitted)* | Start pose in rad: the arm is sent there at startup instead of to zero (position mode only). Supplied by this package's `config/urdf_config.yaml`: set for the SO101, commented out for the SO100 (which starts at zero); empty means zero |
| `ros2_control_hardware_type` | `real` | Hardware plugin: `real`, `mujoco` or `mock_components` |
| `mujoco_model`, `mujoco_headless` | `""`, `false` | `mujoco` only: the generated MJCF and whether to skip the viewer |
| `wrist_camera_urdf` | `true` | SO101 only: `false` omits the wrist camera mount/links/joints entirely |

Joint origins and colours are not arguments; they live in `*.common.xacro`. Edit that file to change them.

### Stable device names (udev)

Real hardware (not `ros2_control_hardware_type:=mujoco`) expects the servo bus at a fixed `/dev/ttySERVO`, matching `serial_port`'s xacro default — not whatever `/dev/ttyUSB*`/`/dev/ttyACM*` name the kernel assigns on that boot. This repo doesn't bundle a udev rule; identify the adapter's vendor/product ID with `udevadm info -a -n /dev/ttyUSB0` (or `ttyACM0`) and add a rule like:

```
KERNEL=="ttyACM*", ATTRS{idVendor}=="xxxx", ATTRS{idProduct}=="xxxx", SYMLINK+="ttySERVO"
```

to `/etc/udev/rules.d/`, then `sudo udevadm control --reload-rules && sudo udevadm trigger` and reconnect the device.

### Speed cap per joint

The speed of each joint (both arms) is not capped: `<joint>_max_velocity_steps` defaults to 65535 steps/s, the protocol maximum, so the servo runs at its own speed. The values are set per joint in [`config/urdf_config.yaml`](config/urdf_config.yaml), so that STS motors of other models can share the bus later: type a lower value for one joint only if you want to cap its speed, for example `3072` (45 rpm, the STS3215 at 12 V) or `5120` (75 rpm, the STS3250). Only the joint you change differs.

Torque numbers are not arguments here and do not set a limit: the URDF effort limit stays the one constant `max_torque_nm`. The motors are identified by `sts_hardware_interface`, which reads each servo's model and firmware at start-up and logs them (see its README, "Mixed motor types on one bus"). The speed cap is for the real hardware only; the MuJoCo model has its own identified motor and is not changed by it.

## Frames

The arm is one kinematic chain from `base_link` to the gripper; `6dof:=true` inserts a wrist yaw joint and link before the roll.

```mermaid
flowchart LR
    B["base_link"] -->|"shoulder_pan_joint"| S["shoulder_link"]
    S -->|"shoulder_lift_joint"| U["upper_arm_link"]
    U -->|"elbow_flex_joint"| L["lower_arm_link"]
    L -->|"wrist_flex_joint"| W["wrist_link"]
    W -->|"wrist_roll_joint<br/>6dof:=false"| G["gripper_link"]
    W -.->|"wrist_yaw_joint<br/>6dof:=true"| Y["wrist_yaw_link<br/>6dof:=true"]
    Y -.->|"wrist_roll_joint<br/>6dof:=true"| G
```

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

### Optional SO101 six-DOF wrist

SO101 only: pass `6dof:=true` to replace the standard wrist with
[ts-flake's wrist-yaw design](https://makerworld.com/en/models/1913316-so101-arm-wrist-yaw-6dof).
The default (`false`) preserves the existing model. A ready-to-open version is
[`urdf/so101/so101_6dof.urdf`](urdf/so101/so101_6dof.urdf), with relative mesh paths.

```bash
xacro urdf/so101/so101.urdf.xacro 6dof:=true
```

The chain becomes `wrist_link` (replacement rear bracket) → `wrist_yaw_joint` →
`wrist_yaw_link` (front bracket and two servos) → `wrist_roll_joint` → `gripper_link`.
The stock arm, gripper, TCP and optional camera stay attached through that chain.
Yaw uses joint-frame +Z; roll retains the original -Z convention. With `6dof:=true`,
the defaults are yaw **5**, roll **6**, and gripper **7**. The normal arm keeps roll 5
and gripper 6. In `urdf_config.yaml`, use `wrist_yaw_motor_id`,
`wrist_roll_6dof_motor_id`, and `gripper_6dof_motor_id` for the modified arm's bus IDs.
Override `wrist_yaw_motor_id`,
`wrist_yaw_lower`/`upper` (defaults ±70°, supplied in radians),
`wrist_yaw_p_coefficient`/`d_coefficient`/`i_coefficient` (14/24/0), and
`wrist_yaw_initial_position` (empty) as needed. Its control interfaces follow
`arm_operating_mode`. Calibrate the new wrist's limits and motor directions on your arm.

The six-DOF variant caps yaw at ±70° and roll at ±150°. Wrist flex is capped at −1.65806
to +80°: the added yaw servo interferes with the forearm near the old +95° limit. The other
joints, including the gripper, have the normal SO-101 limits.
These caps apply to both URDF joint limits and the hardware-interface limits;
calibration arguments can narrow the envelope, but cannot widen it. The same values
are shared with the MuJoCo model through `so101.common.xacro`.

Control, bringup and MoveIt accept `6dof:=true` and select matching joint lists, IK,
record/replay and planning configuration. Use the same flag for separately launched
stacks. Standalone MuJoCo build/preview supports `--6dof`; see
[`so_arm_mujoco`](../so_arm_mujoco/README.md).

Mesh, frame and inertia provenance is recorded in
[`meshes/so101/6dof/README.md`](meshes/so101/6dof/README.md) and the main `so101.urdf.xacro`.


### Optional SO101 parallel gripper

`pgripper:=true` replaces the stock claw with the parallel jaw gripper of the Norma Core ElRobot
(`hardware/pgripper` in [norma-core/norma-core](https://github.com/norma-core/norma-core)): a rack and
pinion with two sliding jaws, driven by one STS3215 servo. It is SO101 only, independent of `6dof`
(use either, or both), and off by default. The geometry, the licence (Apache-2.0) and every
adaptation are in [`meshes/so101/pgripper/README.md`](meshes/so101/pgripper/README.md).

Ready-to-open versions, with relative mesh paths: [`urdf/so101/so101_pgripper.urdf`](urdf/so101/so101_pgripper.urdf) and, with the six-DOF wrist, [`urdf/so101/so101_6dof_pgripper.urdf`](urdf/so101/so101_6dof_pgripper.urdf).

```bash
xacro urdf/so101/so101.urdf.xacro pgripper:=true
xacro urdf/so101/so101.urdf.xacro pgripper:=true 6dof:=true wrist_camera_urdf:=false
```

The code is `urdf/so101/pgripper.module.xacro`, included by `so101.common.xacro`, in the same way as
`6dof.module.xacro`; `so101.urdf.xacro` keeps the stock gripper and calls the module's macros where
the parallel gripper goes. With `pgripper:=false` the output is unchanged.

- **Links:** `gripper_link` (base, covers and servo, in the stock `gripper_link` frame: `-Z` is the tool
  direction), `gripper_pinion_link`, `left_jaw_link` and `right_jaw_link`. `moving_jaw_link` is gone.
- **`gripper_joint`** is the pinion, still the one joint `ros2_control` drives. It is **0 when the jaws
  are fully open** (fingertips 50 mm apart) and closes as the angle grows, up to 2.17 rad, where the fingertips touch. That is the
  direction of the stock claw, where closed is the upper limit. The default limits follow the pinion;
  `gripper_lower` and `gripper_upper` still override them.
- **Jaws:** `left_jaw_joint` and `right_jaw_joint` are prismatic and mimic the pinion at 11.5 mm per
  radian (25 mm each at full travel). They are not in `ros2_control`.
- **Camera:** `wrist_camera_urdf:=true` adds the ElRobot 27 mm camera mount, which fits the Innomaker
  U20CAM-1080P, and the camera, under the same names as on the stock gripper
  (`wrist_camera_mount_link`, `wrist_camera_body_link`, `wrist_camera_frame` and
  `wrist_camera_optical_frame`); `wrist_camera_urdf:=false` leaves both out. The mount holds the
  camera straight along the tool, 62 mm off the axis, where the stock mount tilts it inward.
- **End effector:** `end_effector_link` stays on the axis at the stock depth.

This is the description only. The launch files, MoveIt, MuJoCo and teleop do not know the option yet,
and real hardware is **not** calibrated for it: `gripper_position_center_steps` is left at 2048, so the servo centre is
a pinion angle of 0, fully open. Check how the pinion sits on the servo horn and set the limits before
you drive a real gripper.

### SO101 mounting plate

The base sits on `meshes/so101/seeedstudio_mounting_plate_so101.stl`, the plate for the Seeed Studio
bus servo driver board. It is `STL/SO101/Individual/Seeedstudio_Mounting_Plate_SO101.stl` from
[TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (commit
`141aea7bcac2744d92998e30268c413202a56f96`, Apache-2.0), scaled by 0.001 (millimetres to metres)
and otherwise unmodified. It replaces the Waveshare plate (`WaveShare_Mounting_Plate_SO101.stl`),
and both come out of the same CAD frame: they have the same 51 x 42 x 7.6 mm footprint, bottom face
and top face, and a rigid fit of one onto the other gives a translation of at most 0.014 mm and a
rotation of 0.034 degrees. So the pose in `so101.urdf.xacro` and in the MuJoCo model is unchanged.
The plate is visual and collision geometry of `base_link` only.

## Regenerating the pre-built URDFs

The checked-in `.urdf` files are the xacro's output with default arguments, with the `package://so_arm_description/` mesh URIs rewritten to paths relative to the file (`../../meshes/...`) so they open without a ROS install. After any xacro change, regenerate and commit them:

```bash
cd urdf
for m in so100 so101; do
  xacro $m/$m.urdf.xacro | sed 's|package://so_arm_description/|../../|g' > $m/$m.urdf
done
xacro so101/so101.urdf.xacro 6dof:=true | sed 's|package://so_arm_description/|../../|g' > so101/so101_6dof.urdf
xacro so101/so101.urdf.xacro pgripper:=true | sed 's|package://so_arm_description/|../../|g' > so101/so101_pgripper.urdf
xacro so101/so101.urdf.xacro 6dof:=true pgripper:=true | sed 's|package://so_arm_description/|../../|g' > so101/so101_6dof_pgripper.urdf
```

## Tests

```bash
pytest test -q
```

## Calibrating the joint centres

`<joint>_position_center_steps` is the raw encoder step that is 0 rad on that joint, and it is a separate value for each joint: the joint limits are relative to it. The default is 2048, the middle of the encoder range. If your arm is not calibrated, set each joint's centre to where that joint really is at the pose you call zero:

1. Move the arm by hand to its zero pose (servo torque off).
2. Read each joint's raw position step (present position, 0–4095) with [STSLab](https://stslab.kamathrobotics.com) or a similar tool that shows the servo's data.
3. Put that number in `config/urdf_config.yaml` as the joint's `<joint>_position_center_steps`.
4. Rebuild this package (the config is installed, not linked), restart, and check that every joint reads about 0 rad at that pose.

Without such a tool, start the stack with the defaults, move the arm to its zero pose, read each joint's position `p` (rad) from `joint_states`, and use `2048 - round(p * 4096 / (2 * pi))`. The raw step runs opposite to the angle (REP-103), hence the minus sign.

The value must be 0–4095. Check the joint limits again afterwards: they are written to the servos relative to the new centre.

## Design

For both models the tests expand the xacro with its defaults and check the output is valid XML, every movable joint has valid limits, the `<ros2_control>` block covers exactly those joints, and every referenced mesh exists. They also check that `ros2_control_hardware_type` selects the right hardware plugin, that `arm_operating_mode`/`gripper_operating_mode:=2` (PWM) switches to an `effort` command interface, and that the checked-in `.urdf` files have not fallen behind the xacro (or contain a `package://` path).

The per-arm values (`config/urdf_config.yaml`) are kept out of the xacro so one file is all you edit for a different SO101 or SO100; the xacro's own defaults are the calibrated values of the arm this was built on.

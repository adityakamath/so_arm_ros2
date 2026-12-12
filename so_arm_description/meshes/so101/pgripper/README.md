# SO-101 parallel gripper meshes

Source: [norma-core/norma-core](https://github.com/norma-core/norma-core), the ElRobot parallel jaw
gripper in `hardware/pgripper`, commit `78dd9f3774f16d0be0f5c7409943dbabc0d4096e`.

License: Apache-2.0, see [LICENSE.txt](LICENSE.txt) (a copy of `hardware/pgripper/LICENSE`). The
upstream README says the gripper is compatible with the SO-101 and ElRobot arms and is driven by one
ST3215 (STS3215) servo.

Used for the `pgripper:=true` option of `so101.urdf.xacro` (`urdf/so101/pgripper.module.xacro`).

## What is here

| File | Part |
|---|---|
| `pgripper_base.stl` | Gripper base (`Gripper_Base`) |
| `pgripper_covers.stl` | The two base shields and the wiring bracket |
| `pgripper_servo.stl` | The gripper servo with its horn and idler horn |
| `pgripper_gear.stl` | The pinion (`Gripper Gear`) |
| `pgripper_jaw_a.stl`, `pgripper_jaw_b.stl` | The two jaws (`Gripper_Jaw`, both instances) |
| `pgripper_camera_mount.stl` | The 27 mm camera mount (`CameraMount_square_27mm`), for the Innomaker U20CAM-1080P |

## Adaptations

- The upstream `STEP/Gripper.stp` assembly was converted to meshes with OpenCascade (through
  [cascadio](https://github.com/mikedh/cascadio)); `scripts/extract_pgripper_meshes.py` repeats it.
- Every mesh is in metres and in the `gripper_link` frame of the stock SO-101 gripper: the
  `wrist_roll_joint` output plane is z = 0, -Z is the tool direction and the roll axis, and the
  gripper is turned so that the camera mount is on the +Y side, as the stock camera is. The pinion
  and the jaws are shifted to their own link frames (`gripper_pinion_link`, `left_jaw_link`,
  `right_jaw_link`), so the files are not the upstream STL files, which are in part frames.
- Parts that belong to one link are merged (the servo with its horn and idler horn; the shields with
  the wiring bracket). No triangle was changed otherwise.
- Joint data (jaws at 11.5 mm per radian, pinion range 0 to 2.2028 rad in the simulation) and the masses of the base,
  servo, gear and jaws are the values of the ElRobot simulation URDF
  (`hardware/elrobot/simulation/elrobot_follower.urdf`). The printed covers and the mount use the
  effective density of the base (infill included). Inertias come from the meshes; the servo and the
  mount are not watertight, so their convex hull is used, which overestimates a little.
- The wrist camera body is the existing SO-101 camera mesh (`../wrist_camera_so101_v1.stl`), whose board
  matches the 32 x 32 mm of the Innomaker U20CAM-1080P datasheet. The ElRobot's own camera model
  (`UVC_Camera` in the STEP assembly) is 33 x 30.5 mm and was not used. The stock mesh is seated on the
  mount with the lens along -Z, centred in the mount's square frame (X = 0, Y = 66.6 mm) and its back
  on the ElRobot camera's back plane. The ElRobot model cannot fix the pose better: fitting the two meshes gives 3 to 5 mm of error
  for every orientation. The optical frame keeps the stock relation to the camera body.

## Checks

- Registering the assembly base onto the base mesh of the ElRobot simulation gives a mean error of
  0.32 mm. The assembly gear and jaws land on their simulation meshes within 0.34 mm and 0.9 mm, so
  the assembly frame and the simulation frame agree. The simulation frame is tilted by about 1
  degree, which is CAD noise; the assembly frame, with exact axes, is used here.
- Open and closed: at a pinion angle of 0 the fingertips are 50 mm apart (fully open). In the self-collision
  model the fingertips first touch at 2.175 rad (25.0 mm of travel per jaw), so the upper limit is
  2.17 rad and not the simulation's 2.2028 rad. The closing direction matches the stock claw, where
  closed is the upper joint limit.

## Not checked

- Real hardware. `position_center_steps` stays 2048, so servo centre is a pinion angle of 0 (fully
  open); calibrate before driving a real gripper.
- The camera pose on the real mount.

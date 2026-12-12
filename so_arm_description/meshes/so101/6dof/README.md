# SO101 wrist yaw meshes

Source: [ts-flake/lerobot-xlerobot](https://github.com/ts-flake/lerobot-xlerobot/tree/9f0f4ac05842bac6a58aea1d906f056fb4c405a9/lerobot_robot_xlerobot/examples/simulation/so101_yaw),
revision `9f0f4ac05842bac6a58aea1d906f056fb4c405a9`.

`wrist_yaw_back.stl`, `wrist_yaw_front.stl` and `sts3215.stl` are unmodified
copies from that directory's `assets/`. Their coordinates are in metres.
The [MakerWorld design](https://makerworld.com/en/models/1913316-so101-arm-wrist-yaw-6dof)
is credited to ts-flake. No repository-level LICENSE file was present in the source tree;
this attribution does not relicense the upstream assets.

`so101.urdf.xacro` uses `so101_yaw.urdf`'s wrist mesh poses and inertials,
with the rear bracket expressed in the existing wrist frame using Rz(-pi/2).
The stock gripper frame is nominally Rz(pi) from upstream `gripper_fixed`;
the small upstream gripper calibration offset is omitted to retain the local stock zero.
The roll joint keeps the local -Z axis. Yaw uses upstream +Z. Full meshes provide
collision geometry, consistent with the existing arm.

## Checked wrist envelope

The shared caps in `so101.common.xacro` are yaw ±70° and wrist flex −1.65806 to
+80°. The roll has the normal SO-101 limits. The yaw/roll caps stay within the narrower upstream `so101_x`
intervals; the stock-length `so101_yaw` URDF has wider calibration ranges.
Triangle-mesh checks found bracket interference at +90° yaw and forearm/added-servo
interference near +90° wrist flex. The +80° cap gives at least 5° of margin from
the first collision in the 5° forearm sweep.

Reproduce the combined wrist/forearm/gripper/camera sweep, from this package:

```bash
python test/wrist_clearance.py --step-deg 5 --output /tmp/so101_clearance.json
```

Requires `numpy` and `coal` (the collision library used by Pinocchio). The checker uses
triangle BVHs rather than convex hulls and samples both exact limits, interior angles,
and three gripper openings. It removes only the mating horn/spline region for the two
servo-interface pairs; the adjacent housings and bracket meshes remain checked.

Recorded verification: 209,790 combined poses at a 5° grid (including exact endpoints)
produced no unintended triangle-mesh intersections. A separate MuJoCo forward-contact
sweep of 31,680 poses at a 10° grid produced no contacts with the model's declared
mechanical-interface exclusions active.

This verifies a sampled local envelope, including the stock wrist camera. It does not
prove clearance between samples or arbitrary shoulder/elbow poses, and does not model
cables or printing tolerances. Whole-arm self-collisions still require motion planning.

# Hiwonder NexArm Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.2.0 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a simplified robot description (MJCF) of the [Hiwonder NexArm](https://www.hiwonder.com/products/nexarm), a 5 DOF desktop arm with a parallel gripper. It is derived from the upstream URDF and meshes in [Hiwonder/NexArm](https://github.com/Hiwonder/NexArm) (commit `ff58207c0092644a5ffcf0223c53261ab9b46816`).

<p float="left">
  <img src="nexarm.png" width="400">
</p>

## URDF → MJCF derivation steps

1. Expanded `nexarm.urdf.xacro` and dropped Gazebo tags and the optional `camera_link` (Aurora930 Pro camera).
2. Loaded the URDF in MuJoCo with `<compiler discardvisual="false" balanceinertia="true" fusestatic="false" strippath="true"/>` and saved the MJCF.
3. Simplified the 5 largest STL meshes in MeshLab (30.2 MB to 7.6 MB).
4. Aligned `joint5` to `1 0 0` (0.35° tilt in the URDF). Modeled the gripper pinion (`gripper_base_link`) as a fixed part of `gripper_link` and coupled the two sliding jaws directly.
5. Replaced mesh collisions with fitted boxes and cylinders, excluding only `base_link` and `link1`.
6. Lowered the `joint3` upper limit from 0.30 to 0.21 rad so `link4` clears `link2`.
7. Weighed the assembled bare arm at 1.406 kg (0.464 kg in the URDF). Estimated individual link masses and inertias from CAD geometry, material densities, and servo datasheets.
8. Grouped joint and actuator settings into `<default>` classes (`hx65hm`, `hx30hm`, `hx12h`, `hx12h_gripper`) and switched to `implicitfast` with `cone="elliptic"` and `impratio="10"`.
9. Flipped `left_jaw_joint` to `0 -1 0`, coupled both jaws with an equality constraint and a split tendon, added 5 mm extra travel past closed, and modeled each fingertip pad with four boxes.
10. Fit arm actuator and friction parameters (`damping="0"`, masses fixed) on one bare arm using `mujoco.sysid` at 50 Hz in LeRobot bridge mode (shared per servo family, with a separate `frictionloss` on `joint3`). These are effective parameters for that controller mode, not raw motor specs. Gripper gains and force limits are not fitted on hardware, and grasp force was not measured.
11. Added `pinch` and `camera_mount_site`, dark anodized materials, a `home` keyframe, and `scene.xml`.

## License

This model is released under an [MIT License](LICENSE).

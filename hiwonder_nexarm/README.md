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
3. Simplified the five largest STL meshes using MeshLab's quadric edge collapse decimation, reducing the total mesh size from 30.2 MB to 7.6 MB. Clamped the bottom of `base_link` to `z = 0`.
4. Aligned `joint5` to `1 0 0` (0.35° tilt in the URDF). Modeled the gripper pinion (`gripper_base_link`) as a fixed part of `gripper_link`.
5. Replaced mesh collisions with boxes and cylinders. Used three boxes for each jaw and four for each fingertip pad. Excluded collisions between `base_link` and `link1`.
6. Lowered the `joint3` upper limit from 0.30 to 0.21 rad so `link4` clears `link2` at the home wrist angle. Widened `joint4` from `[-0.66, 1.57]` rad (upstream URDF limits with the optional Aurora930 camera and folded-pose base clearance) to `[-0.85, 3.34]` rad to match Hiwonder's bare-arm firmware servo range (`683..3413` ticks, center `1238`, `360°/4096`).
7. The bare arm weighed 1.406 kg compared to 0.464 kg in the URDF. Estimated link masses from the CAD geometry and material densities, modeling the servos as boxes with their datasheet masses (HX-65HM: 143.5 g, HX-30HM: 52 g, HX-12H: 36.3 g). Combined component inertias using the parallel axis theorem and assigned the remaining 53.9 g to `base_link`.
8. Grouped joint and actuator settings into `<default>` classes (`hx65hm`, `hx30hm`, `hx12h`, `hx12h_gripper`) and switched to `implicitfast` with `cone="elliptic"` and `impratio="10"`.
9. Flipped `left_jaw_joint` to `0 -1 0` and coupled the jaws with a joint equality constraint and a split tendon. Extended the actuator control range by 5 mm past closure to allow squeezing.
10. Fit arm actuator and friction parameters using `mujoco.sysid` on the physical arm at 50 Hz in LeRobot bridge mode. Kept link masses and inertias fixed and shared parameters across each servo family, except for `joint3` friction. The fitted values are specific to this controller mode. Gripper parameters were not fitted.
11. Added `pinch` and `camera_mount_site`, dark anodized materials, a `home` keyframe, and `scene.xml`.

## License

This model is released under an [MIT License](LICENSE).

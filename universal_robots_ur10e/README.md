# Universal Robots UR10e Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 2.3.3 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a simplified robot description (MJCF) of the
[UR10e](https://www.universal-robots.com/products/ur10-robot/) developed by
[Universal Robots](https://www.universal-robots.com/). It is derived from the
[publicly available URDF
description](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_e_description).

<p float="left">
  <img src="ur10e.png" width="400">
</p>

### URDF → MJCF derivation steps

1. Converted the DAE [mesh
   files](https://github.com/ros-industrial/universal_robot/tree/kinetic-devel/ur_e_description/meshes/ur10e/visual)
   to OBJ format using [Blender](https://www.blender.org/).
    - In this process, the Z axis of the joint that a link is connected to should point up.
2. Processed `.obj` files with [`obj2mjcf`](https://github.com/kevinzakka/obj2mjcf).
3. Added `<mujoco> <compiler discardvisual="false"/> </mujoco>` to the URDF's
   `<robot>` clause in order to preserve visual geometries.
4. Loaded the URDF into MuJoCo and saved a corresponding MJCF.
5. Added a tracking light to the base.
6. Manually edited the MJCF to extract common properties into the `<default>` section.
7. Manually edited colors to match UR10 colors.
8. Added position-controlled actuators and joint damping and armature. Note
   that these values have not been carefully tuned -- contributions are more
   than welcome to improve them.
9. Added home joint configuration as a `keyframe`.
10. Manually designed collision geometries to be as realistic as the UR10's shape.
11. Added `scene.xml`, which includes the robot, with a textured ground plane, skybox, and haze.
12. Replaced the mass, center of mass and inertia of the six arm links with
    Universal Robots' own values. The URDF above has the masses of the older UR10
    and models every link as a uniform cylinder. The new values come from the URDF
    of [Universal_Robots_ROS2_Description
    4.4.1](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/4.4.1)
    (`ur_type:=ur10e`), compiled with MuJoCo. Its link frames are rotated by
    multiples of 90° and shifted along the joint axes compared to the body frames
    here, so each inertial was transformed accordingly.

### Notes

Although the model is stable in the `scene.xml`, you might see unstable behavior when combined with
other models (i.e., Robotiq-2F85 gripper). Switching the integrator from `Euler` to `RK4` helps in
these cases.

## License

This model is released under a [BSD-3-Clause License](LICENSE).

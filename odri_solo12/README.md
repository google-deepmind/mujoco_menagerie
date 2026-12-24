# ODRI Solo-12 Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 2.3.3 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a simplified robot description (MJCF) of the
[Solo-12](https://github.com/open-dynamic-robot-initiative/open_robot_actuator_hardware/blob/master/mechanics/quadruped_robot_12dof_v1/README.md)
quadruped developed by the [Open Dynamic Robot
Initiative](https://open-dynamic-robot-initiative.github.io/) (New York
University and the Max Planck Institute for Intelligent Systems). Solo-12 is an
open-source, 2.5 kg, torque-controlled quadruped built from 12 identical
brushless actuator modules. It is derived from the [publicly available URDF
description](https://github.com/open-dynamic-robot-initiative/robot_properties_solo)
at commit `2201f454f4caffa0cad307fa8cbd1d64dd844008`.

<p float="left">
  <img src="solo12.png" width="400">
</p>

## URDF → MJCF derivation steps

1. Expanded `resources/xacro/solo12.urdf.xacro` to a plain URDF with `xacro`,
   using the STL meshes (`mesh_ext="stl"`).
2. Added `<mujoco> <compiler discardvisual="false" balanceinertia="true" fusestatic="false"/> </mujoco>`
   to the URDF's `<robot>` clause, loaded it into MuJoCo and saved the
   corresponding MJCF. Body frames, masses and inertias come from this export
   unchanged (total mass 2.501 kg).
3. Converted the STL visual meshes to OBJ with `trimesh`, keeping their
   original frames.
4. Added a `<freejoint/>` to the base and removed the massless `*_FOOT` bodies,
   replacing each with a `foot` sphere geom and a `*_foot` site on the lower leg
   at the same position.
5. Manually edited the MJCF to extract common properties into the `<default>`
   section and replaced the mesh collision geometry with primitives: a box for
   the base, capsules for the hips and upper and lower legs, and 17.5 mm spheres
   for the feet (matching the radius of the foot in the lower-leg mesh).
6. Set joint ranges from the hardware configuration in
   [`odri_control_interface/demos/config_solo12.yaml`](https://github.com/open-dynamic-robot-initiative/odri_control_interface/blob/main/demos/config_solo12.yaml)
   (HAA ±0.9 rad, HFE ±1.45 rad, KFE ±2.8 rad); the upstream URDF uses
   placeholder limits of ±10 rad.
7. Added torque-controlled `motor` actuators limited to ±2.7 Nm, computed from
   the motor torque constant (0.025 Nm/A), gear ratio (9) and the 12 A maximum
   current of the actuator module.
8. Set joint `armature` to 3.645e-4 kg m², the reflected rotor inertia
   (4.5e-6 kg m² × 9²) from `robot_properties_solo/config.py`.
9. Added an `imu` site at the base origin with gyro, accelerometer and
   orientation sensors.
10. Added a `home` keyframe matching the `standing` pose in
    [`example-robot-data`](https://github.com/Gepetto/example-robot-data/blob/master/robots/solo_description/srdf/solo.srdf).
11. Added `scene.xml` which includes the robot, with a textured groundplane,
    skybox, and haze.

## Known limitations

- Joint `damping` and `frictionloss` are not system-identified and are left at
  zero. The armature value comes from the manufacturer's rotor inertia, not from
  system identification.
- The joint ranges are the software safety limits used by the ODRI hardware
  interface, not mechanical stops.
- The motor velocity limit (80 rad/s) is not modeled.
- The exact IMU mounting position is not documented upstream; the `imu` site is
  placed at the base origin.

## License

This model is released under a [BSD-3-Clause License](LICENSE).

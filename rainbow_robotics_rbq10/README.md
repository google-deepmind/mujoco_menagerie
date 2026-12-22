# Rainbow Robotics RBQ-10 Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.2.0 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a robot description (MJCF) of the [RBQ-10](https://rainbowrobotics.github.io/RBQ/)
quadruped developed by [Rainbow Robotics](https://www.rainbow-robotics.com/). It is derived from the
[publicly available URDF description](https://github.com/RainbowRobotics/RBQ/blob/v1.2612.0/resources/urdf/rbq10.urdf)
in the [RBQ software package](https://github.com/RainbowRobotics/RBQ), release tag `v1.2612.0`
(commit [`f715f2e`](https://github.com/RainbowRobotics/RBQ/commit/f715f2e78b8244a3146bd765b933a6a6a6bab0aa)).

<p float="left">
  <img src="rbq10.png" width="400">
</p>

## URDF → MJCF derivation steps

All sources are from [RainbowRobotics/RBQ](https://github.com/RainbowRobotics/RBQ) at `v1.2612.0`
(`f715f2e78b8244a3146bd765b933a6a6a6bab0aa`).

1. Took [`resources/urdf/rbq10.urdf`](https://github.com/RainbowRobotics/RBQ/blob/v1.2612.0/resources/urdf/rbq10.urdf)
   and its STL meshes from
   [`resources/meshes/rbq`](https://github.com/RainbowRobotics/RBQ/tree/v1.2612.0/resources/meshes/rbq).
2. Added `<mujoco> <compiler meshdir="assets" discardvisual="false" balanceinertia="true" strippath="true"
   fusestatic="false"/> </mujoco>` to the URDF's `<robot>` clause (`fusestatic="false"` keeps the foot links).
3. Loaded the URDF with `mujoco.MjModel.from_xml_path` and exported it with `mujoco.mj_saveLastXML` (MuJoCo 4.1.0).
   Body names, body frames, joint frames and inertials (`diaginertia` + `quat`) are used as exported.
   Export noise below 1e-5 in the visual meshes' `quat` was rounded to zero.
4. Replaced each STL visual mesh with the OBJ of the same name from `resources/meshes/rbq` (the textured
   version of the same part) and its `*_skin.png` texture. Removed the 1 mm visual spheres of the foot links.
5. Replaced the URDF's box and cylinder collision geoms with the convex collision pieces from
   [`resources/meshes/rbq/collision`](https://github.com/RainbowRobotics/RBQ/tree/v1.2612.0/resources/meshes/rbq/collision)
   (renamed `<part>_<k>.obj` → `<part>_collision_<k>.obj`; trunk 15, thigh 2, calf 3, none on the hips). They are
   placed in the visual mesh frame, as in RBQ's simulator model
   [`resources/model/rbq/rbq.xml`](https://github.com/RainbowRobotics/RBQ/blob/v1.2612.0/resources/model/rbq/rbq.xml).
6. Kept the URDF's 3 cm foot collision spheres and moved them to `(-0.01, 0, -0.005)` in the foot frame, the
   position `rbq.xml` uses.
7. Added a `<freejoint/>` to the trunk, and extracted common properties into a `rbq10` default class.
8. Copied from `rbq.xml`: joint `armature` and `frictionloss`, contact classes (`rigid` shell, `foot` rubber),
   `<option>` values (with `integrator="implicitfast"` instead of `RK4`), the six body-fixed cameras (`BT0`–`BT3`,
   `FT0`, `RR0`; placed directly on the trunk with their camera-body pose) and the `imu` site. Added a `track_cam`.
9. Replaced the URDF's joint `actuatorfrcrange` with torque (`motor`) actuators with the same limits
   (±100 Nm abduction and hip, ±150 Nm knee), and added joint position, velocity and actuator-force sensors for
   the twelve joints, plus IMU (`framequat`, `gyro`, `accelerometer`) and frame position/velocity sensors on `imu`.
10. Added the `home` keyframe and `scene.xml`.

## Model notes

1. Body masses are the URDF's (trunk 16.758 kg, total 40.68 kg).
2. The twelve leg joints are driven by torque (`motor`) actuators. This matches the real robot, whose motor drives
   close the loop themselves: `tau = kp * (q_ref - q) + kd * (dq_ref - dq) + tau_ff`, with gains set per motion by
   the host. Run the same PD law in your controller and write the result to `ctrl`.
3. The torque limits are static. The real drives also derate torque with joint speed, which is not modeled here.
4. Rotor inertia is modeled with `armature`, and joint friction with `frictionloss`. Both are the values of RBQ's
   simulator model; they have not been system-identified for this package.
5. The collision pieces follow the real shape where the robot touches the world (belly, knees, shins down to the
   foot), so a stair edge cannot catch between them. Shell contacts use friction 0.45 (metal and plastic); foot
   contacts use hard-rubber values (friction 0.8) and take priority. `impratio` is raised to reduce slipping.
6. `scene.xml` includes the robot, with a textured groundplane, skybox, and haze.
7. The `home` keyframe is the standing posture of the RBQ-10 controller (hip pitch 46.5° hind / 45.5° front,
   knee −80° / −82°), with the feet 3 mm above the floor. The legs are torque-driven, so the robot holds this
   posture only under a PD controller (note 2); with `ctrl` at zero it sits down.

## License

This model is released under the [Apache-2.0 License](LICENSE).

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

The package has two models:

| Model | Scene | Description |
| --- | --- | --- |
| `rbq10.xml` | `scene.xml` | RBQ-10 with point feet (12 joints, 40.68 kg) |
| `rbq10_wheel.xml` | `scene_wheel.xml` | RBQ-10 with a driven wheel on each leg (16 joints, 51.02 kg) |

<p float="left">
  <img src="rbq10.png" width="400">
  <img src="rbq10_wheel.png" width="400">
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

### Wheeled variant (`rbq10_wheel.xml`)

All sources are from [RainbowRobotics/RBQ](https://github.com/RainbowRobotics/RBQ) at `v1.2612.1`
(`66c407d69870852de55c68b2548d5c636134cda6`). The steps are the ones above, with these differences:

1. Started from the wheeled robot's URDF,
   [`rbq_gazebo/resources/models/rbq10_wheel/rbq.urdf`](https://github.com/RainbowRobotics/RBQ/blob/v1.2612.1/rbq_simulator/rbq_gazebo/resources/models/rbq10_wheel/rbq.urdf),
   and its meshes in
   [`rbq_gazebo/resources/meshes/rbq`](https://github.com/RainbowRobotics/RBQ/tree/v1.2612.1/rbq_simulator/rbq_gazebo/resources/meshes/rbq).
   The trunk, hips and thighs are the same parts as in `rbq10.xml` and share its assets.
2. The calves and wheels use `calf_wheel_{left,right}.obj` and `wheel_{left,right}.obj` from
   [`resources/meshes/rbq`](https://github.com/RainbowRobotics/RBQ/tree/v1.2612.1/resources/meshes/rbq). They have
   no texture, so they use the URDF's colors. The calf collision pieces are
   `collision/calf_wheel_{left,right}_{0,1,2}.obj`.
3. Kept the URDF's wheel collision cylinder (radius 0.1025 m, width 0.03 m) and wheel effort limit (±40 Nm).
4. Copied the wheel joint `armature` and `frictionloss` from RBQ's simulator model
   [`resources/model/rbq/rbq_wheel.xml`](https://github.com/RainbowRobotics/RBQ/blob/v1.2612.1/resources/model/rbq/rbq_wheel.xml).
   The wheel contact uses the same friction (0.8) but `condim="3"` instead of `condim="6"`, so the wheels have no
   torsional or rolling friction.
5. Raised the calf mass from the URDF's 1.686 kg to 1.887 kg, so that calf and wheel together weigh 3.10 kg, the module
   mass in the robot's own configuration. The URDF is 0.20 kg per leg lighter. The wheel mass and the calf's center
   of mass are the URDF's; the calf inertia is scaled by the mass ratio (1.119).
6. Added joint position, velocity and actuator-force sensors for the four wheel joints as well (53 sensors in total).

## Model notes

1. Body masses are the URDF's (trunk 16.758 kg, total 40.68 kg). In `rbq10_wheel.xml` only the calf mass differs
   (see step 5 of the wheeled variant).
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
8. In `rbq10_wheel.xml` the wheels are torque-driven too, about +Y, so equal positive torque on all four drives the
   robot forward. Its `home` keyframe uses the same leg angles as `rbq10.xml`, with the lowest wheels 3 mm above the
   floor. The wheel parameters have not been system-identified for this package.

## License

This model is released under the [Apache-2.0 License](LICENSE).

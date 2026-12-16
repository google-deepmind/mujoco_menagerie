# MakerMods Metal Arm Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.1.3 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a robot description (MJCF) of the
[MakerMods](https://makermods.ai/) **Metal Arm**, a 6+1 DOF manipulator (six
revolute joints and a parallel-jaw gripper) driven by DaMiao quasi-direct-drive
motors over CAN. It is derived from MakerMods' own robot description package,
`metal_description`, which provides the URDF `metal_with_gripper.urdf` and the
STL meshes. The package is in
[makermods-robotics/metal-python-ros](https://github.com/makermods-robotics/metal-python-ros)
at commit `bccf3c82a21453a7b1784a94966456e16ff0f008`.

<p float="left">
  <img src="metal_arm.png" width="400">
</p>

## MJCF derivation steps

1. Added `<mujoco><compiler meshdir="assets" discardvisual="false" balanceinertia="true" strippath="true" fusestatic="false"/></mujoco>`
   to the URDF, loaded it with MuJoCo and saved the MJCF with `mj_saveLastXML`.
   Body frames, masses, centers of mass and diagonalized inertias are taken from
   that output unchanged. All inertias are positive definite and satisfy the
   triangle inequality. The total mass is 4.41 kg, 3.78 kg of it moving.
2. Kept the URDF link and joint names. `link7` and `link8` are the two fingers.
3. Converted the visual meshes to OBJ and decimated the three largest
   (`link1`, `link2`, `link3`) to 8,000 faces.
4. Replaced the mesh collision geometry with 29 primitives (boxes and
   cylinders) fitted to the visual meshes. Each finger has a box contact pad
   with higher friction and stiffer contact.
5. Added `visual` and `collision` default classes and one class per motor type.
   Position actuators carry `forcerange`, and `ctrlrange` equals the URDF joint
   limits.
6. Set `gravcomp="1"` on the moving links, because the hardware stack applies
   gravity torque feedforward. MuJoCo applies this compensation as an ideal body
   force outside the actuators' `forcerange`, so in saturated or heavy-payload
   studies the total joint torque can exceed the motor's peak.
7. Replaced the URDF `mimic` on the gripper with an `<equality joint>` and one
   `gripper` actuator, and flipped `joint7`'s axis so that both finger joints
   read the opening of one finger in meters (0 is closed, 0.05 is fully open).
8. Added an `attachment_site` on the `link6` flange (+Z out of the flange) and a
   `pinch` site between the fingertips.
9. Added a collision-free `home` keyframe with the gripper half open. The
   all-zero configuration is the folded rest pose of the hardware.
10. Excluded contacts between `base_link` and `link1`. `base_link` is welded to
    the world, so MuJoCo does not filter this parent-child pair. `link1` rotates
    on joint1 inside the J1 motor housing, and their geometry overlaps there.
11. Added `scene.xml` with a floor, skybox and light.

## Actuators and joint parameters

Joint limits come from the URDF. Motors: DM4340P on J1, DM6248P (48:1) on J2,
DM4340 on J3 and J4, and DM4310 on J5, J6 and the gripper.

| Joint | Motor | Force limit (N·m) | kp | kv | armature | damping | frictionloss |
| --- | --- | --- | --- | --- | --- | --- | --- |
| joint1 | DM4340P | ±27 | 300 | 5 | 0.032 | 0.5 | 0.2 |
| joint2 | DM6248P | ±97 | 490 | 5 | 0.1 | 1 | 0.3 |
| joint3 | DM4340 | ±27 | 490 | 5 | 0.032 | 0.5 | 0.2 |
| joint4 | DM4340 | ±27 | 400 | 3 | 0.032 | 0.5 | 0.2 |
| joint5 | DM4310 | ±7 | 20 | 0.5 | 0.0018 | 0.1 | 0.05 |
| joint6 | DM4310 | ±7 | 20 | 0.4 | 0.0018 | 0.1 | 0.05 |

- The force limit is the peak torque from DaMiao's datasheets for the DM4310
  (7 N·m), DM4340 (27 N·m) and DM6248P (97 N·m).
- kp and kv are MakerMods' hardware controller settings: the joint-space PD
  gains its controller sends to the motors in DaMiao MIT mode.
- Armature for the DM4340 and DM4310 is the reflected rotor inertia used for
  the same motors in [`i2rt_yam`](../i2rt_yam). The DM6248P value is an
  estimate scaled from rotor size and its 48:1 ratio.
- Damping and frictionloss are not system-identified.

The gripper motor drives both fingers through a nonlinear linkage that moves
about 102.5 mm of total stroke over 2.03 rad. The model treats it as linear,
25.2 mm of finger travel per motor radian. MakerMods' hardware controller gains
for the gripper (kp 20, kd 0.4), the DM4310 peak torque (7 N·m) and the rotor
inertia map through that ratio to the finger joint as follows:

- kp 31,500 N/m and kv 630 N·s/m.
- A ±278 N force limit, about 139 N per finger.
- 1.4 kg armature on each finger joint.

## Validation

With MuJoCo 4.1.0 and the default 2 ms timestep:

- No collision geometry dips below the floor, and there are no contacts at
  `qpos0` or `home`.
- Holding `home` for 5 s drifts less than 1e-10 rad, with no warnings.
- Each actuator, swept smoothly across its range from `home`, tracks to within
  0.07 rad. The two exceptions are joint2 and joint3, which stop on the floor or
  on the arm itself before their lower limit when the other joints are at
  `home`.
- The fingers stay within 0.3 mm of each other while the gripper opens and
  closes.
- Top-down grasps of 24 mm/30 g, 28 mm/60 g and 30 mm/100 g cubes lift each
  cube 97 to 98 mm of a commanded 100 mm and hold it for 3 s.

## License

MakerMods, the rights holder, releases this model and its meshes under the MIT
License. The `license` tag in the upstream ROS `package.xml` is a placeholder.
See [LICENSE](LICENSE).

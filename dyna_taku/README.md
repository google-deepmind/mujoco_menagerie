# dyna Taku Description (MJCF)

Updated model tested with MuJoCo 3.3.7 and 4.2.0.

## Overview

This package contains a simplified MuJoCo model of **Taku**, a mobile dual-arm
robot developed by **dyna robotics**, with DynaClaw grippers.

![Taku](taku.png)

The robot has four steered wheels, four waist joints, three head joints,
two seven-joint arms and parallel grippers, with 31 actuators.
Camera, lidar and IMU mounting frames are included.

Open `scene.xml` in MuJoCo; `taku.xml` contains the robot model and `home` keyframe.

## Derivation

Based on the existing MJCF model in
[dyna-robotics/dyna_robot_description at `afa6168`](https://github.com/dyna-robotics/dyna_robot_description/tree/afa6168/dyna_taku).
This package adapts that MJCF directly; it does not perform a new URDF conversion.

- Incorporate cleaned visual meshes, soft-touch shell colors and DynaClaw
  geometry from [source revision `b5687ce`](https://github.com/dyna-robotics/dyna_robot_description/tree/b5687ce57cbe727be90f9732f53a9c522196ea04).
  Preserve the reviewed physical link transforms, masses, inertias, joint limits,
  non-gripper actuator force limits and home keyframe.
- Use continuous pad/nail faces with box and capsule nail colliders, reducing
  each finger from 16 to 10 collision geoms. Preserve finger coupling and joint
  ranges; shift fingertip sites by approximately 0.595 mm to follow the calibrated
  visuals and colliders. Names remain unchanged.
- Split each wrist housing collider into two convex pieces and remove internal
  head yaw/pitch colliders that have no corresponding visual shell.
- Replace the solid base hull with separate convex hulls of the left, right and
  rear exterior shells plus the rear lidar, preserving the central U-shaped gap.
- Apply Menagerie XML formatting and defaults, inherit position control ranges
  from joint limits, and represent tool reference frames as sites.
- Adjust the `home` pose and position gains for stable initialization. These
  adjustments are simulation tuning, not measurements of the hardware. Folding
  position gains are `kp=5000`, `kv=200`; head-pitch gains are `kp=30`, `kv=1`.
  Force limits for those joints are unchanged and no gravity compensation is assumed.

Except for the finger transmission described below, joint `damping`, `armature`
and `frictionloss` values are inherited from the source;
their measurement provenance is not documented here. Actuator `kp` and `kv` values
are inherited or manually tuned for simulation. None of these parameters is
claimed to be system-identified or validated against hardware measurements.

## Gripper transmission

Finger dynamics follow [source revision `630223e`](https://github.com/dyna-robotics/dyna_robot_description/commit/630223e).
The fixed transmission approximation is 38.5 rad/m per finger, rounded down
from the minimum local CAD linkage ratio (38.5449 rad/m) over 0–34.5 mm of
opening. The actual linkage ratio varies with opening; the fixed ratio is not
an explicit linkage simulation.

Each actuator drives a fixed tendon with length `(q_rear - q_front) / 2`.
This preserves the per-finger command scale and splits the drive force equally
between opposing slides. The joint equality still synchronizes the fingers.
The tendon range supplies the inherited control range without adding a limit.

The motor's 7.5 N·m rated torque gives a 288.75 N actuator force cap, shared
between the coupled fingers (144.375 N per pad for an ideal symmetric static
grip). The motor stiffness of 15 N·m/rad maps to `kp=22233.75` N/m. Each slide
receives half the reflected drive inertia and Coulomb friction:
`armature=5.040` kg and `frictionloss=6.7375` N. Servo damping `kv=504` N·s/m
and slide damping of 182 N·s/m per finger retain the source's simulation-tuned
damping split. These are upstream engineering estimates and simulation tuning,
not hardware-validated gripping forces. Joint ranges, coupling, control units,
geometry and contact parameters are unchanged.
The arms retain `dampratio=1`; MuJoCo recomputes their effective servo damping
from the updated reflected inertia.

## Contact approximation

Green pads use sliding friction 1.5 and `solref="0.01 1"`; metal nails use
sliding friction 1.0 and `solref="0.003 1"`. Both use `condim=4`,
`solimp="0.95 0.99 0.001"` and torsional/rolling friction 0.005/0.0001.
Elliptic cones, `impratio=10` and tolerance 1e-10 reduce numerical creep.
These are provisional compliant contacts on rigid links, not deformable rubber
or hardware-calibrated material parameters. The solver changes apply globally.

With MuJoCo 4.2.0, both extracted hands held and released objects in eight
scenarios at 1 ms and 0.5 ms timesteps (32 runs): centered box, cylinder,
3 mm plate, offset box, tilted box, fingertip grasp, lateral sliding and
sliding across contact surfaces. All runs remained finite and warning-free.
Compared with the previous drive parameters, maximum hold-height drift fell
from 0.063 to 0.018 mm; peak contact penetration increased from 0.492 to
0.515 mm. A grounded 10-second home hold remained finite and warning-free.
These are limited CPU simulation regressions, not hardware force validation,
a full robot grasp benchmark or exhaustive collision validation.

## License

Copyright (c) 2026 dyna robotics.

This model, including its meshes and texture, is released under the
[Apache License 2.0](LICENSE).

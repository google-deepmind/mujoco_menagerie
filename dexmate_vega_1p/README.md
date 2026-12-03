# Dexmate Vega 1P Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.5 or later.

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for a full history of changes.

## Overview

The Vega 1P is a mobile manipulator with two seven-joint arms, a three-joint head, a three-joint torso, and two steerable drive wheels.

Open a scene to view the robot with a floor and lighting. For your own environment, start with the robot XML and keep the `assets/` folder beside it.

| | DexGripper S (default) | Bare wrists |
|---|---|---|
| Preview | [<img src="vega_1p.png" width="320" alt="Vega 1P with two parallel grippers">](vega_1p.png) | [<img src="vega_1p_bare.png" width="320" alt="Vega 1P with bare wrist flanges">](vega_1p_bare.png) |
| Scene | [scene.xml](scene.xml) | [scene_bare.xml](scene_bare.xml) |
| Robot XML | [vega_1p_gripper.xml](vega_1p_gripper.xml) | [vega_1p.xml](vega_1p.xml) |
| Control inputs (`model.nu`) | 40 (26 joint targets + 14 arm velocity feedforward) | 38 (24 joint targets + 14 arm velocity feedforward) |

## URDF source

These models are based on Dexmate’s robot descriptions from [dexmate-urdf 0.9.1](https://static.crates.io/crates/dexmate-urdf/dexmate-urdf-0.9.1.crate).

## Actuator parameters

The effective head, arm, and torso servo gains were identified from joint motion measured on Vega 1P hardware with its controller gains set to their defaults. Arm and wheel settings apply to both sides.

Dexmate’s control API dexcontrol compensates for gravity during moves. In the MJCF, `gravcomp="1"` offsets link weight, and `actuatorgravcomp="true"` counts the resulting torque toward each arm, head, and torso joint’s effort limit. On each arm joint, `actuatorfrcrange` limits the combined torque from the position servo, velocity feedforward, and gravity compensation. Offsetting link weight also reduces the load on the wheels.

| Joints | Position gain Kp (N·m/rad) | Velocity gain (N·m·s/rad) | Reference filter τ (s) | Command delay (ms) |
|---|---:|---:|---:|---:|
| Head J1, J3 | 400 | 4.5 | 0.195 | 19 |
| Head J2 | 50 | 1.6 | 0.000001 | 19 |
| Arm J1–J2 | 666 | 39.9 | 0.39 | 0 |
| Arm J3–J4 | 432 | 28.3 | 0.37 | 0 |
| Arm J5–J7 | 79 | 6 | 0.36 | 0 |
| DexGripper S jaw | 20 | 0.8 | 0.17 | 0 |
| Torso J1 | 24,600 | 1,270 | — | 24 |
| Torso J2–J3 | 28,000 | 1,530 | — | 24 |
| Wheel J1 (steering angle) | 130 | 7 | — | 0 |
| Wheel J2 (drive speed) | — | 10 | — | 0 |

Steering takes an angle in radians and limits torque to ±6 N·m. Drive takes signed tread speed in m/s. The servo converts it to wheel angular speed using a radius of 0.0872 m, applies the velocity gain to the angular-speed error, and limits torque to ±16 N·m.

## Hardware validation

The evaluation replayed commands recorded on a Vega 1P with unloaded DexGripper S grippers and default controller gains. The table gives root-mean-square error (RMSE) between simulation and hardware. Frequency-response errors cover tones with sufficient measured motion and signal quality.

| Error metric | Head | Arms | Torso | Grippers |
|---|---:|---:|---:|---:|
| Multisine position RMSE | 0.124° | 0.049° | 0.021° | 0.108° |
| Step transient position RMSE | 0.162° | 0.051° | 0.039° | 0.101° |
| Frequency-response magnitude RMSE | 0.87 dB | 1.41 dB | 0.90 dB | 7.75 dB |
| Frequency-response phase RMSE | 7.8° | 11.5° | 9.1° | 24.8° |

### Whole-body replay and chassis world pose

The robot performed three representative unloaded motions, with five trials per motion. Each open-loop replay started at the measured chassis pose. Chassis errors use OptiTrack as the reference and weight each motion equally.

| Overall RMSE | Joint angle | Chassis planar position | Chassis heading (yaw) |
|---|---:|---:|---:|
| All 15 trials | 0.209° | 12.62 mm | 3.68° |

## License

The model and meshes are distributed under the Apache License 2.0. [LICENSE](LICENSE)

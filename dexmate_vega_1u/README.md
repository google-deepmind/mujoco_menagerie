# Dexmate Vega 1U Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.5 or later.

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for a full history of changes.

## Overview

The Vega 1U mounts two seven-joint arms and a three-joint head on a floor-mounted stand.

Open a scene to view the robot with a floor and lighting. For your own environment, start with the robot XML and keep the `assets/` folder beside it.

| | DexGripper S (default) | Bare wrists |
|---|---|---|
| Preview | [<img src="vega_1u.png" width="320" alt="Vega 1U with two parallel grippers">](vega_1u.png) | [<img src="vega_1u_bare.png" width="320" alt="Vega 1U with bare wrist flanges">](vega_1u_bare.png) |
| Scene | [scene.xml](scene.xml) | [scene_bare.xml](scene_bare.xml) |
| Robot XML | [vega_1u_gripper.xml](vega_1u_gripper.xml) | [vega_1u.xml](vega_1u.xml) |
| Control inputs (`model.nu`) | 33 (19 joint targets + 14 arm velocity feedforward) | 31 (17 joint targets + 14 arm velocity feedforward) |

## URDF source

These models are based on Dexmate’s robot descriptions from [dexmate-urdf 0.9.1](https://static.crates.io/crates/dexmate-urdf/dexmate-urdf-0.9.1.crate).

## Actuator parameters

Vega 1U and Vega 1P use the same head and arm actuators. Their effective servo gains were identified from joint motion measured on Vega 1P hardware with its controller gains set to their defaults. Arm settings apply to both sides.

Dexmate’s control API compensates for gravity during moves. In the MJCF, `gravcomp="1"` offsets link weight, and `actuatorgravcomp="true"` counts the resulting torque toward each arm and head joint’s effort limit. On each arm joint, `actuatorfrcrange` limits the combined torque from the position servo, velocity feedforward, and gravity compensation. Offsetting link weight also reduces the load on the fixed stand.

| Joints | Kp (N·m/rad) | Velocity gain (N·m·s/rad) | Reference filter τ (s) | Command delay (ms) |
|---|---:|---:|---:|---:|
| Head J1, J3 | 400 | 4.5 | 0.195 | 19 |
| Head J2 | 50 | 1.6 | 0.000001 | 19 |
| Arm J1–J2 | 666 | 39.9 | 0.39 | 0 |
| Arm J3–J4 | 432 | 28.3 | 0.37 | 0 |
| Arm J5–J7 | 79 | 6 | 0.36 | 0 |
| DexGripper S jaw | 20 | 0.8 | 0.17 | 0 |

## Hardware reference measurements (Vega 1P)

The table gives reference root-mean-square errors (RMSE) from recordings on a Vega 1P with unloaded DexGripper S grippers at default controller gains. Frequency-response errors cover tones with sufficient measured motion and signal quality.

| Error metric | Head | Arms | Grippers |
|---|---:|---:|---:|
| Multisine position RMSE | 0.124° | 0.049° | 0.108° |
| Step transient position RMSE | 0.162° | 0.051° | 0.101° |
| Frequency-response magnitude RMSE | 0.87 dB | 1.41 dB | 7.75 dB |
| Frequency-response phase RMSE | 7.8° | 11.5° | 24.8° |

## License

The model and meshes are distributed under the Apache License 2.0. [LICENSE](LICENSE)

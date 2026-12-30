# Changelog – Unitree H1 Description

All notable changes to this model will be documented in this file.

## [2026-11-30]

- Updated link masses, centers of mass, and inertias to match the current upstream URDF
  ([unitree_ros@34e7506](https://github.com/unitreerobotics/unitree_ros/blob/34e7506/robots/h1_description/urdf/h1.urdf)).
  Total mass goes from 51.4 kg to 59.3 kg.
- Widened the hip pitch range from [-1.57, 1.57] to [-3.14, 2.53] rad to match the upstream URDF and
  `unitree_mujoco`.

## [2026-11-01]

- Moved lights from robot XML to scene XML.

## [2023-11-06]
- Initial release.

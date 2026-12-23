# Changelog – Low-Cost Robot Arm Description

All notable changes to this model will be documented in this file.

## [2026-12-18]
- Replace Franka-scale actuator `forcerange` (`±87 N·m` / `±12 N·m`) and joint `armature` (`0.5`) / `frictionloss` (`0.2`) placeholders with separate `xl430` (`base_rotation`, `pitch`: `±1.5 N·m`, `armature="0.0045"`) and `xl330` (`elbow`, `wrist_pitch`, `wrist_roll`, `gripper`: `±0.52 N·m`, `armature="0.0018"`) default classes, tuned damping, frictionloss, and critically damped PD gains (`dampratio="1"`).

## [2024-11-25]
- Initial release.

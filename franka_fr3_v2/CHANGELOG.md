# Changelog – Franka Robotics FR3 Description

All notable changes to this model will be documented in this file.

## [2026-12-28]
- Set the integrator to `implicitfast`, as in `franka_fr3`.

## [2026-11-02]
- Migrate legacy joint `actuatorfrcrange` to actuator `forcerange`.

## [2026-10-05]
- Update joint position limits to match the current Franka specification. The previous
  values predate Franka system image 5.9.0, which widened the limits (see libfranka 0.18.0
  and `franka_description` >= 1.1.0).

## [2025-07-21]
- Added the fr3_v2 meshes, xml, etc.

# Changelog – YAM Description

All notable changes to this model will be documented in this file.

## [2026-12-30]

- Updated the `joint1`, `joint3` and `joint4` ranges in [`yam.xml`](yam.xml) to
  I2RT's current values, which [`yam_linear_4310.xml`](yam_linear_4310.xml)
  already uses for the same arm.

## [2026-10-30]

- Removed spotlight from robot spec.

## [2026-10-02]

- Added [`yam_linear_4310.xml`](yam_linear_4310.xml) and
  [`scene_linear_4310.xml`](scene_linear_4310.xml) for the YAM / YAM Pro with
  I2RT's `linear_4310` linear gripper and wrist-mounted Intel RealSense D405
  camera. Includes mesh-fitted finger collision primitives, hardware-matched
  actuator gains, and a 5 mm squeeze range past the closed stop.

## [2025-05-19]

- Initial release.

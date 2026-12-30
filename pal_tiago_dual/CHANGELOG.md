# Changelog – TIAGo++ Description

All notable changes to this model will be documented in this file.

## [2026-12-23]
- Fixed the range of `arm_right_3_joint`, which was that of the single-arm TIAGo (-3.53429 to 1.5708 rad). It is now -0.785398 to 3.92699 rad, as in the TIAGo++ URDF and for `arm_left_3_joint`. The `ctrlrange` of its position actuator follows the joint range.

## [2026-11-02]
- Migrate legacy joint `actuatorfrcrange` to actuator `forcerange`.

## [2024-09-06]
- Initial release.

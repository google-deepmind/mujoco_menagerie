# Changelog – Berkeley Humanoid Description

All notable changes to this model will be documented in this file.

## [2026-12-31]
- Use the knee (`kfe`) values from the IsaacLab training code: `kp` 15, `kv` 1.5, `armature` 0.01215 and `frictionloss` 0.8. The class had the ankle (`ffe`) values, so the knees gave way under the robot's weight.

## [2026-11-02]
- Migrate legacy joint `actuatorfrcrange` to actuator `forcerange`.

## [2026-11-01]

- Moved lights from robot XML to scene XML.

## [2024-12-06]
- Initial release.

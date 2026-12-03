# Changelog – SO101 Description

All notable changes to this model will be documented in this file.

## [2026-11-29]

- Add a `home` keyframe at the calibration zero pose (`qpos0`), which is contact-free and holds under gravity.

## [2026-09-27]

- Fix the `wrist_roll` joint range upper limit to match the source and the actuator `ctrlrange`.

## [2026-09-18]

- Add camera mount PCB board to SO101 XML and move wrist_cam forward so that it's not obstructed by the PCB board.

## [2025-12-18]

- Initial release.

# Changelog – ANYmal C Description

All notable changes to this model will be documented in this file.

## [2026-12-23]

- Fixed the inertial of the base in anymal_c.xml and anymal_c_mjx.xml, which was the same as in anymal_b.xml. The base now
  has the mass, center of mass and inertia of the ANYmal C URDF. Its mass goes from 19.20 kg to 26.37 kg and the total
  mass from 44.97 kg to 52.13 kg.

## [2026-12-22]

- Added ctrl to the standing keyframe in anymal_c_mjx.xml so the position actuators target the keyframe joint angles instead of 0 when the keyframe is loaded.

## [2026-11-01]

- Moved lights from robot XML to scene XML.

## [2022-09-07]
- Initial release.

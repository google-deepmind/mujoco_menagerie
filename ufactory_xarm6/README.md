# UFACTORY xArm 6 Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.2.0 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a simplified robot description (MJCF) of the
[UFACTORY xArm 6](https://www.ufactory.cc/xarm-collaborative-robot/) 6-DoF
collaborative robot arm (bare arm and tool flange, without a gripper). It is
derived from UFACTORY's publicly available
[`xarm_ros2`](https://github.com/xArm-Developer/xarm_ros2/tree/d837f2e17f7f36043103b367fca3af8172626245/xarm_description)
description (commit `d837f2e17f7f36043103b367fca3af8172626245`).

<p float="left">
  <img src="xarm6.png" width="400">
</p>

## URDF → MJCF derivation steps

1. Expanded `xarm_description/urdf/xarm6/xarm6.urdf.xacro` from
   [xArm-Developer/xarm_ros2](https://github.com/xArm-Developer/xarm_ros2/tree/d837f2e17f7f36043103b367fca3af8172626245)
   with `model_num=0`, no prefix, `mesh_suffix=stl`, default joint limits
   (`limited=false`), `xarm6_default_kinematics.yaml`,
   `xarm6_type6_HT_BR2.yaml` inertias, and `config/xarm6/joint_limits.yaml`.
   This is a nominal description, not a serial-number-specific calibration.
2. Added `<mujoco> <compiler meshdir="assets" discardvisual="false"
   balanceinertia="true" fusestatic="false" strippath="true"/> </mujoco>` to
   the URDF `<robot>` block, loaded it with `mujoco.MjModel.from_xml_path`, and
   exported the canonical body transforms and diagonal inertias
   (`diaginertia` + `quat`) with `mujoco.mj_saveLastXML`.
3. Dropped sub-`1e-15` mesh placement noise and identity quaternions emitted by
   the URDF exporter. Copied the eight unmodified UFACTORY STL meshes into
   `assets/`: `link_base.stl` and `link1.stl`–`link6.stl` from
   `meshes/xarm6/visual/`, plus `meshes/end_tool/collision/end_tool.stl` for
   the flange collision geom.
4. Extracted shared properties into `<default class="xarm6">` with `visual`
   (`group="2"`, non-colliding) and `collision` (`group="3"`, `mass="0"`)
   sub-classes, and matched UFACTORY's `common.material.xacro` `white` and
   `silver` materials. No `<contact><exclude>` entries are needed because
   `link_base` and `link1` maintain positive clearance (+0.2 mm) over the
   full `joint1` range.
5. Enabled `gravcomp="1"` on `link1`–`link6` to reflect the real arm's onboard
   gravity compensation, and added a single `attachment_site` at the origin of
   `link6` (matching UFACTORY's bare-arm `link_eef`, `+Z` out of the flange).
6. Added six `<position>` actuators using the URDF `max_effort` limits as
   `forcerange` (`±163.2` N·m for joints 1–2, `±81.6` N·m for joints 3–4,
   `±30.6` N·m for joints 5–6) with `inheritrange="1"` and `dampratio="1"`.
   Joint `armature` (`0.1`), actuator `kp` (`1500` / `1000` / `500`), and
   `dampratio="1"` are simulation tuning, not system-identified controller
   parameters. Joint `damping="1"` and `frictionloss="1"` come from the
   upstream URDF `<dynamics>` defaults (not system-identified) and act
   additively with `dampratio="1"`. Vendor joint velocity limits are not
   enforced by the position actuators.
7. Added a collision-free `home` keyframe (`0 0 -1.5708 0 1.5708 0`, flange
   pointing `-Z`) and `scene.xml` with a textured groundplane, skybox, and
   static directional light.

## License

This model is released under a [BSD-3-Clause License](LICENSE).

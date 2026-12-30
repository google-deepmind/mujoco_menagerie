# Low-Cost Robot Arm (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.1.6 or later.

## Overview

This package contains a simplified robot description (MJCF) of the **Low-Cost Robot Arm** developed originally by [Alexander Koch](https://github.com/AlexanderKoch-Koch/low_cost_robot/tree/main) and updated by [HuggingFace LeRobot Team](https://github.com/jess-moss/koch-v1-1/tree/main) with the name **Kochv1.1**. It is derived from the [publicly available URDF description](https://github.com/s1lent4gnt/koch-v1-1/blob/main/simulation/follower.urdf).

<p float="left">
  <img src="low_cost_robot_arm.png" width="400">
</p>

## URDF → MJCF derivation steps

1. Added `<mujoco><compiler discardvisual="false" strippath="false"/></mujoco>` to the URDF’s `<robot>` element to preserve visual geometries.
2. Loaded the URDF into MuJoCo and saved it as a corresponding MJCF.
3. Manually edited the MJCF to extract shared properties into the `<default>` section.
4. Edited original meshes: extracted servos into separate files, manually created convex collision meshes for the gripper fingers using [obj2mjcf](https://github.com/kevinzakka/obj2mjcf/tree/main).
5. Added extra box-shaped collision geoms to the gripper fingers tip for additional contact points.
6. Added an `exclude` clause to prevent collisions between `base_link` and `shoulder_rotation`.
7. Added approximate joint limits.
8. Added position-controlled actuators.
9. Added `impratio="10"` and `cone="elliptic"` attributes for improved no-slip behavior.
10. Created `scene.xml` to include the robot, along with a textured ground plane, skybox, and haze.

## Actuator & joint parameters

The Koch v1.1 follower arm uses two ROBOTIS DYNAMIXEL actuator families:

- **`base_rotation`, `pitch` ([XL430-W250-T](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/), 12 V bus):** `forcerange="±1.5 N·m"` matches the ROBOTIS e-Manual 12 V stall torque specification, and `damping="0.235"` approximates the back-EMF speed–torque slope (`1.5 N·m / 6.39 rad/s` at 61 rpm no-load speed). Joint `armature="0.0045"`, `frictionloss="0.015"`, and PD gains (`kp="40"`, `dampratio="1"`) are heuristic estimates rather than bench system-identification fits for this arm.
- **`elbow`, `wrist_pitch`, `wrist_roll`, `gripper` ([XL330-M288-T](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/), 5 V bus):** `forcerange="±0.52 N·m"` matches the ROBOTIS e-Manual 5 V stall torque specification. Joint `armature="0.0018"`, `damping="0.053"`, and `frictionloss="0.012"` follow published XL330-M288-T system-identification values ([`microduck_rl`](https://github.com/pollen-robotics/microduck_rl/blob/develop/src/mjlab_microduck/robot/microduck/joints_properties.xml) / [`bam`](https://github.com/Rhoban/bam/blob/main/bam/params/xl330/m6.json)); PD gains (`kp="15"`, `dampratio="1"`) are heuristic estimates.

## License

This model is released under an [Apache-2.0 License](LICENSE).

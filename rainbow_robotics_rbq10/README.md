# Rainbow Robotics RBQ-10 Description (MJCF)

> [!IMPORTANT]
> Requires MuJoCo 3.2.0 or later.

## Changelog

See [CHANGELOG.md](./CHANGELOG.md) for a full history of changes.

## Overview

This package contains a robot description (MJCF) of the [RBQ-10](https://rainbowrobotics.github.io/RBQ/)
quadruped developed by [Rainbow Robotics](https://www.rainbow-robotics.com/). It is derived from the
MJCF model that ships with the [RBQ software package](https://github.com/RainbowRobotics/RBQ/tree/main/resources/model),
which Rainbow Robotics uses for its own simulator.

<p float="left">
  <img src="rbq10.png" width="400">
</p>

## Model notes

1. Body masses and joint limits are the values the RBQ-10 controller uses (trunk 16.758 kg, total 40.68 kg).
2. The twelve leg joints are driven by torque (`motor`) actuators, limited to ±100 Nm (abduction, hip) and
   ±150 Nm (knee). This matches the real robot, whose motor drives close the loop themselves:
   `tau = kp * (q_ref - q) + kd * (dq_ref - dq) + tau_ff`, with gains set per motion by the host. Run the same
   PD law in your controller and write the result to `ctrl`.
3. The limits are static. The real drives also derate torque with joint speed, which is not modeled here.
4. Rotor inertia is modeled with `armature`, and joint friction with `frictionloss`.
5. Collisions use convex pieces cut from the visual meshes (trunk 15, thigh 2, calf 3, none on the hips) and spheres
   on the feet. The pieces follow the real shape where the robot touches the world (belly, knees, shins down to the
   foot), so a stair edge cannot catch between them. Shell contacts use friction 0.45 (metal and plastic); foot
   contacts use hard-rubber values (friction 0.8) and take priority. `impratio` is raised to reduce slipping.
6. The base has a `<freejoint/>`. Six body-fixed cameras (`BT0`–`BT3`, `FT0`, `RR0`) and joint position
   sensors are included.
7. `scene.xml` includes the robot, with a textured groundplane, skybox, and haze.
8. The `home` keyframe is the standing posture of the RBQ-10 controller (hip pitch 46.5° hind / 45.5° front,
   knee −80° / −82°), with the feet 3 mm above the floor. The legs are torque-driven, so the robot holds this
   posture only under a PD controller (note 2); with `ctrl` at zero it sits down.

## License

This model is released under the [Apache-2.0 License](LICENSE).

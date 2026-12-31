# 2026–2027 Override

Team 33111A’s VEX V5 code for Override, the 2026–2027 VEX V5 Robotics Competition game. [Official game overview](https://www.vexrobotics.com/v5/competition)

## Robot software

- **Driver control** — Arcade and tank drive, intake, and pneumatic loader and descore controls. [Teleop code](src/teleop/teleop.cpp)
- **Brain screen** — Select and confirm an autonomous route on the V5 Brain, view the robot’s position and pose history, and check motor health. [Brain UI](src/ui/ui.cpp)
- **Odometry** — LemLib tracks robot position and heading.
- **Autonomous** — The selector has red and blue route slots. The routine bodies on `main` are placeholders. [Autonomous code](src/autonomous/autonomous.cpp)

## Beta features

- [AI Vision](src/beta/ai_vision.cpp) and [odometry fusion](src/beta/odom_fusion.cpp) use field AprilTags to correct the robot pose. Robot startup leaves the vision task off.
- [PID testing](src/beta/pid_test.cpp), including [chained motion tests](src/beta/pid_chain.cpp), is off by default. Set `PID_TEST_ENABLED` to `true` in [src/main.cpp](src/main.cpp) to enable it.

## Build and upload

The [project configuration](project.pros) uses PROS kernel 4.2.2, LemLib 0.5.6, and LVGL 9.2.0. Open the repository folder with [PROS for V5](https://pros.cs.purdue.edu/).

Build from the repository root, then connect the V5 Brain and upload.

```sh
pros make
pros upload
```

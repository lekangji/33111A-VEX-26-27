# 2026–2027 Override

Team 33111A’s VEX V5 code for Override, the 2026–2027 VEX V5 Robotics Competition game. [Official game overview](https://www.vexrobotics.com/v5/competition)

## Robot software

- **Driver control** — Arcade and tank drive, intake, and pneumatic loader and descore controls. [Driver code](src/driver/driver.cpp)
- **Brain screen** — Select and confirm an autonomous route on the V5 Brain, view the robot’s position and pose history, and check motor health. [Brain UI](src/ui/ui.cpp)
- **Odometry and vision** — LemLib tracks robot position and heading. The V5 AI Vision Sensor reads field AprilTags for odometry correction. [AI Vision](src/autonomous/ai_vision.cpp) · [Odometry fusion](src/autonomous/odom_fusion.cpp)
- **Autonomous** — The selector has red and blue route slots. The routine bodies on `main` are placeholders. [Autonomous code](src/autonomous/autonomous.cpp)

## Build and upload

The [project configuration](project.pros) uses PROS kernel 4.2.2, LemLib 0.5.6, and LVGL 9.2.0. Open the repository folder with [PROS for V5](https://pros.cs.purdue.edu/).

Build from the repository root, then connect the V5 Brain and upload.

```sh
pros make
pros upload
```

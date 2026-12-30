#pragma once

#include "lemlib/api.hpp"  // https://lemlib.readthedocs.io/en/stable/index.html
#include "main.h"

/*### ENUMS ###*/
#pragma region ENUMS
enum class DriveMode {
    TANK,
    ARCADE
};

enum class IntakeMode {
    OFF,
    FORWARD,
    REVERSE
};

enum class ClawState {
    OFF,
    RUNNING,
    CAUGHT
};

enum class LiftInput {
    IDLE,
    RAISE,
    LOWER,
    BRAKE
};

enum class DeploymentPhase {
    IDLE,
    REVERSING_CLAW,
    RAISING_LIFT,
    RETURNING_WRIST
};

struct RumbleEvent {
    int timeMs;           // remaining match time to trigger
    const char* pattern;  // rumble pattern
    bool triggered;       // has it fired already
};

struct MotorEntry {
    int port;
    const char* name;
};
#pragma endregion

/*### HARDWARE ###*/
#pragma region HARDWARE
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;

extern pros::Motor intake;
extern pros::MotorGroup lift;
extern pros::Motor wrist;
extern pros::Motor claw;

extern pros::Optical optical;
extern const int OPTICAL_INTEGRATION_TIME;
extern pros::Imu inertial;
extern pros::Rotation horizontalEncoder;

extern MotorEntry motors[];
extern const int NUM_MOTORS;

extern lemlib::Chassis chassis;
extern pros::Controller controller;
#pragma endregion

/*### GLOBAL CONSTANTS ###*/
#pragma region GLOBAL CONSTANTS
extern const bool CONTROLLER_DISPLAY_ENABLED;  // whether controller display task is enabled
extern const bool MACROS_ENABLED;

extern const int LOOP_DELAY;  // loop delay in milliseconds
#pragma endregion

/*### CONTROLLER ###*/
#pragma region CONTROLLER
extern const double MATCH_LENGTH_MS;        // 1:45 match
extern const int MOTOR_OVERHEAT_THRESHOLD;  // 55 Celsius is the thresh, 50 is safe (https://www.vexforum.com/t/v5-overheating-threshold/64984/2)

// Controller Rumbles
extern RumbleEvent rumbles[];
extern const int NUM_RUMBLES;
#pragma endregion

/*### GLOBAL VARIABLES ###*/
#pragma region GLOBAL VARIABLES
// Drivetrain
extern DriveMode driveMode;  // default drive mode

// Hardware
extern IntakeMode intakeMode;
extern DeploymentPhase deployment;

extern bool macroInProgress;  // whether an teleop macro is currently running,
#pragma endregion

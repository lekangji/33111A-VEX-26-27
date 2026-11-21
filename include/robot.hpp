#pragma once

#include "main.h"

#include "lemlib/api.hpp"  // https://lemlib.readthedocs.io/en/stable/index.html

#pragma region ENUMS  /*### ENUMS ###*/
enum class DriveMode {
    TANK,
    ARCADE
};

enum class IntakeMode {
    OFF,
    FORWARD,
    REVERSE,
    HIGH_GOAL,
    MIDDLE_GOAL,
    LOW_GOAL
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

#pragma region HARDWARE  /*### HARDWARE ###*/
extern pros::adi::DigitalOut loaderSolenoid;
extern pros::adi::DigitalOut descoreSolenoid;
extern pros::adi::DigitalOut middleGoalSolenoid;

extern pros::Imu inertial;

extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;

extern pros::Motor intake;
extern pros::Motor topRoller;
extern pros::Motor middleRoller;

extern MotorEntry motors[];
extern const int NUM_MOTORS;

extern lemlib::Chassis chassis;
extern pros::Controller controller;
#pragma endregion

#pragma region GLOBAL CONSTANTS  /*### GLOBAL CONSTANTS ###*/
extern const bool CONTROLLER_DISPLAY_ENABLED;  // whether controller display task is enabled

extern const int LOOP_DELAY;  // loop delay in milliseconds
#pragma endregion

#pragma region CONTROLLER  /*### CONTROLLER ###*/
extern const double MATCH_LENGTH_MS;       // 1:45 match
extern const int MOTOR_OVERHEAT_THRESHOLD;  // 55 Celsius is the thresh, 50 is safe (https://www.vexforum.com/t/v5-overheating-threshold/64984/2)

// Controller Rumbles
extern RumbleEvent rumbles[];
extern const int NUM_RUMBLES;
#pragma endregion

#pragma region GLOBAL VARIABLES  /*### GLOBAL VARIABLES ###*/
// Drivetrain
extern DriveMode driveMode;  // default drive mode

// Hardware
extern IntakeMode intakeMode;

extern bool loaderMechDeployed;
extern bool descoreMechDeployed;

extern bool macroInProgress;  // whether an teleop macro is currently running,
#pragma endregion

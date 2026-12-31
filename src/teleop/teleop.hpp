#pragma once

#include "robot.hpp"

extern pros::Task* descoreMacroTask;

enum class IntakeMode {
    OFF = 0,
    FORWARD = 127,
    REVERSE = -127
};

void controlDrivetrain();
void setIntakeMode(IntakeMode mode);
void controlIntake();
void controlLift();
void controlMacros();
void cancelDeployment();

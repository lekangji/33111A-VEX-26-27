#pragma once

#include "robot.hpp"

extern pros::Task* descoreMacroTask;

void controlDrivetrain();
void setIntakeMode(IntakeMode mode);
void controlIntake();
void controlLoaderMech();
void controlDescoreMech();
void controlMacros();

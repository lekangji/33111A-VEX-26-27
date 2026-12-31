#pragma once

#include "robot.hpp"

extern pros::Task* controllerDisplayTask;

using ControllerDisplayOverride = bool (*)();
void controllerDisplay(void* param);

#pragma once

#include <atomic>

#pragma region AUTON  /*### AUTON VARIABLES ###*/
extern std::atomic<int> autonSelection;  // ### DEFAULT AUTON INDEX

enum class AllianceColor {
    RED,
    BLUE
};

extern AllianceColor allianceColor;

struct AutonRoute {
    const char* name;
    AllianceColor alliance;
};

extern const AutonRoute autonRoutes[];
extern const int NUM_AUTONS;

extern void colortoggle();

#pragma endregion

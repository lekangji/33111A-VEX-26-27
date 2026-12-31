#include "teleop/tasks.hpp"

#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

void controllerDisplay(void* param) {
    const auto* displayOverride = static_cast<const ControllerDisplayOverride*>(param);
    const double driverStart = pros::millis();  // start time of driver control

    std::vector<const char*> lastProblemMotors;
    std::vector<const char*> currentProblemMotors;
    lastProblemMotors.reserve(NUM_MOTORS);
    currentProblemMotors.reserve(NUM_MOTORS);
    std::string motorEvents;

    while (true) {  // a 400ms loop with delay bc controller slow
        if (displayOverride && (*displayOverride)()) continue;
        // 1. Drive mode
        controller.print(0, 0, "Drive Mode: %s", (driveMode == DriveMode::TANK) ? "TANK  " : "ARCADE");
        pros::delay(100);

        // 2. Motor status (disconnect / overheat)
        motorEvents.clear();
        currentProblemMotors.clear();
        bool newProblem = false;
        for (int i = 0; i < NUM_MOTORS; i++) {
            const auto& entry = motors[i];
            pros::Motor motor(entry.port);

            const char* prefix = nullptr;
            if (!motor.is_installed())
                prefix = "D-";  // disconnect
            else if (motor.get_temperature() >= MOTOR_OVERHEAT_THRESHOLD)
                prefix = "O-";  // overheat

            if (prefix) {
                currentProblemMotors.push_back(entry.name);
                if (!motorEvents.empty()) motorEvents += ' ';
                motorEvents += prefix;
                motorEvents += entry.name;

                if (!newProblem && std::none_of(lastProblemMotors.begin(), lastProblemMotors.end(),
                    [&](const char* name) { return std::strcmp(name, entry.name) == 0; }))
                    newProblem = true;
            }

            pros::delay(20);
        }

        if (newProblem) controller.rumble("--");
        if (!motorEvents.empty()) motorEvents += "               ";  // padding to clear old text
        controller.print(1, 0, "%s", motorEvents.empty() ? "All Motors Normal     " : motorEvents.c_str());
        lastProblemMotors.swap(currentProblemMotors);
        pros::delay(100);

        // 3. Battery stats
        double voltage = pros::battery::get_voltage() / 1000.0;
        double current = pros::battery::get_current() / 1000.0;
        double power = voltage * current;
        controller.print(2, 0, "%.2fV, %.2fA, %.2fW    ", voltage, current, power);
        pros::delay(100);

        double elapsed = pros::millis() - driverStart;
        double remaining = MATCH_LENGTH_MS - elapsed;

        // 4. Timed rumble events
        if (pros::competition::is_connected()) {  // only rumble if competition switch is connected
            for (int i = 0; i < NUM_RUMBLES; i++) {
                auto& event = rumbles[i];
                if (!event.triggered && remaining <= event.timeMs) {
                    controller.rumble(event.pattern);
                    event.triggered = true;
                }
            }
        }
        pros::delay(100);
    }
}

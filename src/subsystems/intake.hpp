#pragma once

#include <cstdint>
#include <optional>

#include "pros/motors.hpp"

enum class IntakeMode {
    OFF = 0,
    FORWARD = 127,
    REVERSE = -127
};

class Intake {
public:
    Intake();

    // Direct commands own the motor until a driver mode is selected again.
    std::int32_t move(std::int32_t power);
    std::int32_t move_velocity(std::int32_t rpm);

    IntakeMode driver_mode() const;
    void set_driver_mode(IntakeMode mode);
    void update_driver(bool available);

private:
    pros::Motor motor_;
    std::optional<IntakeMode> driverMode_ = IntakeMode::OFF;
    int driverPower_ = 0;
};

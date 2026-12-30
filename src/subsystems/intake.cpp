#include "subsystems/intake.hpp"

#include "lemlib/util.hpp"

Intake::Intake() : motor_(2, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees) {}

std::int32_t Intake::move(std::int32_t power) {
    driverMode_.reset();
    return motor_.move(power);
}

std::int32_t Intake::move_velocity(std::int32_t rpm) {
    driverMode_.reset();
    return motor_.move_velocity(rpm);
}

IntakeMode Intake::driver_mode() const {
    return driverMode_.value_or(IntakeMode::OFF);
}

void Intake::set_driver_mode(IntakeMode mode) {
    driverMode_ = mode;
}

void Intake::update_driver(bool available) {
    if (!available) {
        driverPower_ = 0;
        return;
    }
    if (!driverMode_) return;

    const int targetPower = static_cast<int>(*driverMode_);
    driverPower_ = static_cast<int>(lemlib::slew(targetPower, driverPower_, 10));
    motor_.move(driverPower_);
}

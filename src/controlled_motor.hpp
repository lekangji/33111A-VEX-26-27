#pragma once

#include <cstdint>
#include <utility>

template <typename Motor>
class ControlledMotor : public Motor {
public:
    template <typename... Args>
    explicit ControlledMotor(void (*cancelAction)(), Args&&... args)
        : Motor(std::forward<Args>(args)...), cancelAction_(cancelAction) {}

    std::int32_t move(std::int32_t power) const override {
        take_direct_control();
        return Motor::move(power);
    }

    std::int32_t move_velocity(std::int32_t rpm) const override {
        take_direct_control();
        return Motor::move_velocity(rpm);
    }

    std::int32_t move_voltage(std::int32_t millivolts) const override {
        take_direct_control();
        return Motor::move_voltage(millivolts);
    }

    std::int32_t move_absolute(double position, std::int32_t rpm) const override {
        take_direct_control();
        return Motor::move_absolute(position, rpm);
    }

    std::int32_t move_relative(double position, std::int32_t rpm) const override {
        take_direct_control();
        return Motor::move_relative(position, rpm);
    }

    std::int32_t brake() const override {
        take_direct_control();
        return Motor::brake();
    }

    bool has_direct_control() const { return directControl_; }
    void release_direct_control() { directControl_ = false; }

    // Driver coordination checks ownership before issuing its commands.
    void move_automatic(std::int32_t power) const { Motor::move(power); }
    void move_velocity_automatic(std::int32_t rpm) const { Motor::move_velocity(rpm); }
    void move_voltage_automatic(std::int32_t millivolts) const { Motor::move_voltage(millivolts); }
    void move_absolute_automatic(double position, std::int32_t rpm) const { Motor::move_absolute(position, rpm); }
    void brake_automatic() const { Motor::brake(); }

private:
    void take_direct_control() const {
        cancelAction_();
        directControl_ = true;
    }

    void (*cancelAction_)();
    mutable bool directControl_ = false;
};

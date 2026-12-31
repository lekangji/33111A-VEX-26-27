#include "teleop/teleop.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "autonomous/autonomous.hpp"
#include "lemlib/pid.hpp"
#include "lemlib/util.hpp"

namespace {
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

constexpr std::uint32_t kClawRunOnMs = 1000;
std::optional<std::uint32_t> clawRunOnStartedMs;
DeploymentPhase deployment = DeploymentPhase::IDLE;
IntakeMode intakeMode = IntakeMode::OFF;

IntakeMode getIntakeMode() {
    return robot.intake.has_direct_control() ? IntakeMode::OFF : intakeMode;
}
}  // namespace

void controlDrivetrain() {
    // Toggle drive mode with right button
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        driveMode = (driveMode == DriveMode::TANK) ? DriveMode::ARCADE : DriveMode::TANK;
    }

    // Get joystick inputs and run drivetrain
    if (driveMode == DriveMode::TANK) {
        float left = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        float right = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        robot.chassis.tank(left, right);
    } else {
        float throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        float steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        robot.chassis.arcade(throttle, steer);
    }
}

void setIntakeMode(IntakeMode mode) {
    intakeMode = mode;
    robot.intake.release_direct_control();
}

void controlIntake() {
    static int intakePower = 0;
    static ClawState clawState = ClawState::OFF;
    // static int gripSamples = 0;

    if (robot.claw.has_direct_control()) {
        clawState = ClawState::OFF;
        clawRunOnStartedMs.reset();
    }

    const bool intakeAvailable = deployment == DeploymentPhase::IDLE;

    if (intakeAvailable) {  // no deployments so can use intake
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            // D-pad Up toggles reverse intake
            setIntakeMode(getIntakeMode() == IntakeMode::REVERSE ? IntakeMode::OFF : IntakeMode::REVERSE);
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
            // L2 spin intake forwards
            const auto nextMode = getIntakeMode() == IntakeMode::FORWARD ? IntakeMode::OFF : IntakeMode::FORWARD;
            setIntakeMode(nextMode);
            if (nextMode == IntakeMode::FORWARD) robot.claw.release_direct_control();
        }

        if (!robot.intake.has_direct_control()) {
            const int targetPower = static_cast<int>(intakeMode);
            intakePower = static_cast<int>(lemlib::slew(targetPower, intakePower, 10));
            robot.intake.move_automatic(intakePower);
        }
    } else {
        intakePower = 0;
    }

    if (robot.claw.has_direct_control()) return;

    if (!intakeAvailable || getIntakeMode() != IntakeMode::FORWARD) {
        if (intakeAvailable && clawState == ClawState::RUNNING) {
            robot.claw.move_automatic(0);
        }
        clawState = ClawState::OFF;
        clawRunOnStartedMs.reset();
        // gripSamples = 0;
        return;
    }

    if (clawRunOnStartedMs && pros::millis() - *clawRunOnStartedMs >= kClawRunOnMs) {
        if (clawState == ClawState::RUNNING) robot.claw.move_automatic(0);
        clawState = ClawState::OFF;
        return;
    }

    // if (clawState == ClawState::CAUGHT) return;

    if (clawState == ClawState::OFF) {
        robot.claw.move_automatic(127);
        clawState = ClawState::RUNNING;
    }

    // if (std::abs(robot.claw.get_actual_velocity()) <= 1200.0 &&
    //     (robot.claw.get_current_draw() >= 500 ||
    //      std::abs(robot.claw.get_torque()) >= 0.65)) {  // does claw have game object? velocity<=12rpm AND (current>=1500mA OR torque>=0.65Nm)
    //     if (++gripSamples <= 7) return;
    //     robot.claw.move_automatic(0);
    //     clawState = ClawState::CAUGHT;
    // } else {
    //     gripSamples = 0;
    // }
}

void controlLift() {
    // 0.5-inch pulley radius and 1:1 motor-to-pulley gearing.
    constexpr double kLiftToleranceDegrees = 0.25 * (360.0 / std::numbers::pi);
    constexpr double kMaxLiftEncoderDegrees = 3200.0 * 3;
    constexpr double kDeployWristTargetDegrees = 720.0;
    constexpr double kWristToleranceDegrees = 5.0;
    constexpr auto kClawReverseMs = 1000U;
    constexpr auto kStageTimeoutMs = 2000U;
    // constexpr float kJogRpm = 300.0F, kJogSlewRpm = 100.0F;
    // constexpr float kMillivoltsPerInch = 600.0F, kMaxMillivolts = 4000.0F;
    constexpr int kJogMillivolts = 12000;

    static bool wasAtBottom = false, wasManual = false, wasRaising = false;
    static LiftInput previousInput = LiftInput::IDLE;
    static std::uint32_t stageStartedMs = 0;

    const auto now = pros::millis();

    // INPUT: get lift input
    auto input = LiftInput::IDLE;
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
        input = LiftInput::RAISE;
    else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2))
        input = LiftInput::LOWER;

    // A fresh jog takes over, while an already held button lets a direct command finish.
    if (input != LiftInput::IDLE && input != previousInput) {
        robot.lift.release_direct_control();
        robot.wrist.release_direct_control();
    }
    previousInput = input;
    if (robot.lift.has_direct_control()) {
        input = LiftInput::IDLE;
        wasManual = false;
    }

    // int dpad = 0;
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) --dpad;

    const double liftEncoderDegrees = (robot.lift.get_position(0) + robot.lift.get_position(1)) * 0.5;
    const bool raising = input == LiftInput::RAISE && liftEncoderDegrees < kMaxLiftEncoderDegrees;
    if (raising && !wasRaising && deployment == DeploymentPhase::IDLE &&
        getIntakeMode() == IntakeMode::FORWARD && !clawRunOnStartedMs) {
        clawRunOnStartedMs = now;
    }
    wasRaising = raising;

    // move the wrist up as go up
    const bool atBottom = liftEncoderDegrees <= kLiftToleranceDegrees;
    if (!robot.wrist.has_direct_control() && deployment == DeploymentPhase::IDLE && atBottom != wasAtBottom) {
        robot.wrist.move_absolute_automatic(atBottom ? 0 : 360.0, 200);  // go back 0 now when close enough
    }
    wasAtBottom = atBottom;

    if (input != LiftInput::IDLE ||
        (deployment != DeploymentPhase::IDLE && now - stageStartedMs >= kStageTimeoutMs) ||
        (deployment == DeploymentPhase::RETURNING_WRIST &&
         std::abs(robot.wrist.get_position() - kDeployWristTargetDegrees) <= kWristToleranceDegrees)) {
        // some deployment bullshit
        cancelDeployment();

        /*
        const float minRpm = liftEncoderValid && liftEncoderDegrees > 0.0 ? -kJogRpm : 0.0F;
        const float maxRpm = liftEncoderValid && liftEncoderDegrees < kMaxLiftEncoderDegrees ? kJogRpm : 0.0F;
        float jogRpm = 0.0F;
        if (input == LiftInput::RAISE) jogRpm = maxRpm;
        if (input == LiftInput::LOWER) jogRpm = minRpm;
        // Limit the jog speed change using each motor's own velocity.
        for (std::uint8_t index = 0; index < robot.lift.size(); ++index) {
            const auto velocity = jogRpm == 0.0F ? 0.0F : std::clamp(lemlib::slew(jogRpm, robot.lift.get_actual_velocity(index), kJogSlewRpm), minRpm, maxRpm);
            pros::c::motor_move_velocity(robot.lift.get_port(index), velocity);
        }
        */
        if (raising)
            robot.lift.move_voltage_automatic(kJogMillivolts);
        else if (input == LiftInput::LOWER && liftEncoderDegrees > 0.0)
            robot.lift.move_voltage_automatic(-kJogMillivolts);
        else
            robot.lift.brake_automatic();  // brake when too high

        wasManual = input != LiftInput::IDLE;
    } else {
        if (wasManual) {  // brake lift on first idle command
            robot.lift.brake_automatic();
            wasManual = false;
        }

        if (deployment == DeploymentPhase::RETURNING_WRIST) return;
        if (deployment == DeploymentPhase::REVERSING_CLAW) {
            if (now - stageStartedMs < kClawReverseMs) return;
            robot.claw.move_velocity_automatic(0);
            deployment = DeploymentPhase::RETURNING_WRIST;
            stageStartedMs = now;
            robot.wrist.move_absolute_automatic(kDeployWristTargetDegrees, 200);  // Return at 200 RPM.
            return;
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1) &&
            deployment == DeploymentPhase::IDLE &&
            liftEncoderDegrees > kLiftToleranceDegrees && liftEncoderDegrees <= kMaxLiftEncoderDegrees) {
            setIntakeMode(IntakeMode::OFF);
            robot.lift.release_direct_control();
            robot.wrist.release_direct_control();
            robot.claw.release_direct_control();
            robot.intake.move_automatic(0);
            robot.lift.brake_automatic();
            robot.claw.move_velocity_automatic(-200);
            deployment = DeploymentPhase::REVERSING_CLAW;
            stageStartedMs = now;
            return;
        }

        /*
        if (deployment == DeploymentPhase::IDLE && dpad < 0) {
            constexpr std::array kLevelsInches{0.0, 6.5, 13.0, 19.5, 26.0};
            const auto level = std::lower_bound(
                kLevelsInches.begin(), kLevelsInches.end(),
                liftTargetDegrees.value_or(liftEncoderDegrees - kLiftToleranceDegrees) / (360.0 / std::numbers::pi));
            if (level != kLevelsInches.begin()) liftTargetDegrees = *(level - 1) * (360.0 / std::numbers::pi);
        }
        */

        /*
        if (std::abs(*liftTargetDegrees - liftEncoderDegrees) > kLiftToleranceDegrees) {
            const double errorInches = (*liftTargetDegrees - liftEncoderDegrees) / (360.0 / std::numbers::pi);
            const int millivolts = static_cast<int>(std::clamp(
                static_cast<float>(errorInches) * kMillivoltsPerInch, -kMaxMillivolts, kMaxMillivolts));
            robot.lift.move_voltage_automatic(millivolts);
            return;
        }
        */
    }
}

void cancelDeployment() {
    if (deployment == DeploymentPhase::REVERSING_CLAW) robot.claw.move_velocity_automatic(0);
    if (deployment == DeploymentPhase::RETURNING_WRIST) robot.wrist.move_velocity_automatic(0);
    deployment = DeploymentPhase::IDLE;
}

void controlMacros() {
    if (!MACROS_ENABLED) return;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        // colortoggle();
        robot.lift.move_relative(250, 127);
    }
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
    //     lemlib::Pose p = robot.chassis.getPose();
    //     robot.chassis.moveToPoint(p.x, p.y + 24, 3000);
    // }
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
    //     // turn to face heading 90 with a very long timeout
    //     lemlib::Pose p = robot.chassis.getPose();
    //     robot.chassis.turnToHeading(round(p.theta / 90 + 1) * 90, 3000);
    // }
}

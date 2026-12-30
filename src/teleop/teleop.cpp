#include "teleop/teleop.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "autonomous/autonomous.hpp"
#include "lemlib/pid.hpp"

namespace {
constexpr std::uint32_t kClawRunOnMs = 1000;
std::optional<std::uint32_t> clawRunOnStartedMs;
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
        chassis.tank(left, right);
    } else {
        float throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        float steer = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(throttle, steer);
    }
}

void controlIntake() {
    static int intakePower = 0;
    static ClawState clawState = ClawState::OFF;
    // static int gripSamples = 0;

    const bool intakeAvailable = deployment == DeploymentPhase::IDLE;

    if (intakeAvailable) {  // no deployments so can use intake
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            // X is reverse intake
            intakeMode = (intakeMode == IntakeMode::REVERSE) ? IntakeMode::OFF : IntakeMode::REVERSE;
        }
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
            // R2 spin intake forwards
            intakeMode = (intakeMode == IntakeMode::FORWARD) ? IntakeMode::OFF : IntakeMode::FORWARD;
        }

        int targetPower = (intakeMode == IntakeMode::FORWARD) ? 127 : (intakeMode == IntakeMode::REVERSE) ? -127
                                                                                                          : 0;
        intakePower = static_cast<int>(lemlib::slew(targetPower, intakePower, 10));
        intake.move(intakePower);
    } else {
        intakePower = 0;
    }

    if (!intakeAvailable || intakeMode != IntakeMode::FORWARD) {
        if (intakeAvailable && clawState == ClawState::RUNNING) {
            claw.move(0);
        }
        clawState = ClawState::OFF;
        clawRunOnStartedMs.reset();
        // gripSamples = 0;
        return;
    }

    if (clawRunOnStartedMs && pros::millis() - *clawRunOnStartedMs >= kClawRunOnMs) {
        if (clawState == ClawState::RUNNING) claw.move(0);
        clawState = ClawState::OFF;
        return;
    }

    // if (clawState == ClawState::CAUGHT) return;

    if (clawState == ClawState::OFF) {
        claw.move(127);
        clawState = ClawState::RUNNING;
    }

    // if (std::abs(claw.get_actual_velocity()) <= 1200.0 &&
    //     (claw.get_current_draw() >= 500 ||
    //      std::abs(claw.get_torque()) >= 0.65)) {  // does claw have game object? velocity<=12rpm AND (current>=1500mA OR torque>=0.65Nm)
    //     if (++gripSamples <= 7) return;
    //     claw.move(0);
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
    static std::uint32_t stageStartedMs = 0;

    const auto now = pros::millis();

    // INPUT: get lift input
    auto input = LiftInput::IDLE;
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
        input = LiftInput::RAISE;
    else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
        input = LiftInput::LOWER;

    // int dpad = 0;
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) --dpad;

    const double liftEncoderDegrees = (lift.get_position(0) + lift.get_position(1)) * 0.5;
    const bool raising = input == LiftInput::RAISE && liftEncoderDegrees < kMaxLiftEncoderDegrees;
    if (raising && !wasRaising && deployment == DeploymentPhase::IDLE &&
        intakeMode == IntakeMode::FORWARD && !clawRunOnStartedMs) {
        clawRunOnStartedMs = now;
    }
    wasRaising = raising;

    // move the wrist up as go up
    const bool atBottom = liftEncoderDegrees <= kLiftToleranceDegrees;
    if (wasAtBottom && !atBottom && deployment == DeploymentPhase::IDLE)
        wrist.move_absolute(360.0, 200);
    if (!wasAtBottom && atBottom && deployment == DeploymentPhase::IDLE) {
        wrist.move_absolute(0, 200);  // go back 0 now when close enough
    }
    wasAtBottom = atBottom;

    if (input != LiftInput::IDLE ||
        (deployment != DeploymentPhase::IDLE && now - stageStartedMs >= kStageTimeoutMs) ||
        (deployment == DeploymentPhase::RETURNING_WRIST &&
         std::abs(wrist.get_position() - kDeployWristTargetDegrees) <= kWristToleranceDegrees)) {
        // some deployment bullshit
        if (deployment == DeploymentPhase::REVERSING_CLAW) claw.move_velocity(0);
        if (deployment == DeploymentPhase::RETURNING_WRIST) wrist.move_velocity(0);

        /*
        const float minRpm = liftEncoderValid && liftEncoderDegrees > 0.0 ? -kJogRpm : 0.0F;
        const float maxRpm = liftEncoderValid && liftEncoderDegrees < kMaxLiftEncoderDegrees ? kJogRpm : 0.0F;
        float jogRpm = 0.0F;
        if (input == LiftInput::RAISE) jogRpm = maxRpm;
        if (input == LiftInput::LOWER) jogRpm = minRpm;
        // Limit the jog speed change using each motor's own velocity.
        for (std::uint8_t index = 0; index < lift.size(); ++index) {
            const auto velocity = jogRpm == 0.0F ? 0.0F : std::clamp(lemlib::slew(jogRpm, lift.get_actual_velocity(index), kJogSlewRpm), minRpm, maxRpm);
            pros::c::motor_move_velocity(lift.get_port(index), velocity);
        }
        */
        if (raising)
            lift.move_voltage(kJogMillivolts);
        else if (input == LiftInput::LOWER && liftEncoderDegrees > 0.0)
            lift.move_voltage(-kJogMillivolts);
        else
            lift.brake();  // brake when too high

        deployment = DeploymentPhase::IDLE;
        wasManual = input != LiftInput::IDLE;
    } else {
        if (wasManual) {  // brake lift on first idle command
            lift.brake();
            wasManual = false;
        }

        if (deployment == DeploymentPhase::RETURNING_WRIST) return;
        if (deployment == DeploymentPhase::REVERSING_CLAW) {
            if (now - stageStartedMs < kClawReverseMs) return;
            claw.move_velocity(0);
            deployment = DeploymentPhase::RETURNING_WRIST;
            stageStartedMs = now;
            wrist.move_absolute(kDeployWristTargetDegrees, 200);  // Return at 200 RPM.
            return;
        }

        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1) &&
            deployment == DeploymentPhase::IDLE &&
            liftEncoderDegrees > kLiftToleranceDegrees && liftEncoderDegrees <= kMaxLiftEncoderDegrees) {
            intakeMode = IntakeMode::OFF;
            intake.move(0);
            lift.brake();
            claw.move_velocity(-200);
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
            lift.move_voltage(millivolts);
            return;
        }
        */
    }
}

void controlMacros() {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        colortoggle();
    }
    if (!MACROS_ENABLED) return;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        // test MACRO
        chassis.setPose(0, 0, 0);
        // move 48" forwards
        chassis.moveToPoint(0, 24, 3000);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        // set position to x:0, y:0, heading:0
        chassis.setPose(0, 0, 0);
        // turn to face heading 90 with a very long timeout
        chassis.turnToHeading(90, 3000);
    }
}

#include "teleop/teleop.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

#include "lemlib/pid.hpp"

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
    static int gripSamples = 0;

    const bool intakeAvailable = deployment == DeploymentPhase::IDLE;

    if (intakeAvailable) {  // no deployments so can use intake
        if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            // R1 is toggle (reversing intake)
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
        gripSamples = 0;
        return;
    }

    if (clawState == ClawState::CAUGHT) return;

    if (clawState == ClawState::OFF) {
        claw.move(127);
        clawState = ClawState::RUNNING;
    }

    if (std::abs(claw.get_actual_velocity()) <= 1200.0 &&
        (claw.get_current_draw() >= 500 ||
         std::abs(claw.get_torque()) >= 0.65)) {  // does claw have game object? velocity<=12rpm AND (current>=1500mA OR torque>=0.65Nm)
        if (++gripSamples <= 7) return;
        claw.move(0);
        clawState = ClawState::CAUGHT;
    } else {
        gripSamples = 0;
    }
}

void controlLift() {
    constexpr std::array kLevelsInches{0.0, 6.5, 13.0, 19.5, 26.0};
    constexpr double kHeightToleranceInches = 0.25, kAngleToleranceDegrees = 5.0;
    constexpr double kDegreesPerTurn = 360.0;
    constexpr double kDeployRiseInches = 4.0;
    constexpr auto kClawReverseMs = 2000U;
    constexpr auto kStageTimeoutMs = 4000U;
    // constexpr float kJogRpm = 300.0F, kJogSlewRpm = 100.0F;
    // constexpr float kMillivoltsPerInch = 600.0F, kMaxMillivolts = 4000.0F;
    constexpr int kJogMillivolts = 6000;
    constexpr int kDeployMillivolts = 2400;

    static double bottomDegrees = 0.0;
    // 0.5-inch sprocket radius, 2:1 motor reduction, 2:1 lift travel.
    static double degreesPerInch = kDegreesPerTurn / std::numbers::pi;
    static bool wasAtBottom = false, wasManual = false;
    static std::optional<double> targetInches;
    static std::uint32_t stageStartedMs = 0;

    auto input = LiftInput::IDLE;
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) input = LiftInput::RAISE;
    if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
        input = input == LiftInput::RAISE ? LiftInput::CALIBRATE : LiftInput::LOWER;

    int dpad = 0;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) ++dpad;
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) --dpad;

    const double encoderDegrees = lift.get_position(0);
    const double heightInches = (encoderDegrees - bottomDegrees) / degreesPerInch;
    const bool heightValid = std::isfinite(heightInches);
    if (heightValid && input != LiftInput::CALIBRATE) {
        const bool atBottom = heightInches <= kHeightToleranceInches;
        if (wasAtBottom && !atBottom && deployment == DeploymentPhase::IDLE)
            wrist.move_absolute(kDegreesPerTurn, 200);  // Raise at 200 RPM.
        wasAtBottom = atBottom;
    }

    const auto now = pros::millis();
    const bool deploying = deployment != DeploymentPhase::IDLE;
    const bool manual = input != LiftInput::IDLE;
    const bool stop = manual || !heightValid || (deploying && now - stageStartedMs >= kStageTimeoutMs) ||
                      (deployment == DeploymentPhase::RETURNING_WRIST &&
                       std::abs(wrist.get_position()) <= kAngleToleranceDegrees);

    if (stop) {
        if (deployment == DeploymentPhase::REVERSING_CLAW) claw.move_velocity(0);
        if (deployment == DeploymentPhase::RETURNING_WRIST) wrist.move_velocity(0);

        if (manual || wasManual || targetInches || deploying) {
            /*
            const float minRpm = heightValid && heightInches > kLevelsInches.front() ? -kJogRpm : 0.0F;
            const float maxRpm = heightValid && heightInches < kLevelsInches.back() ? kJogRpm : 0.0F;
            float jogRpm = 0.0F;
            if (input == LiftInput::RAISE) jogRpm = maxRpm;
            if (input == LiftInput::LOWER) jogRpm = minRpm;
            // Limit the jog speed change using each motor's own velocity.
            for (std::uint8_t index = 0; index < lift.size(); ++index) {
                const auto velocity = jogRpm == 0.0F ? 0.0F : std::clamp(lemlib::slew(jogRpm, lift.get_actual_velocity(index), kJogSlewRpm), minRpm, maxRpm);
                pros::c::motor_move_velocity(lift.get_port(index), velocity);
            }
            */
            if (heightValid && input == LiftInput::RAISE && heightInches < kLevelsInches.back())
                lift.move_voltage(kJogMillivolts);
            else if (heightValid && input == LiftInput::LOWER && heightInches > kLevelsInches.front())
                lift.move_voltage(-kJogMillivolts);
            else
                lift.brake();
        }

        deployment = DeploymentPhase::IDLE;
        targetInches.reset();
        wasManual = manual;

        // Hold both bumpers. Down marks bottom, Up marks full height.
        if (heightValid && input == LiftInput::CALIBRATE && dpad != 0) {
            if (dpad < 0) {
                bottomDegrees = encoderDegrees;
                wasAtBottom = true;
            } else if (encoderDegrees > bottomDegrees) {
                degreesPerInch = (encoderDegrees - bottomDegrees) / kLevelsInches.back();
            }
        }
        return;
    }

    if (wasManual) {
        lift.brake();
        wasManual = false;
    }
    if (deployment == DeploymentPhase::RETURNING_WRIST) return;
    if (deployment == DeploymentPhase::REVERSING_CLAW) {
        if (now - stageStartedMs < kClawReverseMs) return;
        claw.move_velocity(0);
        deployment = DeploymentPhase::RAISING_LIFT;
        stageStartedMs = now;
    }

    if (deployment == DeploymentPhase::IDLE && dpad > 0 && heightInches > kHeightToleranceInches &&
        heightInches + kDeployRiseInches <= kLevelsInches.back()) {
        intakeMode = IntakeMode::OFF;
        intake.move(0);
        lift.brake();
        targetInches = heightInches + kDeployRiseInches;
        claw.move_velocity(-200);
        deployment = DeploymentPhase::REVERSING_CLAW;
        stageStartedMs = now;
        return;
    }

    /*
    if (deployment == DeploymentPhase::IDLE && dpad < 0) {
        const auto level = std::lower_bound(kLevelsInches.begin(), kLevelsInches.end(),
                                            targetInches.value_or(heightInches - kHeightToleranceInches));
        if (level != kLevelsInches.begin()) targetInches = *(level - 1);
    }
    */
    if (!targetInches) return;

    const double errorInches = *targetInches - heightInches;
    /*
    if (std::abs(errorInches) > kHeightToleranceInches) {
        const int millivolts = static_cast<int>(std::clamp(
            static_cast<float>(errorInches) * kMillivoltsPerInch, -kMaxMillivolts, kMaxMillivolts));
        lift.move_voltage(millivolts);
        return;
    }
    */
    if (errorInches > kHeightToleranceInches) {
        lift.move_voltage(kDeployMillivolts);
        return;
    }

    targetInches.reset();
    lift.brake();
    if (deployment == DeploymentPhase::RAISING_LIFT) {
        deployment = DeploymentPhase::RETURNING_WRIST;
        stageStartedMs = now;
        wrist.move_absolute(0, 60);  // Return at 60 RPM.
    }
}

void controlMacros() {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        // test MACRO
        chassis.setPose(0, 0, 0);
        // move 48" forwards
        chassis.moveToPoint(0, 24, 3000);

        // leftMotors.move_velocity(50);
        // rightMotors.move_velocity(50);
        // pros::delay(1500);
        // leftMotors.move_velocity(0);
        // rightMotors.move_velocity(0);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
        // set position to x:0, y:0, heading:0
        chassis.setPose(0, 0, 0);
        // turn to face heading 90 with a very long timeout
        chassis.turnToHeading(90, 3000);
    }

    return;  // fix later this code is some buggy mess
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        // DESCORE MACRO
        if (macroInProgress) {
            // 1. Tell the task we are aborting
            macroInProgress = false;

            // 2. Tell LemLib to break out of the current blocking motion
            chassis.cancelAllMotions();

            // Notice we DO NOT call task->remove() here. We let it die naturally.
        } else {
            descoreMacroTask = new pros::Task{
                [] {
                    macroInProgress = true;
                    intakeMode = IntakeMode::OFF;

                    const auto start = chassis.getPose();
                    // LemLib headings are clockwise, while Pose::rotate is counterclockwise.
                    const float rotation = -lemlib::degToRad(start.theta);
                    const auto fieldTarget = [&start, rotation](float right, float forward) {
                        return start + lemlib::Pose(right, forward).rotate(rotation);
                    };

                    // Move 1
                    const auto first = fieldTarget(0, 5);
                    chassis.moveToPoint(first.x, first.y, 1000, {.maxSpeed = 60, .minSpeed = 5}, false);
                    if (!macroInProgress) return;  // Exit immediately if canceled

                    // Move 2
                    const auto second = fieldTarget(10, 8.7F);
                    chassis.moveToPoint(second.x, second.y, 1500, {.forwards = true, .maxSpeed = 55}, false);
                    if (!macroInProgress) return;  // Exit immediately if canceled

                    // Turn
                    chassis.turnToHeading(start.theta, 1500, {}, false);
                    if (!macroInProgress) return;  // Exit immediately if canceled

                    // Move 3
                    const auto third = fieldTarget(10, -16);
                    chassis.moveToPoint(third.x, third.y, 2000, {.forwards = false, .maxSpeed = 87}, false);
                    if (!macroInProgress) return;  // Exit immediately if canceled

                    macroInProgress = false;
                },
            };
        }
    }
}

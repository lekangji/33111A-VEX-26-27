#include "driver/driver.hpp"

void controlDrivetrain() {
    // Toggle drive mode with right button
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        driveMode = (driveMode == DriveMode::TANK) ? DriveMode::ARCADE : DriveMode::TANK;
    }

    // Get joystick inputs and run drivetrain with slew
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

void setIntakeMode(IntakeMode mode) {
    switch (mode) {
        case IntakeMode::FORWARD:
            middleGoalSolenoid.set_value(false);
            intake.move(127);
            middleRoller.move(64);
            topRoller.move(0);
            break;
        case IntakeMode::REVERSE:
            middleGoalSolenoid.set_value(false);
            intake.move(-127);
            middleRoller.move(100);
            topRoller.move(-64);
            break;
        case IntakeMode::HIGH_GOAL:
            middleGoalSolenoid.set_value(false);
            intake.move(127);
            middleRoller.move(127);
            topRoller.move(127);
            break;
        case IntakeMode::MIDDLE_GOAL:
            middleGoalSolenoid.set_value(true);
            intake.move(127);
            middleRoller.move(127);
            topRoller.move(127);
            break;
        case IntakeMode::LOW_GOAL:
            middleGoalSolenoid.set_value(false);
            intake.move(-64);
            middleRoller.move(64);
            topRoller.move(-32);
            break;
        case IntakeMode::OFF:
        default:
            intake.move(0);
            middleRoller.move(0);
            topRoller.move(0);
            break;
    }
}

void controlIntake(void* param) {
    while (true) {
        if (!pros::competition::is_autonomous()) {
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
                intakeMode = (intakeMode == IntakeMode::HIGH_GOAL) ? IntakeMode::OFF : IntakeMode::HIGH_GOAL;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                intakeMode = (intakeMode == IntakeMode::MIDDLE_GOAL) ? IntakeMode::OFF : IntakeMode::MIDDLE_GOAL;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                intakeMode = (intakeMode == IntakeMode::LOW_GOAL) ? IntakeMode::OFF : IntakeMode::LOW_GOAL;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
                intakeMode = (intakeMode == IntakeMode::FORWARD) ? IntakeMode::OFF : IntakeMode::FORWARD;
            }
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
                intakeMode = (intakeMode == IntakeMode::REVERSE) ? IntakeMode::OFF : IntakeMode::REVERSE;
            }
        }

        setIntakeMode(intakeMode);

        pros::delay(LOOP_DELAY);
    }
}

void controlLoaderMech() {
    // Toggles the loader mech piston with the L2 button
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
        loaderMechDeployed = !loaderMechDeployed;
        loaderSolenoid.set_value(loaderMechDeployed);
    }
}

void controlDescoreMech() {
    // No toggle the sweeper mech piston with the L1 button
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) {
        descoreMechDeployed = true;
        descoreSolenoid.set_value(!descoreMechDeployed);
    }
    if (controller.get_digital_new_release(pros::E_CONTROLLER_DIGITAL_L1)) {
        descoreMechDeployed = false;
        descoreSolenoid.set_value(!descoreMechDeployed);
    }
}

void controlMacros() {
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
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

                    descoreSolenoid.set_value(false);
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

                    descoreSolenoid.set_value(true);

                    macroInProgress = false;
                },
            };
        }
    }

    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
    //     // test MACRO
    //     // chassis.setPose(0, 0, 0);
    //     // // move 48" forwards
    //     // chassis.moveToPoint(0, 24, 10000);

    //     leftMotors.move_velocity(50);
    //     rightMotors.move_velocity(50);
    //     pros::delay(1500);
    //     leftMotors.move_velocity(0);
    //     rightMotors.move_velocity(0);
    // }
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
    //     // set position to x:0, y:0, heading:0
    //     chassis.setPose(0, 0, 0);
    //     // turn to face heading 90 with a very long timeout
    //     chassis.turnToHeading(90, 100000);
    // }
}

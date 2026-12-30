#include "teleop/teleop.hpp"

#include "autonomous/autonomous.hpp"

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

void controlMacros() {
    if (!MACROS_ENABLED) return;
    // if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
    //     colortoggle();
    // }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        // test MACRO
        // chassis.setPose(0, 0, 0);
        // move 48" forwards
        lemlib::Pose p = chassis.getPose();
        chassis.moveToPoint(p.x, p.y + 24, 3000);
    }
    if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
        // set position to x:0, y:0, heading:0
        // chassis.setPose(0, 0, 0);
        // turn to face heading 90 with a very long timeout
        lemlib::Pose p = chassis.getPose();
        chassis.turnToHeading(round(p.theta / 90 + 1) * 90, 3000);
    }
}

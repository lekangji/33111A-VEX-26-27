#include "autonomous/autonomous.hpp"

#include "robot.hpp"

void colortoggle() {
    enum class Reading { UNKNOWN,
                         ALLY,
                         OPPS,
                         FAR };

    const auto opticalColor = [] {
        // Sort by color
        const int proximity = optical.get_proximity();  // higher = closer
        if (proximity <= 25) return Reading::FAR;

        // object detected
        const double hue = optical.get_hue();
        if (hue >= 330 && hue <= 360 || hue <= 15)  // detected red
            return allianceColor == AllianceColor::RED ? Reading::ALLY : Reading::OPPS;
        if (hue >= 165 && hue <= 205)  // detected blue
            return allianceColor == AllianceColor::BLUE ? Reading::ALLY : Reading::OPPS;
        return Reading::UNKNOWN;
    };

    optical.set_led_pwm(100);
    int allyTicks = 0;
    while (true) {
        const auto reading = opticalColor();
        if (reading == Reading::OPPS || reading == Reading::UNKNOWN) {
            // pros::lcd::print(6, "bad block detected! %d %f", optical.get_proximity(), optical.get_hue());
            intakeMode = IntakeMode::FORWARD;
            intake.move(80);
            allyTicks = 0;
        } else if (reading == Reading::ALLY) {
            intake.move(0);
            intakeMode = IntakeMode::OFF;
            allyTicks++;
        }
        if (allyTicks == 1) {
            break;
        }
        pros::delay(OPTICAL_INTEGRATION_TIME);
    }

    optical.set_led_pwm(0);
}

void autonomous() {
    switch (autonSelection.load()) {
        // ### Red Side ###
        case 0:    // Red Nothing (Do Nothing)
        case 1: {  // Red Left

            break;
        }
        case 2:  // Red Right
        // ### Blue Side ###
        case 3:    // Blue Nothing (Do nothing)
        case 4: {  // Blue Left
            // // 3pin toggle
            // chassis.setPose(60.4, 12.3, 90);
            // lift.move_relative(450, 127);
            // colortoggle();
            // clamp.move(20);
            // pros::delay(750);
            // chassis.swingToHeading(135, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 10, .earlyExitRange = 2.0f});
            // // chassis.turnToHeading(125, 1300, {.minSpeed = 20, .earlyExitRange = 1.0f});
            // chassis.moveToPoint(49.5, 21.6, 1600, {.forwards = false, .minSpeed = 35, .earlyExitRange = 2.0f});
            // chassis.waitUntilDone();
            // lift.move_relative(-390, 127);
            // pros::delay(220);
            // clamp.move(-127);
            // pros::delay(50);

            // // 2nd pin
            // chassis.moveToPoint(56.4, 14.3, 1500, {.minSpeed = 30, .earlyExitRange = 1.0f});
            // chassis.turnToHeading(60, 700, {.minSpeed = 30, .earlyExitRange = 2.0f});
            // cascade.move_relative(-230, 127);
            // clamp.move(127);
            // chassis.moveToPose(38.6, 13.8, 110, 1300, {.forwards = false, .minSpeed = 100, .earlyExitRange = 2.0f});
            // chassis.moveToPose(28.4, 19.8, 123, 2700, {.forwards = false, .maxSpeed = 95});
            // chassis.waitUntilDone();
            // cascade.move_relative(900, 127);
            // chassis.turnToHeading(270, 1100, {.maxSpeed = 90});
            // clamp.move(40);
            // chassis.moveToPoint(41.9, 24.0, 1100, {.forwards = false, .maxSpeed = 90});
            // chassis.waitUntilDone();
            // cascade.move_relative(-450, 127);  // just changed from 350
            // pros::delay(100);
            // clamp.move(-127);
            // pros::delay(10);

            // // take pin from cup
            // chassis.moveToPoint(29.4, 23.3, 1700, {.minSpeed = 70, .earlyExitRange = 1.0f});
            // chassis.turnToHeading(0, 700, {.minSpeed = 20, .earlyExitRange = 2.0f});
            // cascade.move_absolute(390, 127);
            // clamp.move(127);
            // chassis.moveToPoint(25, 5, 1700, {.forwards = false, .maxSpeed = 50});
            // chassis.waitUntilDone();
            // clamp.move(20);
            // cascade.move_absolute(550, 90);  // setup height to grab only pin
            // pros::delay(200);
            // //  chassis.moveToPoint(29.4, 23.3, 1500, {.minSpeed = 60, .earlyExitRange = 4.0f});
            // //  chassis.turnToHeading(175, 1500, {.maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 4.0f});
            // //  chassis.moveToPoint(26.4, 42.3, 1500, {.forwards = false, .maxSpeed = 90, .minSpeed = 20, .earlyExitRange = .15}); // score single pin
            // chassis.moveToPose(25, 42.3, 175, 3000, {.forwards = false, .maxSpeed = 120});
            // chassis.waitUntilDone();
            // cascade.move_relative(-400, 90);
            // pros::delay(200);
            // clamp.move(-80);
            // cascade.move_absolute(200, 127);
            // chassis.moveToPoint(32, 33, 1200, {.minSpeed = 25, .earlyExitRange = 2.0f});
            // cascade.move_absolute(0, 60);
            // clamp.move(127);
            // chassis.turnToHeading(223, 1000, {.minSpeed = 20, .earlyExitRange = 3.0f});
            // chassis.moveToPoint(47.1, 46.3, 2200, {.forwards = false});  // grab cone-pin
            // chassis.waitUntilDone();
            // cascade.move_relative(1000, 127);
            // chassis.turnToHeading(90, 1100);
            // chassis.moveToPoint(27.4, 46.4, 1700, {.forwards = false});  // score cone-pin
            // cascade.move_absolute(0, 60);
            // pros::delay(500);
            // clamp.move(0);
        }
        case 5:  // Blue Right
        default:
            // Do nothing (basically case 0)
            break;
    }
}

#include "autonomous/autonomous.hpp"

#include "robot.hpp"
#include "teleop/teleop.hpp"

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
            robot.intake.move(80);
            setIntakeMode(IntakeMode::FORWARD);
            allyTicks = 0;
        } else if (reading == Reading::ALLY) {
            robot.intake.move(0);
            setIntakeMode(IntakeMode::OFF);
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
            // 3pin toggle
            robot.chassis.setPose(63.7, 12.3, 90);
            robot.intake.move_absolute(300, 127);  // toggle
            robot.lift.move_absolute(150, 127);    // start prepping for score while toggle
            robot.wrist.move_absolute(90 * 4, 127);
            // colortoggle();
            pros::delay(200);  // wait toggle done

            // score pin 1
            robot.chassis.swingToHeading(130, lemlib::DriveSide::LEFT, 1500, {.minSpeed = 12, .earlyExitRange = 2.0f});
            // robot.chassis.turnToHeading(125, 1300, {.minSpeed = 20, .earlyExitRange = 1.0f});
            robot.chassis.moveToPoint(51.5, 19, 1600, {.forwards = false, .minSpeed = 35, .earlyExitRange = 1.5f});
            robot.chassis.waitUntilDone();
            // pros::delay(100);
            robot.lift.move_absolute(60, 127);
            robot.wrist.move_absolute(70 * 4, 127);
            robot.claw.move(-127);

            pros::delay(300);

            robot.lift.move_absolute(150, 127);
            robot.claw.move(0);

            // grab pin 2
            robot.chassis.moveToPoint(56.4, 14.3, 1500, {.minSpeed = 30, .earlyExitRange = 1.0f});
            robot.wrist.move_absolute(90 * 4, 127);
            robot.chassis.turnToHeading(60, 700, {.minSpeed = 30, .earlyExitRange = 2.0f});

            robot.chassis.moveToPose(38.6, 13.8, 110, 1300, {.forwards = false, .minSpeed = 100, .earlyExitRange = 3.0f});
            robot.chassis.moveToPose(28.4, 19.8, 123, 2700, {.forwards = false, .maxSpeed = 95});
            robot.chassis.waitUntilDone();

            robot.claw.move(127);
            robot.lift.move_absolute(125, 127);
            pros::delay(200);
            robot.claw.move(0);

            // score pin 2
            robot.chassis.turnToHeading(270, 1100, {.maxSpeed = 90});

            robot.wrist.move_absolute(70 * 4, 127);

            robot.chassis.moveToPoint(40, 22.5, 1100, {.forwards = false, .maxSpeed = 90});
            robot.chassis.waitUntilDone();

            robot.lift.move_absolute(125, 127);
            robot.claw.move(-127);
            pros::delay(250);
            robot.lift.move_absolute(200, 127);
            robot.wrist.move_absolute(90 * 4, 127);

            // grab only pin 3 from cup
            robot.chassis.moveToPoint(29.4, 23.3, 1700, {.minSpeed = 70, .earlyExitRange = 1.0f});
            robot.chassis.turnToHeading(0, 700, {.minSpeed = 20, .earlyExitRange = 2.0f});

            robot.lift.move_absolute(135, 127);
            robot.claw.move(127);
            pros::delay(250);
            robot.claw.move(0);
            robot.lift.move_absolute(200, 127);
            pros::delay(100);

            robot.chassis.moveToPoint(25, 5, 1700, {.forwards = false, .maxSpeed = 50});
            robot.chassis.waitUntilDone();
            // clamp.move(20);
            // cascade.move_absolute(550, 90);  // setup height to grab only pin
            // pros::delay(200);
            // //  robot.chassis.moveToPoint(29.4, 23.3, 1500, {.minSpeed = 60, .earlyExitRange = 4.0f});
            // //  robot.chassis.turnToHeading(175, 1500, {.maxSpeed = 70, .minSpeed = 25, .earlyExitRange = 4.0f});
            // //  robot.chassis.moveToPoint(26.4, 42.3, 1500, {.forwards = false, .maxSpeed = 90, .minSpeed = 20, .earlyExitRange = .15}); // score single pin
            robot.chassis.moveToPose(24, 40, 175, 3000, {.forwards = false, .maxSpeed = 120});
            robot.chassis.waitUntilDone();
            // cascade.move_relative(-400, 90);
            // pros::delay(200);
            // clamp.move(-80);
            // cascade.move_absolute(200, 127);
            robot.chassis.moveToPoint(32, 33, 1200, {.minSpeed = 25, .earlyExitRange = 2.0f});
            // cascade.move_absolute(0, 60);
            // clamp.move(127);
            robot.chassis.turnToHeading(223, 1000, {.minSpeed = 20, .earlyExitRange = 3.0f});
            robot.chassis.moveToPoint(43.1, 43.6, 2200, {.forwards = false});  // grab cone-pin
            robot.chassis.waitUntilDone();
            // cascade.move_relative(1000, 127);
            robot.chassis.turnToHeading(90, 1100);
            robot.chassis.moveToPoint(30.5, 46, 1700, {.forwards = false});  // score cone-pin
            // cascade.move_absolute(0, 60);
            // pros::delay(500);
            // clamp.move(0);
            break;
        }
        case 5:  // Blue Right
        default:
            // Do nothing (basically case 0)
            break;
    }
}

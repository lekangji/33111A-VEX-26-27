#include "autonomous/autonomous.hpp"

#include "robot.hpp"

void colorsortmyass() {
    enum class Reading { UNKNOWN,
                         ALLY,
                         OPPONENT };

    const auto opticalColor = [] {
        // Sort by color
        const int proximity = optical.get_proximity();  // higher = closer
        if (proximity <= 35) return Reading::UNKNOWN;

        // object detected
        const double hue = optical.get_hue();
        if (hue >= 300 && hue <= 360)  // detected red
            return allianceColor == AllianceColor::RED ? Reading::ALLY : Reading::OPPONENT;
        if (hue >= 215 && hue <= 250)  // detected blue
            return allianceColor == AllianceColor::BLUE ? Reading::ALLY : Reading::OPPONENT;
        return Reading::UNKNOWN;
    };

    optical.set_led_pwm(100);
    int ticker = 0;
    int allyTicks = 0;
    while (true) {
        const auto reading = opticalColor();
        allyTicks = reading == Reading::ALLY ? allyTicks + 1 : 0;
        ticker = reading == Reading::OPPONENT ? ticker + 1 : 0;
        if (ticker >= 10) {
            // pros::lcd::print(6, "bad block detected! %d %f", optical.get_proximity(), optical.get_hue());
            intakeMode = IntakeMode::REVERSE;
        }
        if (allyTicks == 3) break;
        pros::delay(OPTICAL_INTEGRATION_TIME);
    }
}

void autonomous() {
    switch (autonSelection) {
        // ### Red Side ###
        case 0:    // Red Nothing (Do Nothing)
        case 1: {  // Red Left
            // Keep current field odometry until the starting pose is measured.
            break;
        }
        case 2:  // Red Right
        // ### Blue Side ###
        case 3:  // Blue Nothing (Do nothing)
        case 4:  // Blue Left
        case 5:  // Blue Right
        default:
            // Do nothing (basically case 0)
            break;
    }
}

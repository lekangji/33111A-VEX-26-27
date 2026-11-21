#include "autonomous/autonomous.hpp"

#include "robot.hpp"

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

#pragma once

namespace pid_test {

void reset();
bool update();  // True while the test owns the drivetrain.
bool display(); // True while the test owns the controller display.

} // namespace pid_test

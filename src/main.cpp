#include "main.h"

#include <initializer_list>

#include "autonomous/autonomous.hpp"
#include "beta/pid_test.hpp"
#include "robot.hpp"
#include "teleop/tasks.hpp"
#include "teleop/teleop.hpp"
#include "ui/ui.hpp"

#pragma region HARDWARE  /*### HARDWARE ###*/
// # Pneumatics
// none this year

MotorEntry motors[] = {
    {2, "int"},
    {15, "l1"},
    {16, "l2"},
    {9, "wrist"},
    {8, "claw"},
    {1, "Ldr"},
    {12, "Ldr"},
    {10, "Rdr"},
    {20, "Rdr"},
};
const int NUM_MOTORS = sizeof(motors) / sizeof(motors[0]);

// lateral motion controller
lemlib::ControllerSettings lateralController(7,    // proportional gain (kP) (10) - 10
                                             0,    // integral gain (kI)
                                             3,    // derivative gain (kD) (2) - 4
                                             3,    // anti windup
                                             0.8,  // small error range, in inches
                                             200,  // small error range timeout, in milliseconds
                                             2,    // large error range, in inches
                                             500,  // large error range timeout, in milliseconds
                                             10    // maximum acceleration (slew) 0.8
);

// angular motion controller
lemlib::ControllerSettings angularController(2.3,  // proportional gain (kP) (2) - 2.4
                                             0,    // integral gain (kI)
                                             10,   // derivative gain (kD) (10) - 20
                                             3,    // anti windup
                                             0.5,  // small error range, in deg
                                             150,  // small error range timeout, in milliseconds
                                             1.5,  // large error range, in deg
                                             500,  // large error range timeout, in milliseconds
                                             0     // maximum acceleration (slew)
);

pros::Imu inertial(18);  // inertial sensor

pros::Optical optical(11);  // optical sensor

pros::Rotation horizontalEncoder(-13);                                                              // horizontal tracking wheel on port 13
lemlib::TrackingWheel horizontalTrackingWheel(&horizontalEncoder, lemlib::Omniwheel::NEW_2, -2.5);  // -2

// sensors for odometry
lemlib::OdomSensors odomSensors(nullptr,                   // apparently if two nullptrs for the vertical tracking wheels, it will use the drivetrain
                                nullptr,                   // vertical tracking wheel 2
                                &horizontalTrackingWheel,  // horizontal tracking wheel
                                nullptr,                   // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                                &inertial                  // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(10,   // joystick deadband out of 127
                                     15,   // minimum output where drivetrain will move out of 127
                                     1.02  // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(10,   // joystick deadband out of 127
                                  15,   // minimum output where drivetrain will move out of 127
                                  1.03  // expo curve gain
);

Robot::Robot()
    // # Motors
    // Drivetrain motor groups
    : leftMotors({-1, -12}, pros::MotorGears::blue),
      rightMotors({10, 20}, pros::MotorGears::blue),
      // Intake motors
      intake(cancelDeployment, 2, pros::MotorGears::blue, pros::MotorUnits::degrees),
      lift(cancelDeployment, std::initializer_list<std::int8_t>{15, -16}, pros::MotorGears::green,
           pros::MotorUnits::degrees),
      wrist(cancelDeployment, -9, pros::MotorGears::green, pros::MotorUnits::degrees),
      claw(cancelDeployment, -8, pros::MotorGears::green, pros::MotorUnits::degrees),
      // create the chassis
      chassis(lemlib::Drivetrain(              // drivetrain settings
                  &leftMotors,                 // left motor group
                  &rightMotors,                // right motor group
                  10.75,                       // track width (dist between center of wheels width) - 10.25
                  lemlib::Omniwheel::NEW_275,  // using 2.75 in omnis
                  360,                         // drivetrain rpm
                  8                            // horizontal drift is 6 (bc center traction - should be 8, 6 safer)
                  ),
              lateralController, angularController, odomSensors, &throttleCurve, &steerCurve) {}

Robot robot;

pros::Controller controller(pros::E_CONTROLLER_MASTER);  // define controller
#pragma endregion

#pragma region AUTON  /*### AUTON VARIABLES ###*/
std::atomic<int> autonSelection{4};  // ### DEFAULT AUTON INDEX
AllianceColor allianceColor;

const AutonRoute autonRoutes[] = {
    {"Red Nothing", AllianceColor::RED},    // 0
    {"Red Left", AllianceColor::RED},       // 1
    {"Red Right", AllianceColor::RED},      // 2
    {"Blue Nothing", AllianceColor::BLUE},  // 3
    {"Blue Left", AllianceColor::BLUE},     // 4
    {"Blue Right", AllianceColor::BLUE}};   // 5

const int NUM_AUTONS = sizeof(autonRoutes) / sizeof(autonRoutes[0]);
#pragma endregion

#pragma region CONTROLLER  /*### CONTROLLER ###*/
const double MATCH_LENGTH_MS = 1.75 * 60 * 1000;  // 1:45 match
const int MOTOR_OVERHEAT_THRESHOLD = 50;          // 55 Celsius is the thresh, 50 is safe (https://www.vexforum.com/t/v5-overheating-threshold/64984/2)

// Controller Rumbles
RumbleEvent rumbles[] = {
    {60000, "..", false},  // 1m left
    {30000, "..", false},  // 30s
    {10000, "...", false}  // 10s
};
const int NUM_RUMBLES = sizeof(rumbles) / sizeof(rumbles[0]);
#pragma endregion

constexpr bool CONTROLLER_DISPLAY_ENABLED = true;  // whether controller display task is enabled
constexpr bool MACROS_ENABLED = true;
constexpr bool PID_TEST_ENABLED = false;

const int LOOP_DELAY = 20;  // loop delay in milliseconds

const int OPTICAL_INTEGRATION_TIME = 100;

DriveMode driveMode = DriveMode::ARCADE;  // default drive mode

pros::Task* controllerDisplayTask = nullptr;
pros::Task* descoreMacroTask = nullptr;

void initialize() {
    // Calibrate chassis before telemetry starts reading pose.
    printf("Now calibrating inertial + chassis...\n");
    inertial.reset();
    pros::delay(150);
    robot.chassis.calibrate();

    robot.lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);

    robot.wrist.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    robot.claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    printf("Now initializing LVGL Brain UI...\n");
    brain_ui::initialize();
}

void opcontrol() {
    // dont let auton do anything
    robot.lift.release_direct_control();
    robot.wrist.release_direct_control();
    robot.claw.release_direct_control();
    robot.chassis.cancelAllMotions();  // cancel any auton motions

    if constexpr (PID_TEST_ENABLED) pid_test::runDriverControl();
    if (CONTROLLER_DISPLAY_ENABLED) {
        controllerDisplayTask = new pros::Task(controllerDisplay, nullptr, "Controller Display");
        if (controllerDisplayTask != nullptr) controllerDisplayTask->set_priority(4);  // prio ranges from 1-16, default 8
    }

    while (true) {
        controlDrivetrain();
        controlIntake();
        controlLift();
        controlMacros();

        pros::delay(LOOP_DELAY);
    }
}

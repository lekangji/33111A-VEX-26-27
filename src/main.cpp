#include "main.h"

#include "autonomous/ai_vision.hpp"
#include "autonomous/autonomous.hpp"
#include "robot.hpp"
#include "teleop/tasks.hpp"
#include "teleop/teleop.hpp"
#include "ui/ui.hpp"

#pragma region HARDWARE  /*### HARDWARE ###*/
// # Pneumatics
// none this year

// # Motors
// Drivetrain motor groups
pros::MotorGroup leftMotors({-1, -12}, pros::MotorGears::blue);
pros::MotorGroup rightMotors({10, 20}, pros::MotorGears::blue);

// Intake motors
pros::Motor intake(2, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::MotorGroup lift({15, -16}, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor wrist(-19, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
pros::Motor claw(-14, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);

MotorEntry motors[] = {
    {2, "int"},
    {15, "l1"},
    {16, "l2"},
    {19, "wrist"},
    {14, "claw"},
    {1, "Ldr"},
    {12, "Ldr"},
    {10, "Rdr"},
    {20, "Rdr"},
};
const int NUM_MOTORS = sizeof(motors) / sizeof(motors[0]);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors,                 // left motor group
                              &rightMotors,                // right motor group
                              10.75,                       // track width (dist between center of wheels width) - 10.25
                              lemlib::Omniwheel::NEW_275,  // using 2.75 in omnis
                              360,                         // drivetrain rpm
                              6                            // horizontal drift is 6 (bc center traction - should be 8, 6 safer)
);

// lateral motion controller
lemlib::ControllerSettings lateralController(4,    // proportional gain (kP) (10) - 10
                                             0,    // integral gain (kI)
                                             3,    // derivative gain (kD) (2) - 4
                                             3,    // anti windup
                                             1,    // small error range, in inches
                                             200,  // small error range timeout, in milliseconds
                                             2,    // large error range, in inches
                                             500,  // large error range timeout, in milliseconds
                                             10    // maximum acceleration (slew) 0.8
);

// angular motion controller
lemlib::ControllerSettings angularController(1,    // proportional gain (kP) (2) - 2.4
                                             0,    // integral gain (kI)
                                             2,    // derivative gain (kD) (10) - 20
                                             3,    // anti windup
                                             0.5,  // small error range, in inches
                                             150,  // small error range timeout, in milliseconds
                                             1.5,  // large error range, in inches
                                             500,  // large error range timeout, in milliseconds
                                             0     // maximum acceleration (slew)
);

pros::Imu inertial(18);  // inertial sensor

pros::Optical optical(11);  // optical sensor
const int OPTICAL_INTEGRATION_TIME = 100;

pros::Rotation horizontalEncoder(13);                                                               // horizontal tracking wheel on port 13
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

// create the chassis
lemlib::Chassis chassis(drivetrain, lateralController, angularController, odomSensors, &throttleCurve, &steerCurve);

pros::Controller controller(pros::E_CONTROLLER_MASTER);  // define controller
#pragma endregion

#pragma region GLOBAL CONSTANTS  /*### GLOBAL CONSTANTS ###*/
const bool CONTROLLER_DISPLAY_ENABLED = true;  // whether controller display task is enabled

const int LOOP_DELAY = 20;  // loop delay in milliseconds
#pragma endregion

#pragma region AUTON  /*### AUTON VARIABLES ###*/
int autonSelection = 3;  // ### DEFAULT AUTON INDEX
AllianceColor allianceColor = AllianceColor::BLUE;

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

#pragma region GLOBAL VARIABLES  /*### GLOBAL VARIABLES ###*/
// Drivetrain
DriveMode driveMode = DriveMode::ARCADE;  // default drive mode

// Hardware
IntakeMode intakeMode = IntakeMode::OFF;
DeploymentPhase deployment = DeploymentPhase::IDLE;

bool macroInProgress = false;  // whether an teleop macro is currently running,
#pragma endregion

#pragma region TASKS  /*### TASKS ###*/
pros::Task* controllerDisplayTask = nullptr;
pros::Task* descoreMacroTask = nullptr;
#pragma endregion

void initialize() {
    // Calibrate chassis before telemetry starts reading pose.
    printf("Now calibrating inertial + chassis...\n");
    inertial.reset();
    pros::delay(150);
    chassis.calibrate();

    lift.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    lift.set_gearing_all(pros::E_MOTOR_GEAR_BLUE);

    wrist.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    wrist.set_gearing(pros::E_MOTOR_GEAR_GREEN);
    claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    claw.set_gearing(pros::E_MOTOR_GEAR_GREEN);

    printf("Now initializing AI Vision Sensor on port %u...\n", robotvision::SENSOR_PORT);
    robotvision::initialize();

    printf("Now initializing LVGL Brain UI...\n");
    brain_ui::initialize();
}

void opcontrol() {
    if (CONTROLLER_DISPLAY_ENABLED) {
        controllerDisplayTask = new pros::Task(controllerDisplay, nullptr, "Controller Display");
        if (controllerDisplayTask != nullptr) controllerDisplayTask->set_priority(4);  // prio ranges from 1-16, default 8
    }

    chassis.cancelAllMotions();  // cancel any auton motions

    while (true) {
        controlDrivetrain();
        controlIntake();
        controlLift();
        controlMacros();

        pros::delay(LOOP_DELAY);
    }
}

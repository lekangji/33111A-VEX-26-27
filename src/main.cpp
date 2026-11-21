#include "main.h"

#include "autonomous/ai_vision.hpp"
#include "autonomous/autonomous.hpp"
#include "driver/driver.hpp"
#include "driver/tasks.hpp"
#include "robot.hpp"
#include "ui/ui.hpp"

#pragma region HARDWARE  /*### HARDWARE ###*/
// # Pneumatics
pros::adi::DigitalOut loaderSolenoid('A');      // loader solenoid
pros::adi::DigitalOut descoreSolenoid('B');     // descoring solenoid
pros::adi::DigitalOut middleGoalSolenoid('C');  // middle goal solenoid

pros::Imu inertial(13);  // inertial sensor

// # Motors
// Drivetrain motor groups
pros::MotorGroup leftMotors({-1, -11}, pros::MotorGears::blue);
pros::MotorGroup rightMotors({10, 20}, pros::MotorGears::blue);

// Intake motors
pros::Motor intake(-2, pros::v5::MotorGears::blue, pros::v5::MotorUnits::degrees);
pros::Motor topRoller(14, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
pros::Motor middleRoller(-15, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);

MotorEntry motors[] = {
    {2, "int"},
    {14, "top"},
    {15, "mid"},
    {1, "Ldr"},
    {11, "Ldr"},
    {10, "Rdr"},
    {20, "Rdr"},
};
const int NUM_MOTORS = sizeof(motors) / sizeof(motors[0]);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors,                 // left motor group
                              &rightMotors,                // right motor group
                              10.6,                        // track width (dist between center of wheels width)
                              lemlib::Omniwheel::NEW_325,  // using 3.25 omnis
                              480,                         // drivetrain rpm
                              5                            // horizontal drift is 6 (bc center traction - should be 8, 6 safer)
);

// lateral motion controller
lemlib::ControllerSettings lateralController(10,   // proportional gain (kP) (10) - 14.5
                                             0,    // integral gain (kI)
                                             4,    // derivative gain (kD) (2) - 4.5
                                             3,    // anti windup
                                             1,    // small error range, in inches
                                             200,  // small error range timeout, in milliseconds
                                             2,    // large error range, in inches
                                             500,  // large error range timeout, in milliseconds
                                             10    // maximum acceleration (slew) 0.8
);

// angular motion controller
lemlib::ControllerSettings angularController(2.4,  // proportional gain (kP) (2) - 2.4
                                             0,    // integral gain (kI)
                                             20,   // derivative gain (kD) (10) - 20
                                             3,    // anti windup
                                             1,    // small error range, in inches
                                             100,  // small error range timeout, in milliseconds
                                             3,    // large error range, in inches
                                             500,  // large error range timeout, in milliseconds
                                             0     // maximum acceleration (slew)
);

pros::Rotation horizontalEncoder(-9);  // horizontal tracking wheel on port 9, reversed
lemlib::TrackingWheel horizontalTrackingWheel(&horizontalEncoder, lemlib::Omniwheel::NEW_2, -3.25);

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

bool loaderMechDeployed = false;
bool descoreMechDeployed = false;

bool macroInProgress = false;  // whether an teleop macro is currently running,
#pragma endregion

#pragma region TASKS  /*### TASKS ###*/
pros::Task* controlIntakeTask = nullptr;
pros::Task* controllerDisplayTask = nullptr;
pros::Task* descoreMacroTask = nullptr;
#pragma endregion

void initialize() {
    // Calibrate chassis before telemetry starts reading pose.
    printf("Now calibrating inertial + chassis...\n");
    inertial.reset();
    pros::delay(150);
    chassis.calibrate();

    printf("Now initializing AI Vision Sensor on port %u...\n", robotvision::SENSOR_PORT);
    robotvision::initialize();

    printf("Now initializing LVGL Brain UI...\n");
    brain_ui::initialize();

    // Start intake control on start
    controlIntakeTask = new pros::Task(controlIntake, nullptr, "Intake Control");
    if (controlIntakeTask != nullptr) controlIntakeTask->set_priority(8);
}

void opcontrol() {
    if (CONTROLLER_DISPLAY_ENABLED) {
        controllerDisplayTask = new pros::Task(controllerDisplay, nullptr, "Controller Display");
        if (controllerDisplayTask != nullptr) controllerDisplayTask->set_priority(4);  // prio ranges from 1-16, default 8
    }

    chassis.cancelAllMotions();  // cancel any auton motions

    descoreMechDeployed = false;
    descoreSolenoid.set_value(!descoreMechDeployed);

    while (true) {
        controlDrivetrain();
        controlLoaderMech();
        controlDescoreMech();
        controlMacros();
        pros::delay(LOOP_DELAY);
    }
}

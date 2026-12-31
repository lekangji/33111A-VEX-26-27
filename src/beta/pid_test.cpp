#include "beta/pid_test.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>

#include "beta/pid_chain.hpp"
#include "robot.hpp"
#include "teleop/tasks.hpp"
#include "teleop/teleop.hpp"

namespace pid_test {
namespace {

constexpr int timeoutMs = 2500;
constexpr int motionStartGraceMs = 200;
constexpr int observeAfterStopMs = 400;
constexpr int settleHoldMs = 150;
constexpr int maxSpeed = 70;
constexpr double turnDegrees = 90.0;
constexpr double driveInches = 24.0;

enum class Phase { INACTIVE, TURNING, DRIVING, CHAINING, COMPLETE, CHAIN_COMPLETE, CANCELED };

struct Motion {
    lemlib::Pose origin{0, 0, 0};
    std::uint32_t startedMs = 0;
    bool sawMotion = false;
    double overshoot = 0.0;
    double exitError = 0.0;
    int endMs = -1;
    int firstInBandMs = -1;
    int inBandSinceMs = -1;
};

struct Display {
    Phase phase = Phase::INACTIVE;
    double turnError = 0.0;
    double driveError = 0.0;
    unsigned chainLeg = 0;
};

Motion motion;
Display result;
Display screen;
pros::Mutex screenMutex;
unsigned run = 0;

void publish(Phase phase) {
    result.phase = phase;
    if (screenMutex.take()) {
        screen = result;
        screenMutex.give();
    }
}

void startMotion(Phase phase) {
    publish(phase);
    motion = {};
    motion.origin = robot.chassis.getPose();
    motion.startedMs = pros::millis();

    if (phase == Phase::TURNING) {
        robot.chassis.turnToHeading(motion.origin.theta + turnDegrees, timeoutMs, {.maxSpeed = maxSpeed});
    } else {
        const double heading = motion.origin.theta * std::numbers::pi / 180.0;
        robot.chassis.moveToPoint(motion.origin.x + driveInches * std::sin(heading),
                            motion.origin.y + driveInches * std::cos(heading), timeoutMs,
                            {.maxSpeed = maxSpeed});
    }
    motion.sawMotion = robot.chassis.isInMotion();
}

void cancel(const char* reason) {
    robot.chassis.cancelAllMotions();
    robot.chassis.tank(0, 0, true);
    std::printf("PID run=%u motion=%s canceled=%s\n", run,
                result.phase == Phase::TURNING ? "turn" : "drive", reason);
    std::fflush(stdout);
    publish(Phase::CANCELED);
}

void sampleMotion() {
    const int elapsedMs = static_cast<int>(pros::millis() - motion.startedMs);
    const bool moving = robot.chassis.isInMotion();
    motion.sawMotion |= moving;
    if (!motion.sawMotion && elapsedMs >= motionStartGraceMs) {
        cancel("motion_did_not_start");
        return;
    }
    if (moving && elapsedMs >= timeoutMs + observeAfterStopMs) {
        cancel("motion_did_not_end");
        return;
    }

    const bool turning = result.phase == Phase::TURNING;
    const auto pose = robot.chassis.getPose();
    // LemLib headings are clockwise from +Y. Measure drive error in the starting frame.
    const double heading = motion.origin.theta * std::numbers::pi / 180.0;
    const double dx = pose.x - motion.origin.x;
    const double dy = pose.y - motion.origin.y;
    const double headingChange = std::remainder(pose.theta - motion.origin.theta, 360.0);
    const double forward = dx * std::sin(heading) + dy * std::cos(heading);
    const double crossTrack = dx * std::cos(heading) - dy * std::sin(heading);
    const double error = turning ? std::remainder(headingChange - turnDegrees, 360.0) : forward - driveInches;
    const double tolerance = turning ? 1.5 : 0.75;

    motion.overshoot = std::max(motion.overshoot, error);
    if (std::abs(error) > tolerance) {
        motion.inBandSinceMs = -1;
    } else if (motion.inBandSinceMs < 0) {
        motion.inBandSinceMs = elapsedMs;
        if (motion.firstInBandMs < 0) motion.firstInBandMs = elapsedMs;
    }

    if (motion.endMs < 0 && motion.sawMotion && !moving) {
        motion.endMs = elapsedMs;
        motion.exitError = error;
    }
    if (motion.endMs < 0 || elapsedMs - motion.endMs < observeAfterStopMs) return;

    const bool settled = motion.inBandSinceMs >= 0 && elapsedMs - motion.inBandSinceMs >= settleHoldMs;
    std::printf("PID run=%u motion=%s units=%s overshoot=%.2f exit_error=%+.2f final_error=%+.2f "
                "first_in_band_ms=%d settle_ms=%d motion_ms=%d tolerance=%.2f "
                "post_stop_ms=%d forward_in=%+.2f cross_track_in=%+.2f heading_change_deg=%+.2f\n",
                run, turning ? "turn" : "drive", turning ? "deg" : "in", motion.overshoot,
                motion.exitError, error, motion.firstInBandMs, settled ? motion.inBandSinceMs : -1,
                motion.endMs, tolerance, elapsedMs - motion.endMs, forward, crossTrack, headingChange);
    std::fflush(stdout);

    if (turning) {
        result.turnError = error;
        startMotion(Phase::DRIVING);
    } else {
        result.driveError = error;
        publish(Phase::COMPLETE);
    }
}

void reset() {
    if (result.phase == Phase::CHAINING) chain::update("driver_mode_ended");
    publish(Phase::INACTIVE);
}

bool update() {
    const bool startPressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A) == 1;
    const bool downPressed = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN) == 1;

    if (result.phase == Phase::CHAINING) {
        const char* reason = downPressed ? "driver" : controller.is_connected() == 0 ? "controller_disconnected" : nullptr;
        const auto status = chain::update(reason);
        if (status == chain::Status::CANCELED) {
            publish(Phase::CANCELED);
        } else if (status == chain::Status::COMPLETE) {
            publish(Phase::CHAIN_COMPLETE);
        } else if (result.chainLeg != chain::legNumber()) {
            result.chainLeg = chain::legNumber();
            publish(Phase::CHAINING);
        }
        return true;
    }
    if (result.phase == Phase::TURNING || result.phase == Phase::DRIVING) {
        if (downPressed || controller.is_connected() == 0) {
            cancel(downPressed ? "driver" : "controller_disconnected");
        } else {
            sampleMotion();
        }
        return true;
    }
    if (downPressed) {
        reset();
    } else if (startPressed && !chain::exporting() && !robot.chassis.isInMotion()) {
        const bool up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP) == 1;
        const bool left = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) == 1;
        if (up && !left) {
            std::printf("PID run=%u battery_mv=%ld max_speed=%d timeout_ms=%d settle_hold_ms=%d\n",
                        ++run, static_cast<long>(pros::battery::get_voltage()), maxSpeed, timeoutMs, settleHoldMs);
            startMotion(Phase::TURNING);
            return true;
        }
        if (left && !up) {
            chain::start(++run);
            result.chainLeg = chain::legNumber();
            publish(Phase::CHAINING);
            return true;
        }
    }
    return false;
}

bool display() {
    if (!screenMutex.take()) return false;
    const Display snapshot = screen;
    screenMutex.give();
    if (snapshot.phase == Phase::INACTIVE) return false;

    char first[16];
    char second[16];
    if (snapshot.phase == Phase::COMPLETE) {
        std::snprintf(first, sizeof first, "Turn %+.1fdeg", snapshot.turnError);
        std::snprintf(second, sizeof second, "Drive %+.1fin", snapshot.driveError);
    } else if (snapshot.phase == Phase::CHAINING) {
        std::snprintf(first, sizeof first, "PID chain");
        std::snprintf(second, sizeof second, "Leg %u/%u", snapshot.chainLeg, chain::legCount);
    } else if (snapshot.phase == Phase::CHAIN_COMPLETE) {
        std::snprintf(first, sizeof first, "PID chain done");
        std::snprintf(second, sizeof second, "%s", chain::exporting() ? "Sending log" : "See PROS log");
    } else {
        std::snprintf(first, sizeof first, "PID test");
        std::snprintf(second, sizeof second, "%s", snapshot.phase == Phase::TURNING ? "Turning 90 deg" :
                      snapshot.phase == Phase::DRIVING ? "Driving 24 in" : "Canceled");
    }
    controller.print(0, 0, "%-15s", first);
    pros::delay(100);
    controller.print(1, 0, "%-15s", second);
    pros::delay(100);
    const bool active = snapshot.phase == Phase::TURNING || snapshot.phase == Phase::DRIVING ||
                        snapshot.phase == Phase::CHAINING;
    controller.print(2, 0, "%-15s", active ? "Down to cancel" : "Down to close");
    pros::delay(100);
    return true;
}

} // namespace

[[noreturn]] void runDriverControl() {
    reset();
    if (CONTROLLER_DISPLAY_ENABLED) {
        static ControllerDisplayOverride displayOverride = display;
        controllerDisplayTask = new pros::Task(controllerDisplay, &displayOverride, "Controller Display");
        if (controllerDisplayTask != nullptr) controllerDisplayTask->set_priority(4);
    }

    robot.chassis.cancelAllMotions();
    while (true) {
        const bool pidTestActive = update();
        if (!pidTestActive) controlDrivetrain();
        controlIntake();
        controlLift();
        if (!pidTestActive) controlMacros();

        pros::delay(LOOP_DELAY);
    }
}

} // namespace pid_test
